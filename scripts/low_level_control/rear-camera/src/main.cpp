// Rear camera (SIYI A2 mini) tilt: USB serial from the DGX -> PWM to the gimbal
// (S.Bus also available, off by default).
//
// The DGX's Python decides WHAT to send (ugv/tools/rear_camera/siyi_sbus.py).
// This board only keeps the S.Bus stream going: a full frame every 14 ms
// whether or not anything changed, which a USB link from Linux cannot promise.
//
// Wiring, Teensy 4.1:
//   pin 1 (TX1) -> A2 mini S.Bus lead, yellow
//   pin 3 (PWM) -> A2 mini main harness, brown "PWM" wire
//   GND         -> A2 mini S.Bus lead, black, AND the camera's 12 V supply GND
//   USB         -> DGX
// PWM is the input SIYI's own radios use for the A2 mini's tilt (manual 3.2:
// the air unit drives it from its channel 15); S.Bus is the optional one. Pin 3
// sends a 50 Hz servo pulse whose width follows one channel (P, default CH15),
// so whatever moves the S.Bus channel moves the PWM too. Not pin 2: a servo
// may be wired there.
// Pin 1 because that is where the vehicle's wire is. (An earlier version sent
// on pin 8 and the camera heard nothing: check the pin before anything else.)
// Pin 1 is also CAN2 TX: this board must not run CAN code on CAN2 as well.
//
// Commands from the host, one per line:
//   C <ch> <us>   channel 1..16 to a pulse width in us, 880..2159 (1500 = centre)
//   R             every channel back to 1500 us
//   O <0|1>       S.Bus output off / on (default OFF: the tilt is driven by PWM;
//                 pin 1 idles, no frames at all)
//   I <0|1>       polarity: 1 = inverted, standard S.Bus (default); 0 = plain
//                 UART levels, for an input that wants the signal un-inverted
//   P <0-16>      which channel the pin-3 PWM follows (default 15; 0 = PWM off, pin low)
//   ?             "SIYI-SBUS v1 out=<0|1> inv=<0|1> pwm=<ch> frames=<n> ch=<16 widths>"
// Each is answered with one line, "OK ..." or "ERR ...".
//
// A channel keeps its value until told otherwise, the way a dial on a
// transmitter does, so closing the viewer does not move the camera.
#include <Arduino.h>

#define SBUS_PORT       Serial1     // TX1 = pin 1
#define SBUS_PERIOD_US  14000      // the standard S.Bus frame rate, ~71 Hz
#define US_CENTER       1500
#define US_MIN          880        // S.Bus 0
#define US_MAX          2159       // S.Bus 2047
#define BANNER          "SIYI-SBUS v1"
#define PWM_PIN         3          // FlexPWM: the pulse comes from a timer, no jitter
#define PWM_HZ          50         // standard servo frame, one pulse every 20 ms
#define PWM_BITS        16         // ~0.3 us per step at 50 Hz

static uint16_t ch_us[16];
static uint32_t frames = 0;
static bool output_on = false;  // S.Bus off: PWM on pin 3 is the tilt. O 1 turns it on
static bool inverted = true;    // I 0 sends plain UART levels instead of standard S.Bus
static uint8_t pwm_ch = 15;     // the channel the pin-3 PWM follows; 0 = off
static elapsedMicros since_frame;
static elapsedMillis since_cmd;
static char line[96];
static uint8_t line_len = 0;
static bool line_overflow = false;

// Pulse width -> the 11-bit S.Bus value, by the usual mapping (FrSky,
// Betaflight): 1500 us = 992, 1050 us = 272, 1950 us = 1712.
static uint16_t us_to_raw(uint16_t us) {
  int32_t raw = ((int32_t)us - 880) * 8 / 5;
  if (raw < 0) raw = 0;
  if (raw > 2047) raw = 2047;
  return (uint16_t)raw;
}

static void send_frame() {
  uint8_t f[25] = {0};
  f[0] = 0x0F;                               // header
  uint32_t bits = 0;
  uint8_t nbits = 0, idx = 1;
  for (int i = 0; i < 16; i++) {             // 16 x 11 bits = 22 bytes, LSB first
    bits |= (uint32_t)us_to_raw(ch_us[i]) << nbits;
    nbits += 11;
    while (nbits >= 8) {
      f[idx++] = bits & 0xFF;
      bits >>= 8;
      nbits -= 8;
    }
  }
  f[23] = 0x00;                              // flags: no frame lost, no failsafe
  f[24] = 0x00;                              // footer
  SBUS_PORT.write(f, sizeof f);              // 25 bytes fit the TX buffer: no wait
  frames++;
}

// Only when it fits. A host that opened the port and stopped reading fills the
// USB buffer, and a print() that waits for room would stall the S.Bus stream.
static void reply(const char *s) {
  size_t n = strlen(s);
  if (Serial.availableForWrite() >= (int)(n + 2)) {
    Serial.write(s, n);
    Serial.write("\r\n");
  }
}

// (Re)open the S.Bus port at the current polarity: 100 kbaud, 8 data bits,
// even parity, 2 stop bits.
static void sbus_begin() {
  SBUS_PORT.end();
  SBUS_PORT.begin(100000, inverted ? SERIAL_8E2_TXINV : SERIAL_8E2);
}

// Pin 3: a pulse as wide as the followed channel, 50 times a second. Called
// whenever a channel or the followed channel changes.
static void pwm_update() {
  if (pwm_ch == 0) {
    analogWrite(PWM_PIN, 0);
    return;
  }
  float us = ch_us[pwm_ch - 1];
  analogWrite(PWM_PIN, (uint32_t)(us * PWM_HZ * (float)(1UL << PWM_BITS) / 1e6f + 0.5f));
}

static bool parse_long(char *&p, long &out) {
  char *end;
  out = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  return true;
}

static void handle(char *s) {
  char out[160];
  while (*s == ' ' || *s == '\t') s++;
  char cmd = toupper(*s);
  if (cmd == '\0') return;
  since_cmd = 0;

  if (cmd == 'C') {
    char *p = s + 1;
    long ch, us;
    if (!parse_long(p, ch) || !parse_long(p, us) || ch < 1 || ch > 16) {
      reply("ERR usage: C <1-16> <880-2159>");
      return;
    }
    us = constrain(us, US_MIN, US_MAX);
    ch_us[ch - 1] = (uint16_t)us;
    pwm_update();
    snprintf(out, sizeof out, "OK %ld %ld", ch, us);
    reply(out);
  } else if (cmd == 'R') {
    for (int i = 0; i < 16; i++) ch_us[i] = US_CENTER;
    pwm_update();
    reply("OK R");
  } else if (cmd == 'O') {
    char *p = s + 1;
    long on;
    if (!parse_long(p, on)) {
      reply("ERR usage: O <0|1>");
      return;
    }
    output_on = on != 0;
    reply(output_on ? "OK O 1" : "OK O 0");
  } else if (cmd == 'I') {
    char *p = s + 1;
    long inv;
    if (!parse_long(p, inv)) {
      reply("ERR usage: I <0|1>");
      return;
    }
    inverted = inv != 0;
    sbus_begin();
    reply(inverted ? "OK I 1" : "OK I 0");
  } else if (cmd == 'P') {
    char *p = s + 1;
    long ch;
    if (!parse_long(p, ch) || ch < 0 || ch > 16) {
      reply("ERR usage: P <0-16>");
      return;
    }
    pwm_ch = (uint8_t)ch;
    pwm_update();
    snprintf(out, sizeof out, "OK P %ld", ch);
    reply(out);
  } else if (cmd == '?') {
    int n = snprintf(out, sizeof out, BANNER " out=%d inv=%d pwm=%u frames=%lu ch=", output_on ? 1 : 0,
                     inverted ? 1 : 0, pwm_ch, (unsigned long)frames);
    for (int i = 0; i < 16 && n < (int)sizeof out - 6; i++) {
      n += snprintf(out + n, sizeof out - n, i ? ",%u" : "%u", ch_us[i]);
    }
    reply(out);
  } else {
    reply("ERR unknown command: C <ch> <us> | R | O <0|1> | I <0|1> | P <0-16> | ?");
  }
}

void setup() {
  for (int i = 0; i < 16; i++) ch_us[i] = US_CENTER;
  pinMode(LED_BUILTIN, OUTPUT);
  sbus_begin();                                // S.Bus: 100 kbaud, 8E2, inverted
  analogWriteResolution(PWM_BITS);
  analogWriteFrequency(PWM_PIN, PWM_HZ);
  pwm_update();                                // 1500 us from power-on: centre
  Serial.begin(115200);                        // USB: the rate is ignored
  // No waiting for the host: the gimbal gets frames from power-on.
}

void loop() {
  if (since_frame >= SBUS_PERIOD_US) {
    since_frame = 0;
    if (output_on) send_frame();
  }

  while (Serial.available()) {
    int c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (!line_overflow && line_len) {
        line[line_len] = '\0';
        handle(line);
      }
      line_len = 0;
      line_overflow = false;
    } else if (line_len < sizeof line - 1) {
      line[line_len++] = (char)c;
    } else {
      line_overflow = true;                    // drop the whole line, not half of it
    }
  }

  // LED: a short blink every second = running; lit after a command = host talking.
  digitalWriteFast(LED_BUILTIN, since_cmd < 40 || (millis() % 1000) < 40);
}
