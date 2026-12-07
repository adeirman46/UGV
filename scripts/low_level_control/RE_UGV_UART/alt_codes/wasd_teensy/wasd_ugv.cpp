// wasd_ugv.cpp: drive the UGV from the keyboard, no remote. Teensy 4.1. Drive only, no pivot.
//
//   PC --USB--> [Teensy 4.1] pin 8 (TX2) --UART frame--> UGV controller   (GND shared; the S.Bus receiver is not used)
//
//   Flash: pio run -t upload
//   Drive: pio device monitor   (it sends each key the moment it is pressed, no Enter needed)
//
//   W      speed up   (+SPEED_STEP_PCT of full speed each press; in reverse: slower)
//   S      speed down (-SPEED_STEP_PCT each press; past stop: reverse)
//   A / D  steer left / right while held; straight again when let go
//   SPACE  stop: speed 0, steering straight
//   ?      status
//
//   The speed stays where W / S left it (like cruise control). It moves there at most RISE_PCT_PER_S up and
//   FALL_PCT_PER_S down. D <-> R: the speed goes to stop first, waits GEAR_WAIT_MS, then the gear changes.
//   Pivot (rotate, rotation speed) is never used: always centre / stop.
//   Monitor closed (Ctrl+C) or USB gone: the "radio lost" frame at once and the speed back to 0: the UGV stops.
//
// The frame is the one in sbus_to_uart.cpp (reverse engineered, uart_reverse.ipynb):
//   [0xDC][crc][rotate][rotation speed][steering][throttle][gear][0x00][link][0xCD][crc]
//   channels 16-bit big-endian, 0..40000, 20000 = centre / stop. 100000 baud 8E2, every 22 ms.

#include <stdint.h>

namespace wasd {

// ── Settings: change, rebuild, flash ─────────────────────────────────────────
constexpr int SPEED_MAX_PCT = 30;         // W stops here: % of full speed
constexpr int SPEED_STEP_PCT = 2;         // one W / S press: % of full speed
constexpr int RISE_PCT_PER_S = 20;        // speed rises at most this % of full speed per second
constexpr int FALL_PCT_PER_S = 60;        // ... and falls at most this fast (SPACE: 30 % -> stop in 0.5 s)
constexpr int STEER_PCT = 50;             // A / D held: steering to this % of its travel
constexpr int STEER_MS = 500;             // steering: straight to full travel takes this long, both ways
constexpr uint32_t FIRST_HOLD_MS = 700;   // A / D pressed: steers at least this long (the keyboard's repeat delay)
constexpr uint32_t REPEAT_HOLD_MS = 200;  // A / D held: straight again this long after the last repeat
constexpr uint32_t GEAR_WAIT_MS = 500;    // D <-> R: at stop this long before the gear changes

// ── The UGV frame ────────────────────────────────────────────────────────────
constexpr int kFrameLen = 15;
constexpr uint8_t kGearR = 0x82, kGearN = 0x86, kGearD = 0x8A;
constexpr uint8_t kLinkOk = 0xFF, kLinkLost = 0x00;
constexpr int32_t kCentre = 20000;          // centre / stop
constexpr int32_t kPerPct = kCentre / 100;  // 200 counts: 1 % of full speed / travel
constexpr uint32_t kPeriodUs = 22000;       // the module's frame period

// CRC-8/SMBUS: poly 0x07, init 0.
inline uint8_t crc8(const uint8_t * d, int n)
{
  uint8_t c = 0;
  for (int i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

inline void build(uint16_t steering, uint16_t throttle, uint8_t gear, uint8_t link, uint8_t f[kFrameLen])
{
  const uint16_t ch[4] = {(uint16_t)kCentre, (uint16_t)kCentre, steering, throttle};  // rotate, rotation speed: centre
  f[0] = 0xDC;
  for (int i = 0; i < 4; i++) {
    f[2 + 2 * i] = (uint8_t)(ch[i] >> 8);
    f[3 + 2 * i] = (uint8_t)(ch[i] & 0xFF);
  }
  f[10] = gear;
  f[11] = 0x00;
  f[12] = link;
  f[13] = 0xCD;
  f[1] = crc8(f + 2, 11);  // bytes 2..12
  f[14] = crc8(f, 14);     // bytes 0..13
}

inline char gear_letter(uint8_t g) { return g == kGearR ? 'R' : g == kGearD ? 'D' : 'N'; }

// ── Keys -> what to send ─────────────────────────────────────────────────────
struct Drive
{
  int target = 0;           // speed set by W / S, % of full: + forward (D), - reverse (R)
  int32_t out = 0;          // speed being sent, counts above stop
  uint8_t gear = kGearN;
  int steer_dir = 0;        // -1 left, +1 right, 0 straight
  uint32_t steer_until = 0;
  int32_t steer = kCentre;  // steering being sent
  uint32_t moved_ms = 0;    // the last time out was above stop
  uint32_t last_ms = 0;

  void key(char c, uint32_t now)
  {
    switch (c) {
      case 'w': case 'W': target = target + SPEED_STEP_PCT > SPEED_MAX_PCT ? SPEED_MAX_PCT : target + SPEED_STEP_PCT; break;
      case 's': case 'S': target = target - SPEED_STEP_PCT < -SPEED_MAX_PCT ? -SPEED_MAX_PCT : target - SPEED_STEP_PCT; break;
      case 'a': case 'A': steer_key(-1, now); break;
      case 'd': case 'D': steer_key(+1, now); break;
      case ' ': target = 0; steer_dir = 0; break;
    }
  }

  // The terminal sends no key-up: a held key repeats. Steer while the repeats keep coming.
  void steer_key(int dir, uint32_t now)
  {
    if (dir == steer_dir) {
      const uint32_t u = now + REPEAT_HOLD_MS;
      if ((int32_t)(u - steer_until) > 0) steer_until = u;
    } else {
      steer_dir = dir;
      steer_until = now + FIRST_HOLD_MS;
    }
  }

  // One frame. usb: someone is at the keyboard (monitor open). False: send the radio-lost frame.
  bool step(bool usb, uint32_t now)
  {
    uint32_t dt = now - last_ms;
    last_ms = now;
    if (dt > 100) dt = 100;
    if (!usb) {
      target = 0;
      out = 0;
      gear = kGearN;
      steer_dir = 0;
      steer = kCentre;
      moved_ms = now;
      return false;
    }

    // Speed and gear: a direction change goes to stop first, waits, then changes the gear (at stop, that frame).
    const uint8_t want = target > 0 ? kGearD : target < 0 ? kGearR : gear;
    int32_t goal = (target < 0 ? -target : target) * kPerPct;
    bool gear_changed = false;
    if (want != gear) {
      goal = 0;
      if (out == 0 && now - moved_ms >= GEAR_WAIT_MS) {
        gear = want;
        gear_changed = true;
      }
    }
    if (!gear_changed) {
      const int32_t up = RISE_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      const int32_t down = FALL_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      out = goal > out ? (out + up < goal ? out + up : goal) : (out - down > goal ? out - down : goal);
    }
    if (out > 0) moved_ms = now;

    // Steering: back to straight once the key stops repeating; slewed both ways.
    if (steer_dir && (int32_t)(now - steer_until) >= 0) steer_dir = 0;
    const int32_t sgoal = kCentre + steer_dir * STEER_PCT * kPerPct;
    const int32_t sstep = kCentre * (int32_t)dt / STEER_MS;
    steer = sgoal > steer ? (steer + sstep < sgoal ? steer + sstep : sgoal)
                          : (steer - sstep > sgoal ? steer - sstep : sgoal);
    return true;
  }

  // The frame for what step() decided.
  void frame(bool driving, uint8_t f[kFrameLen]) const
  {
    if (driving) build((uint16_t)steer, (uint16_t)(kCentre + out), gear, kLinkOk, f);
    else build((uint16_t)kCentre, (uint16_t)kCentre, 0x00, kLinkLost, f);  // radio lost: the UGV does not move
  }
};

}  // namespace wasd


#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#define UGV_OUT Serial2  // TX2 pin 8: the UGV frame

static wasd::Drive drive;
static elapsedMicros since_frame;

// Print only when it fits, so a host that stopped reading never stalls the frames.
static void say(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char * fmt, ...)
{
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf - 2, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > (int)sizeof buf - 3) n = sizeof buf - 3;
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (Serial.availableForWrite() >= n) Serial.write(buf, n);
}

static void status()
{
  const char * st = drive.steer_dir < 0 ? "LEFT" : drive.steer_dir > 0 ? "RIGHT" : "straight";
  say("gear %c | speed set %+3d%%  now %3d%% | steer %s", wasd::gear_letter(drive.gear), drive.target,
      (int)(drive.out / wasd::kPerPct), st);
}

static void help()
{
  say("WASD-UGV: W/S speed up/down (%d%% a press, max %d%%, past stop = reverse), A/D steer while held, "
      "SPACE stop, ? status",
      wasd::SPEED_STEP_PCT, wasd::SPEED_MAX_PCT);
}

void setup()
{
  Serial.begin(115200);               // USB: the rate is ignored
  UGV_OUT.begin(100000, SERIAL_8E2);  // the frame, as the module sent it
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop()
{
  const bool usb = (bool)Serial;  // monitor open (DTR)
  static bool was_usb = false;
  if (usb && !was_usb) help();
  was_usb = usb;

  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '?') status();
    else drive.key(c, millis());
  }

  if (since_frame >= wasd::kPeriodUs) {
    since_frame -= wasd::kPeriodUs;
    if (since_frame > wasd::kPeriodUs) since_frame = 0;
    uint8_t f[wasd::kFrameLen];
    drive.frame(drive.step(usb, millis()), f);
    UGV_OUT.write(f, wasd::kFrameLen);
  }

  // One line whenever what you asked for changes (not on every repeat).
  static int last_target = 0, last_dir = 0;
  static uint8_t last_gear = wasd::kGearN;
  if (usb && (drive.target != last_target || drive.steer_dir != last_dir || drive.gear != last_gear)) status();
  last_target = drive.target;
  last_dir = drive.steer_dir;
  last_gear = drive.gear;

  // LED: on = keyboard connected (driving); blink = no monitor, sending "radio lost".
  digitalWriteFast(LED_BUILTIN, usb || (millis() % 1000) < 80);
}

#endif  // ARDUINO
