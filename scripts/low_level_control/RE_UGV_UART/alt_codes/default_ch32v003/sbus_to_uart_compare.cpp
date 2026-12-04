// THE CHANGE-OVER FIRMWARE, kept for its compare mode: S.Bus in, the UGV frame out, the S.Bus on to a CH32V003
// still connected, and its frames checked against ours. FULL SPEED, NO GUARDS (no arming, no smoothing).
// A copy kept in alt_codes/. To use it: put it in src/ instead of the firmware there, then pio run -t upload.
// (Since 2026-12-05 the UGV runs src/sbus_to_uart_safe.cpp, guarded or at full speed.)
//
//   BAYCKRC receiver --S.Bus--> pin 0 (RX1)  [Teensy 4.1]  pin 8 (TX2) --UART frame--> UGV controller
//                                            [         ]  pin 1 (TX1) --S.Bus-------> CH32V003 (optional)
//   CH32V003 UART TX (optional) ------------> pin 7 (RX2): compare mode
//   GND shared by all.
//
// THE FRAME (reverse engineered from the module: uart_reverse.ipynb, report/RE_UART_CH32V003.pdf)
//   100000 baud, 8E2, not inverted; one 15-byte frame every 22 ms (45.5 Hz)
//   byte  0     0xDC                        start
//   byte  1     CRC-8 of bytes 2..12        poly 0x07, init 0, no reflection, no final xor
//   bytes 2-3   rotate          (S.Bus CH4) uint16 big-endian: 0 left, 20000 none, 40000 right
//   bytes 4-5   rotation speed  (S.Bus CH3) 20000 stop .. 40000 max (below 20000: not used)
//   bytes 6-7   steering        (S.Bus CH1) 0 left, 20000 centre, 40000 right
//   bytes 8-9   throttle        (S.Bus CH2) 20000 stop .. 40000 max; the same in D and in R
//   byte  10    gear            (S.Bus CH7) 0x82 R, 0x86 N, 0x8A D; 0x00 with the radio lost
//   byte  11    0x00
//   byte  12    link                        0xFF S.Bus arriving, 0x00 radio lost
//   byte  13    0xCD
//   byte  14    CRC-8 of bytes 0..13
//   A channel value is 40 x (us - 1000): the remote's 1000 / 1500 / 2000 us become 0 / 20000 / 40000.
//
// WHAT IT DOES
//   Serial1 takes the inverted S.Bus on RX (pin 0); Serial2 sends the frame on TX (pin 8), 100000 baud 8E2
//   un-inverted as the module's was, every 22 ms, built from the newest S.Bus frame.  Only TX goes to the UGV
//   controller: nothing comes back from it.
//
//   Radio lost (no S.Bus for RX_TIMEOUT_MS, or the receiver's failsafe bit set): the module's own failsafe
//   frame, every channel 20000, gear and link 0x00, as it sent when the radio dropped during the recordings.
//
//   The receiver's S.Bus also goes on, unchanged, to pin 1 (read_sbus.cpp uses pin 8), so the CH32V003 can stay
//   connected during the change-over, and for compare mode.
//
//   The host (the DGX over Starlink / 4G) can override S.Bus channels, as if the sticks had moved; the
//   override goes into the frame on pin 8 and the S.Bus on pin 1 alike. Commands over USB, one per line, each
//   answered "OK ..." or "ERR ...":
//     C <ch> <us>   channel 1..16 to 1000..2000 us      N   all 16 to 1500 us (neutral: gear N, nothing moves)
//     X <ch>        give one channel back               R   give all back to the receiver
//     K             keep the overrides alive            P <0|1>  the 10 Hz status print off / on
//     ?             status
//   Overrides lapse OVERRIDE_MS after the host's last command, so a host that dies or loses its link cannot
//   leave the UGV driving. With the receiver off, the host's channels drive the frame with link 0xFF and every
//   channel it does not set sits at the centre, gear N.
//
//   Compare mode, before removing the module: wire its UART TX to pin 7 (not to the UGV) and let it take its
//   S.Bus from pin 1. Every frame it sends is checked against the frame this Teensy sends at that moment; with
//   the sticks still they must match byte for byte. The status print gives the score every 2 s.
//
//   Electrical: the Teensy's pins are 3.3 V. Most 5 V UART inputs read 3.3 V as high; if the UGV controller's
//   does not, put a level shifter on pin 8. Pin 0 and pin 7 must never see 5 V.
//
// The protocol part (namespace ugv) is plain C++ and always compiled; the firmware part only for the Teensy
// (#ifdef ARDUINO); it is the same as in src/sbus_to_uart_safe.cpp, which
// alt_codes/default_teensy/test_sbus_to_uart.cpp checks on a PC.
#include <stddef.h>
#include <stdint.h>

namespace ugv {

constexpr int kFrameLen = 15;
constexpr uint8_t kStart = 0xDC;
constexpr uint8_t kByte11 = 0x00;
constexpr uint8_t kByte13 = 0xCD;
constexpr uint8_t kGearR = 0x82, kGearN = 0x86, kGearD = 0x8A;
constexpr uint8_t kLinkOk = 0xFF, kLinkLost = 0x00;
constexpr uint16_t kCentre = 20000, kFull = 40000;
constexpr uint32_t kPeriodUs = 22000;  // the module's frame period, measured: 21.95 ms

// Which S.Bus channel (1-based, as the remote numbers them) feeds which field of the frame.
constexpr int kChSteering = 1;     // aileron: right stick, left / right
constexpr int kChThrottle = 2;     // throttle
constexpr int kChRotateSpeed = 3;  // "throttle pivot"
constexpr int kChRotate = 4;       // rudder: left stick, left / right
constexpr int kChGear = 7;         // switch SC: R / N / D

// Raw 11-bit S.Bus at each end and at the centre, measured on the BAYCKRC receiver.
struct Calib
{
  uint16_t lo, mid, hi;
};
constexpr Calib kStick = {174, 992, 1811};  // CH1..CH4: the gimbal sticks
constexpr Calib kAux = {191, 1004, 1792};   // CH5..CH16: switches and knobs

inline const Calib & calib_for(int ch) { return ch <= 4 ? kStick : kAux; }

// Raw S.Bus -> 0..40000, 20000 at the centre: a straight line from each end to the centre, truncated,
// no deadband. That reproduces the module's own numbers: a stick resting at raw 994 / 996 / 989 / 987
// read 20048 / 20097 / 19926 / 19877 in the recordings.
inline uint16_t channel_value(uint16_t raw, const Calib & c)
{
  if (raw <= c.lo) return 0;
  if (raw >= c.hi) return kFull;
  if (raw <= c.mid) return (uint16_t)((uint32_t)(raw - c.lo) * kCentre / (c.mid - c.lo));
  return (uint16_t)(kCentre + (uint32_t)(raw - c.mid) * kCentre / (c.hi - c.mid));
}

// The remote's pulse width -> raw S.Bus: what the receiver would send. For overrides from the host.
inline uint16_t raw_from_us(long us, const Calib & c)
{
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;
  const uint32_t v = (uint32_t)(us - 1000) * 40;  // 0..40000
  if (v <= kCentre) return (uint16_t)(c.lo + (v * (c.mid - c.lo) + kCentre / 2) / kCentre);
  return (uint16_t)(c.mid + ((v - kCentre) * (c.hi - c.mid) + kCentre / 2) / kCentre);
}

// The remote's pulse width, to the microsecond, for printing.
inline int us_from_raw(uint16_t raw, const Calib & c) { return 1000 + (channel_value(raw, c) + 20) / 40; }

// The gear switch's three positions sit at raw ~191 (D), ~1004 (N), ~1792 (R): split halfway between.
// (Found on the UGV, 2026-12-05: first written the other way round, and the UGV drove R for D.)
inline uint8_t gear_byte(uint16_t raw)
{
  if (raw < (kAux.lo + kAux.mid) / 2) return kGearD;
  if (raw > (kAux.mid + kAux.hi) / 2) return kGearR;
  return kGearN;
}

inline char gear_letter(uint8_t b) { return b == kGearR ? 'R' : b == kGearN ? 'N' : b == kGearD ? 'D' : '-'; }

struct Fields
{
  uint16_t rotate, rotate_speed, steering, throttle;  // 0..40000
  uint8_t gear;                                        // byte 10
  uint8_t link;                                        // byte 12
};

// What the module sent by itself once S.Bus stopped: every channel centred, no gear, link lost.
inline Fields failsafe() { return {kCentre, kCentre, kCentre, kCentre, 0x00, kLinkLost}; }

// Sixteen raw S.Bus channels -> the frame's fields.
inline Fields from_sbus(const uint16_t raw[16])
{
  Fields f;
  f.rotate = channel_value(raw[kChRotate - 1], calib_for(kChRotate));
  f.rotate_speed = channel_value(raw[kChRotateSpeed - 1], calib_for(kChRotateSpeed));
  f.steering = channel_value(raw[kChSteering - 1], calib_for(kChSteering));
  f.throttle = channel_value(raw[kChThrottle - 1], calib_for(kChThrottle));
  f.gear = gear_byte(raw[kChGear - 1]);
  f.link = kLinkOk;
  return f;
}

// CRC-8: poly 0x07, init 0, no reflection, no final xor (also called CRC-8/SMBUS).
inline uint8_t crc8(const uint8_t * d, size_t n)
{
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

inline void build(const Fields & f, uint8_t out[kFrameLen])
{
  out[0] = kStart;
  const uint16_t ch[4] = {f.rotate, f.rotate_speed, f.steering, f.throttle};
  for (int i = 0; i < 4; i++) {
    out[2 + 2 * i] = (uint8_t)(ch[i] >> 8);  // big-endian
    out[3 + 2 * i] = (uint8_t)(ch[i] & 0xFF);
  }
  out[10] = f.gear;
  out[11] = kByte11;
  out[12] = f.link;
  out[13] = kByte13;
  out[1] = crc8(out + 2, 11);   // bytes 2..12
  out[14] = crc8(out, 14);      // bytes 0..13, with byte 1 already in place
}

// A received frame -> its fields. False if it is not one: wrong start byte or either CRC wrong.
inline bool parse(const uint8_t in[kFrameLen], Fields & f)
{
  if (in[0] != kStart || crc8(in + 2, 11) != in[1] || crc8(in, 14) != in[14]) return false;
  f.rotate = (uint16_t)(in[2] << 8 | in[3]);
  f.rotate_speed = (uint16_t)(in[4] << 8 | in[5]);
  f.steering = (uint16_t)(in[6] << 8 | in[7]);
  f.throttle = (uint16_t)(in[8] << 8 | in[9]);
  f.gear = in[10];
  f.link = in[12];
  return true;
}

// ── S.Bus ───────────────────────────────────────────────────────────────────
// 25 bytes at 100000 baud 8E2, inverted: 0x0F, 16 channels x 11 bits LSB first, flags, footer.
// Flags: bit 2 frame lost, bit 3 failsafe.
constexpr int kSbusLen = 25;
constexpr uint8_t kSbusHeader = 0x0F;
constexpr uint8_t kSbusFailsafe = 0x08;

inline void sbus_unpack(const uint8_t * b, uint16_t ch[16])
{
  ch[0] = (uint16_t)((b[1] | b[2] << 8) & 0x07FF);
  ch[1] = (uint16_t)((b[2] >> 3 | b[3] << 5) & 0x07FF);
  ch[2] = (uint16_t)((b[3] >> 6 | b[4] << 2 | b[5] << 10) & 0x07FF);
  ch[3] = (uint16_t)((b[5] >> 1 | b[6] << 7) & 0x07FF);
  ch[4] = (uint16_t)((b[6] >> 4 | b[7] << 4) & 0x07FF);
  ch[5] = (uint16_t)((b[7] >> 7 | b[8] << 1 | b[9] << 9) & 0x07FF);
  ch[6] = (uint16_t)((b[9] >> 2 | b[10] << 6) & 0x07FF);
  ch[7] = (uint16_t)((b[10] >> 5 | b[11] << 3) & 0x07FF);
  ch[8] = (uint16_t)((b[12] | b[13] << 8) & 0x07FF);
  ch[9] = (uint16_t)((b[13] >> 3 | b[14] << 5) & 0x07FF);
  ch[10] = (uint16_t)((b[14] >> 6 | b[15] << 2 | b[16] << 10) & 0x07FF);
  ch[11] = (uint16_t)((b[16] >> 1 | b[17] << 7) & 0x07FF);
  ch[12] = (uint16_t)((b[17] >> 4 | b[18] << 4) & 0x07FF);
  ch[13] = (uint16_t)((b[18] >> 7 | b[19] << 1 | b[20] << 9) & 0x07FF);
  ch[14] = (uint16_t)((b[20] >> 2 | b[21] << 6) & 0x07FF);
  ch[15] = (uint16_t)((b[21] >> 5 | b[22] << 3) & 0x07FF);
}

inline void sbus_pack(const uint16_t ch[16], uint8_t flags, uint8_t f[kSbusLen])
{
  f[0] = kSbusHeader;
  uint32_t bits = 0;
  int nbits = 0, idx = 1;
  for (int i = 0; i < 16; i++) {
    bits |= (uint32_t)(ch[i] & 0x07FF) << nbits;
    nbits += 11;
    while (nbits >= 8) {
      f[idx++] = (uint8_t)(bits & 0xFF);
      bits >>= 8;
      nbits -= 8;
    }
  }
  f[23] = flags;
  f[24] = 0x00;
}

}  // namespace ugv

#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#define BANNER "SBUS-UGV-UART-COMPARE v1"
#define SBUS_PORT Serial1    // RX1 pin 0: S.Bus in. TX1 pin 1: S.Bus on to the CH32V003. Both inverted
#define UGV_PORT Serial2     // TX2 pin 8: the UGV frame out. RX2 pin 7: the CH32V003's UART (compare). Both plain
#define RX_GAP_US 2500       // silence before a byte that makes it a frame start
#define RX_TIMEOUT_MS 100    // no S.Bus this long: the radio is lost
#define OVERRIDE_MS 500      // the host's overrides lapse this long after its last command
#define OWN_SBUS_US 14000    // S.Bus period on pin 1 when the host drives with the receiver off
#define PRINT_MS 100         // the status print: 10 a second
#define COMPARE_PRINT_MS 2000

// S.Bus in
static uint8_t sb_buf[ugv::kSbusLen];
static uint8_t sb_idx = 0;
static uint32_t sb_last_byte_us = 0;
static uint16_t rx_raw[16];
static bool rx_seen = false, rx_failsafe = false;
static uint32_t rx_last_ms = 0, rx_frames = 0;

// Host overrides
static uint16_t ov_raw[16];
static bool ov_on[16];
static bool host_seen = false;
static uint32_t host_last_ms = 0;

// The frame out
static ugv::Fields out = ugv::failsafe();
static uint8_t out_frame[ugv::kFrameLen];
static uint32_t frames_sent = 0, failsafe_sent = 0;
static elapsedMicros since_frame, since_sbus_out;

// Compare mode
static uint8_t cmp_buf[ugv::kFrameLen];
static uint8_t cmp_idx = 0;
static uint32_t cmp_last_byte_us = 0;
static uint32_t cmp_frames = 0, cmp_same = 0, cmp_bad = 0, cmp_gear_diff = 0, cmp_link_diff = 0;
static uint16_t cmp_max_diff[4];

static bool prints = true;
static char line[64];
static uint8_t line_len = 0;
static bool line_overflow = false;
static uint8_t ugv_tx_extra[128], sbus_tx_extra[128];

// ── Output to USB: only when it fits, so a host that stopped reading never stalls the UGV's frames ────────
static void say(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char * fmt, ...)
{
  char buf[240];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf - 2, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  n = min(n, (int)sizeof buf - 3);
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (Serial.availableForWrite() >= n) Serial.write(buf, n);
}

// ── State ──────────────────────────────────────────────────────────────────────────────────────────────────
static bool rx_alive() { return rx_seen && !rx_failsafe && millis() - rx_last_ms < RX_TIMEOUT_MS; }

static bool overriding()
{
  if (!host_seen || millis() - host_last_ms >= OVERRIDE_MS) return false;
  for (int i = 0; i < 16; i++) {
    if (ov_on[i]) return true;
  }
  return false;
}

// The sixteen channels in force: the receiver's (or the centre, with the receiver lost), the host's on top.
static void effective_raw(uint16_t raw[16])
{
  const bool rx = rx_alive(), ov = overriding();
  for (int i = 0; i < 16; i++) {
    raw[i] = rx ? rx_raw[i] : ugv::calib_for(i + 1).mid;
    if (ov && ov_on[i]) raw[i] = ov_raw[i];
  }
}

static ugv::Fields current_fields()
{
  if (!rx_alive() && !overriding()) return ugv::failsafe();
  uint16_t raw[16];
  effective_raw(raw);
  return ugv::from_sbus(raw);
}

static const char * source()
{
  const bool rx = rx_alive(), ov = overriding();
  return rx && ov ? "RX+HOST" : rx ? "RX" : ov ? "HOST" : "NONE (failsafe)";
}

// ── S.Bus in, and on to the CH32V003 ───────────────────────────────────────────────────────────────────────
static void forward_sbus(const uint8_t * frame)
{
  if (overriding()) {  // the host's channels, so the module and the UGV frame agree
    uint16_t raw[16];
    effective_raw(raw);
    uint8_t f[ugv::kSbusLen];
    ugv::sbus_pack(raw, 0x00, f);
    SBUS_PORT.write(f, sizeof f);
  } else if (frame) {
    SBUS_PORT.write(frame, ugv::kSbusLen);  // the receiver's bytes, untouched
  }
  since_sbus_out = 0;
}

static void poll_sbus()
{
  while (SBUS_PORT.available()) {
    const uint8_t c = SBUS_PORT.read();
    const uint32_t now = micros();
    if (now - sb_last_byte_us > RX_GAP_US) sb_idx = 0;
    sb_last_byte_us = now;
    if (sb_idx == 0 && c != ugv::kSbusHeader) continue;
    sb_buf[sb_idx++] = c;
    if (sb_idx < ugv::kSbusLen) continue;
    sb_idx = 0;
    ugv::sbus_unpack(sb_buf, rx_raw);
    rx_failsafe = (sb_buf[23] & ugv::kSbusFailsafe) != 0;
    rx_seen = true;
    rx_last_ms = millis();
    rx_frames++;
    forward_sbus(sb_buf);
  }
  // Receiver silent, host driving: S.Bus for the module comes from here.
  if (!rx_alive() && overriding() && since_sbus_out >= OWN_SBUS_US) forward_sbus(nullptr);
}

// ── The frame out, every 22 ms ─────────────────────────────────────────────────────────────────────────────
static void send_frame()
{
  if (since_frame < ugv::kPeriodUs) return;
  since_frame -= ugv::kPeriodUs;
  if (since_frame > ugv::kPeriodUs) since_frame = 0;  // fell far behind: no burst to catch up
  out = current_fields();
  ugv::build(out, out_frame);
  UGV_PORT.write(out_frame, ugv::kFrameLen);  // 15 bytes, 1.8 ms on the wire
  frames_sent++;
  if (out.link == ugv::kLinkLost) failsafe_sent++;
}

// ── Compare mode: the module's frames on pin 7 against ours ────────────────────────────────────────────────
static void poll_compare()
{
  while (UGV_PORT.available()) {
    const uint8_t c = UGV_PORT.read();
    const uint32_t now = micros();
    if (now - cmp_last_byte_us > 2000) cmp_idx = 0;  // frames are 22 ms apart, their bytes back to back
    cmp_last_byte_us = now;
    if (cmp_idx == 0 && c != ugv::kStart) continue;
    cmp_buf[cmp_idx++] = c;
    if (cmp_idx < ugv::kFrameLen) continue;
    cmp_idx = 0;
    ugv::Fields m;
    if (!ugv::parse(cmp_buf, m)) {
      cmp_bad++;
      continue;
    }
    cmp_frames++;
    uint8_t ours[ugv::kFrameLen];
    const ugv::Fields f = current_fields();
    ugv::build(f, ours);
    if (memcmp(ours, cmp_buf, ugv::kFrameLen) == 0) {
      cmp_same++;
      continue;
    }
    const uint16_t a[4] = {f.rotate, f.rotate_speed, f.steering, f.throttle};
    const uint16_t b[4] = {m.rotate, m.rotate_speed, m.steering, m.throttle};
    for (int i = 0; i < 4; i++) {
      const uint16_t d = (uint16_t)abs((int)a[i] - (int)b[i]);
      if (d > cmp_max_diff[i]) cmp_max_diff[i] = d;
    }
    if (f.gear != m.gear) cmp_gear_diff++;
    if (f.link != m.link) cmp_link_diff++;
  }
}

// ── USB commands ───────────────────────────────────────────────────────────────────────────────────────────
static bool parse_long(char *& p, long & out)
{
  char * end;
  out = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  return true;
}

static void handle(char * s)
{
  while (*s == ' ' || *s == '\t') s++;
  const char cmd = toupper(*s);
  if (!cmd) return;
  char * p = s + 1;
  long a, b;
  host_seen = true;
  host_last_ms = millis();  // every command keeps the overrides alive
  switch (cmd) {
    case 'C':
      if (!parse_long(p, a) || !parse_long(p, b) || a < 1 || a > 16) {
        say("ERR usage: C <1-16> <1000-2000>");
        return;
      }
      ov_raw[a - 1] = ugv::raw_from_us(b, ugv::calib_for(a));
      ov_on[a - 1] = true;
      say("OK C %ld %ld raw %u", a, constrain(b, 1000L, 2000L), ov_raw[a - 1]);
      break;
    case 'N':
      for (int i = 0; i < 16; i++) {
        ov_raw[i] = ugv::calib_for(i + 1).mid;
        ov_on[i] = true;
      }
      say("OK N");
      break;
    case 'X':
      if (!parse_long(p, a) || a < 1 || a > 16) {
        say("ERR usage: X <1-16>");
        return;
      }
      ov_on[a - 1] = false;
      say("OK X %ld", a);
      break;
    case 'R':
      for (int i = 0; i < 16; i++) ov_on[i] = false;
      say("OK R");
      break;
    case 'K':
      say("OK K");
      break;
    case 'P':
      if (!parse_long(p, a)) {
        say("ERR usage: P <0|1>");
        return;
      }
      prints = a != 0;
      say("OK P %d", prints ? 1 : 0);
      break;
    case '?':
      say("%s src=%s sbus_frames=%lu frames_sent=%lu failsafe_sent=%lu compare=%lu/%lu", BANNER, source(),
          (unsigned long)rx_frames, (unsigned long)frames_sent, (unsigned long)failsafe_sent,
          (unsigned long)cmp_same, (unsigned long)cmp_frames);
      break;
    default:
      say("ERR unknown: C <ch> <us> | N | X <ch> | R | K | P <0|1> | ?");
  }
}

static void poll_usb()
{
  while (Serial.available()) {
    const int c = Serial.read();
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
      line_overflow = true;  // drop the whole line, not half of it
    }
  }
}

// ── Status ─────────────────────────────────────────────────────────────────────────────────────────────────
static void print_status()
{
  static elapsedMillis since, since_compare;
  if (prints && since >= PRINT_MS) {
    since = 0;
    uint16_t raw[16];
    effective_raw(raw);
    say("S.Bus CH1 %4d CH2 %4d CH3 %4d CH4 %4d CH7 %4d -> rotate %5u speed %5u steer %5u throttle %5u "
        "gear %c link %s | %s",
        ugv::us_from_raw(raw[0], ugv::kStick), ugv::us_from_raw(raw[1], ugv::kStick),
        ugv::us_from_raw(raw[2], ugv::kStick), ugv::us_from_raw(raw[3], ugv::kStick),
        ugv::us_from_raw(raw[6], ugv::kAux), out.rotate, out.rotate_speed, out.steering, out.throttle,
        ugv::gear_letter(out.gear), out.link == ugv::kLinkOk ? "ok" : "LOST", source());
  }
  if (prints && cmp_frames && since_compare >= COMPARE_PRINT_MS) {
    since_compare = 0;
    say("compare: %lu module frames, %lu identical (%.1f%%); otherwise at most rotate %u speed %u steer %u "
        "throttle %u apart, gear differed %lu, link %lu; %lu bad CRC",
        (unsigned long)cmp_frames, (unsigned long)cmp_same, 100.0 * cmp_same / cmp_frames, cmp_max_diff[0],
        cmp_max_diff[1], cmp_max_diff[2], cmp_max_diff[3], (unsigned long)cmp_gear_diff,
        (unsigned long)cmp_link_diff, (unsigned long)cmp_bad);
  }
}

void setup()
{
  Serial.begin(115200);                      // USB: the rate is ignored
  SBUS_PORT.begin(100000, SERIAL_8E2_RXINV_TXINV);  // RX: S.Bus in. TX: S.Bus on. Both inverted
  SBUS_PORT.addMemoryForWrite(sbus_tx_extra, sizeof sbus_tx_extra);
  UGV_PORT.begin(100000, SERIAL_8E2);        // TX: the frame, plain, as the module sent it. RX: the module's UART
  UGV_PORT.addMemoryForWrite(ugv_tx_extra, sizeof ugv_tx_extra);
  pinMode(LED_BUILTIN, OUTPUT);
  say("%s: S.Bus pin 0 -> UGV frame pin 8 (and S.Bus on, pin 1); compare on pin 7", BANNER);
}

void loop()
{
  poll_sbus();
  poll_usb();
  // Lapsed overrides are cleared, not just ignored: a host that comes back must set them again.
  if (host_seen && millis() - host_last_ms >= OVERRIDE_MS) {
    for (int i = 0; i < 16; i++) ov_on[i] = false;
  }
  send_frame();
  poll_compare();
  print_status();
  // LED: steady while the radio (or the host) drives; fast blink while sending the failsafe frame.
  digitalWriteFast(LED_BUILTIN, out.link == ugv::kLinkOk || (millis() % 200) < 100);
}

#endif  // ARDUINO
