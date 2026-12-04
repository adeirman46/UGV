// SAFE TEST VERSION of src/sbus_to_uart.cpp: a Teensy 4.1 instead of the CH32V003, with guards for the first
// runs. Same frame, same mapping; everything that can make the UGV move is limited and checked.
//
//   BAYCKRC receiver --S.Bus--> pin 0 (RX1)  [Teensy 4.1]  pin 1 (TX1) --UART frame--> UGV controller
//   GND shared. The CH32V003 is not needed.
//
//   Flash:  pio run -t upload    (the project's default env, "safe")
//           full speed, no guards, needs:  pio run -e teensy41 -t upload
//   Test:   g++ -std=c++17 alt_codes/test_sbus_to_uart_safe.cpp -o /tmp/t && /tmp/t
//
// The frame and the mapping are those of sbus_to_uart.cpp (reverse engineered from the module; see
// report/RE_UART_CH32V003.pdf). What this version adds, all in namespace safe below:
//
//   DISARMED AT POWER-ON. Until armed it sends the module's "radio lost" frame (every channel centred, gear and
//     link bytes 0x00): the UGV sees no radio and does not move. To arm: gear N, throttle and rotation speed at
//     stop, held for ARM_HOLD_MS (2 s). The LED blinks slowly while disarmed and stays on when armed.
//   SPEED LIMIT. Throttle and rotation speed are scaled: full stick = SPEED_LIMIT_PCT of full speed (10 %).
//     "L <pct>" over USB changes it, never above SPEED_LIMIT_MAX_PCT (30 %; rebuild to go higher).
//   ROTATE LIMIT. The rotate channel (left stick, bytes 2-3) is scaled the same way, ROTATE_LIMIT_PCT (10 %):
//     whether the controller takes the rotation speed from bytes 4-5 only, or from bytes 2-3 as well, is not
//     known, so both are limited. If the UGV does not rotate at all at 10 %, raise ROTATE_LIMIT_PCT a little.
//   SOFT START. Speed rises at most RAMP_PCT_PER_S of full speed per second (10 %); it falls at once.
//   STOP BAND. Throttle and rotation speed within +-STOP_BAND_PCT of stop are sent as exactly stop: the
//     throttle stick has no spring and rests a little off centre. Below stop (the unused half): stop.
//   RADIO LOST: no S.Bus for 100 ms, or the receiver's failsafe bit. The "radio lost" frame at once, and it
//     disarms: when the radio comes back it has to be armed again, so a throttle left up cannot lurch off.
//   GEAR CHANGE WHILE MOVING (D <-> R): speed cut to stop until both speed sticks are back at stop.
//   KILL. "S" over USB disarms at once. KILL_CH (0 = off) can name a remote switch channel that does the same
//     when high; find which channel your SA / SB / SD switch is with read_sbus.cpp's print, then set it.
//   BAD S.BUS FRAMES (a used channel outside 100..1950 raw) are dropped, never sent on.
//
// Host (DGX over Starlink / 4G), USB, one command per line, each answered "OK ..." or "ERR ...":
//   C <ch> <us>  channel 1..16 to 1000..2000 us    N  all channels to 1500 (neutral)    X <ch>  release one
//   R            release all                        K  keep alive    S  STOP: disarm now   L <pct>  speed limit
//   P <0|1>      status print off / on              ?  status
// The host's channels pass the same guards, and lapse 500 ms after its last command.
//
// SUGGESTED FIRST TESTS, in this order:
//   1. Bench, no UGV: USB-TTL adapter RX on pin 1 (and GND): python3 uart_sniff.py --decode --changes. Check:
//      disarmed = radio-lost frame; arming in N; full throttle tops out at 20000 + 10 % = 22000; remote off
//      -> radio-lost frame at once.
//   2. UGV on blocks, tracks off the ground. Same checks, watching the tracks. Then find out what the UGV
//      controller does when frames stop altogether (unplug pin 1): that is outside this firmware's control.
//   3. On the ground, open space, someone at the UGV's power switch, limit 10 %. 20 % only after that.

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

// The gear switch's three positions sit at raw ~191 (R), ~1004 (N), ~1792 (D): split halfway between.
inline uint8_t gear_byte(uint16_t raw)
{
  if (raw < (kAux.lo + kAux.mid) / 2) return kGearR;
  if (raw > (kAux.mid + kAux.hi) / 2) return kGearD;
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

// ── The guards (plain C++: test_sbus_to_uart_safe.cpp checks them on a PC) ──────────────────────────────────
namespace safe {

// Test settings: change, rebuild, flash.
constexpr int SPEED_LIMIT_PCT = 10;       // full stick = this % of full speed (throttle, rotation speed)
constexpr int SPEED_LIMIT_MAX_PCT = 30;   // the most "L <pct>" may set
constexpr int ROTATE_LIMIT_PCT = 10;      // rotate channel (left stick, bytes 2-3) travel, % of full
constexpr int STEER_LIMIT_PCT = 100;      // steering travel, % of full (100 = all of it)
constexpr int RAMP_PCT_PER_S = 10;        // speed rises at most this % of full speed per second; falls at once
constexpr int STOP_BAND_PCT = 3;          // within this % of stop counts as stop
constexpr uint32_t ARM_HOLD_MS = 2000;    // gear N and both speed sticks at stop this long to arm
constexpr int KILL_CH = 0;                // remote switch channel (1..16) that disarms when high; 0 = none
constexpr int KILL_US = 1700;             //   "high" = above this many us
constexpr uint16_t RAW_MIN = 100, RAW_MAX = 1950;  // a used channel outside this: the S.Bus frame is bad

constexpr uint32_t COUNTS_PER_PCT = ugv::kCentre / 100;  // 200 counts: one % of full speed

// The channels the UGV uses are plausible (the receiver sends 172..1811)?
inline bool plausible(const uint16_t raw[16])
{
  const int used[] = {ugv::kChSteering, ugv::kChThrottle, ugv::kChRotateSpeed, ugv::kChRotate, ugv::kChGear};
  for (int ch : used) {
    if (raw[ch - 1] < RAW_MIN || raw[ch - 1] > RAW_MAX) return false;
  }
  return true;
}

class Guard
{
public:
  enum State { kLost, kKill, kDisarmed, kArming, kArmed, kGearCut, kStopped };

  // valid: S.Bus (or the host) is in charge. Returns the fields to send.
  ugv::Fields update(const uint16_t raw[16], bool valid, uint32_t now_ms)
  {
    const uint32_t dt = started_ ? now_ms - last_ms_ : 0;
    started_ = true;
    last_ms_ = now_ms;
    if (!valid) return disarm(kLost);
    if (KILL_CH && ugv::us_from_raw(raw[KILL_CH - 1], ugv::calib_for(KILL_CH)) > KILL_US) return disarm(kKill);

    ugv::Fields f = ugv::from_sbus(raw);
    uint32_t thr = speed_dev(f.throttle), spd = speed_dev(f.rotate_speed);
    const bool at_stop = thr == 0 && spd == 0;
    const bool arm_pose = f.gear == ugv::kGearN && at_stop;

    if (!armed_) {
      if (arm_pose) {
        if (!holding_) {
          holding_ = true;
          hold_since_ = now_ms;
        }
        if (now_ms - hold_since_ >= ARM_HOLD_MS) {
          armed_ = true;
          gear_cut_ = false;
          last_gear_ = f.gear;
          thr_out_ = spd_out_ = 0;
        }
      } else {
        holding_ = false;
      }
      if (!armed_) {
        if (state_ != kStopped || holding_) state_ = holding_ ? kArming : kDisarmed;
        return ugv::failsafe();
      }
    }

    // Gear changed while a speed stick was up: no speed until both are back at stop.
    if (f.gear != last_gear_) {
      last_gear_ = f.gear;
      if (!at_stop) gear_cut_ = true;
    }
    if (gear_cut_ && at_stop) gear_cut_ = false;
    if (gear_cut_) thr = spd = 0;

    // Scale to the limit, then ramp: up slowly, down at once.
    const uint32_t max_rise = COUNTS_PER_PCT * RAMP_PCT_PER_S * (dt > 100 ? 100 : dt) / 1000;
    thr_out_ = ramp(thr_out_, thr * limit_pct_ / 100, max_rise);
    spd_out_ = ramp(spd_out_, spd * limit_pct_ / 100, max_rise);
    f.throttle = (uint16_t)(ugv::kCentre + thr_out_);
    f.rotate_speed = (uint16_t)(ugv::kCentre + spd_out_);
    f.steering = travel(f.steering, STEER_LIMIT_PCT);
    f.rotate = travel(f.rotate, ROTATE_LIMIT_PCT);
    state_ = gear_cut_ ? kGearCut : kArmed;
    return f;
  }

  // "S": disarm now. Re-arming needs gear N and both speed sticks at stop, held ARM_HOLD_MS, as at power-on.
  void stop() { disarm(kStopped); }

  bool set_limit(int pct)
  {
    if (pct < 1 || pct > SPEED_LIMIT_MAX_PCT) return false;
    limit_pct_ = pct;
    return true;
  }

  int limit() const { return limit_pct_; }
  bool armed() const { return armed_; }
  State state() const { return state_; }

  static const char * name(State s)
  {
    switch (s) {
      case kLost: return "RADIO LOST";
      case kKill: return "KILL SWITCH";
      case kDisarmed: return "DISARMED";
      case kArming: return "ARMING";
      case kArmed: return "ARMED";
      case kGearCut: return "GEAR CHANGED: STOP";
      case kStopped: return "STOPPED (S)";
    }
    return "?";
  }

private:
  // How far above stop a speed channel is, in counts; inside the stop band, or below stop: 0.
  static uint32_t speed_dev(uint16_t v)
  {
    if (v <= ugv::kCentre + STOP_BAND_PCT * COUNTS_PER_PCT) return 0;
    return v - ugv::kCentre;
  }

  static uint32_t ramp(uint32_t now, uint32_t target, uint32_t max_rise)
  {
    if (target <= now) return target;  // slowing down: at once
    return target - now > max_rise ? now + max_rise : target;
  }

  static uint16_t travel(uint16_t v, int pct)
  {
    const int32_t d = (int32_t)v - (int32_t)ugv::kCentre;
    return (uint16_t)((int32_t)ugv::kCentre + d * pct / 100);
  }

  ugv::Fields disarm(State why)
  {
    armed_ = false;
    holding_ = false;
    gear_cut_ = false;
    thr_out_ = spd_out_ = 0;
    state_ = why;
    return ugv::failsafe();
  }

  bool started_ = false, armed_ = false, holding_ = false, gear_cut_ = false;
  uint32_t hold_since_ = 0, last_ms_ = 0, thr_out_ = 0, spd_out_ = 0;
  uint8_t last_gear_ = ugv::kGearN;
  int limit_pct_ = SPEED_LIMIT_PCT;
  State state_ = kDisarmed;
};

}  // namespace safe


#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#define BANNER "SBUS-UGV-UART-SAFE v1"
#define LINK Serial1         // RX1 pin 0: S.Bus in (inverted). TX1 pin 1: the UGV frame out (plain)
#define RX_GAP_US 2500       // silence before a byte that makes it a frame start
#define RX_TIMEOUT_MS 100    // no S.Bus this long: the radio is lost
#define OVERRIDE_MS 500      // the host's overrides lapse this long after its last command
#define PRINT_MS 100         // the status print: 10 a second

static uint8_t sb_buf[ugv::kSbusLen];
static uint8_t sb_idx = 0;
static uint32_t sb_last_byte_us = 0;
static uint16_t rx_raw[16];
static bool rx_seen = false, rx_failsafe = false;
static uint32_t rx_last_ms = 0, rx_frames = 0, rx_bad = 0;

static uint16_t ov_raw[16];
static bool ov_on[16];
static bool host_seen = false;
static uint32_t host_last_ms = 0;

static safe::Guard guard;
static ugv::Fields out = ugv::failsafe();
static uint8_t out_frame[ugv::kFrameLen];
static uint32_t frames_sent = 0;
static elapsedMicros since_frame;

static bool prints = true;
static char line[64];
static uint8_t line_len = 0;
static bool line_overflow = false;
static uint8_t tx_extra[128];

// Output to USB only when it fits, so a host that stopped reading never stalls the UGV's frames.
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

static void poll_sbus()
{
  while (LINK.available()) {
    const uint8_t c = LINK.read();
    const uint32_t now = micros();
    if (now - sb_last_byte_us > RX_GAP_US) sb_idx = 0;
    sb_last_byte_us = now;
    if (sb_idx == 0 && c != ugv::kSbusHeader) continue;
    sb_buf[sb_idx++] = c;
    if (sb_idx < ugv::kSbusLen) continue;
    sb_idx = 0;
    uint16_t raw[16];
    ugv::sbus_unpack(sb_buf, raw);
    if (!safe::plausible(raw)) {  // a damaged frame is never passed on
      rx_bad++;
      continue;
    }
    memcpy(rx_raw, raw, sizeof raw);
    rx_failsafe = (sb_buf[23] & ugv::kSbusFailsafe) != 0;
    rx_seen = true;
    rx_last_ms = millis();
    rx_frames++;
  }
}

static void send_frame()
{
  if (since_frame < ugv::kPeriodUs) return;
  since_frame -= ugv::kPeriodUs;
  if (since_frame > ugv::kPeriodUs) since_frame = 0;
  uint16_t raw[16];
  effective_raw(raw);
  out = guard.update(raw, rx_alive() || overriding(), millis());
  ugv::build(out, out_frame);
  LINK.write(out_frame, ugv::kFrameLen);
  frames_sent++;
}

static bool parse_long(char *& p, long & v)
{
  char * end;
  v = strtol(p, &end, 10);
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
  host_last_ms = millis();
  switch (cmd) {
    case 'C':
      if (!parse_long(p, a) || !parse_long(p, b) || a < 1 || a > 16) {
        say("ERR usage: C <1-16> <1000-2000>");
        return;
      }
      ov_raw[a - 1] = ugv::raw_from_us(b, ugv::calib_for(a));
      ov_on[a - 1] = true;
      say("OK C %ld %ld", a, constrain(b, 1000L, 2000L));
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
    case 'S':
      guard.stop();
      say("OK S: stopped and disarmed. Re-arm: gear N, speed sticks at stop, 2 s");
      break;
    case 'L':
      if (!parse_long(p, a) || !guard.set_limit((int)a)) {
        say("ERR usage: L <1-%d>", safe::SPEED_LIMIT_MAX_PCT);
        return;
      }
      say("OK L %d", guard.limit());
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
      say("%s %s limit=%d%% sbus_frames=%lu bad=%lu frames_sent=%lu", BANNER, safe::Guard::name(guard.state()),
          guard.limit(), (unsigned long)rx_frames, (unsigned long)rx_bad, (unsigned long)frames_sent);
      break;
    default:
      say("ERR unknown: C <ch> <us> | N | X <ch> | R | K | S | L <pct> | P <0|1> | ?");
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
      line_overflow = true;
    }
  }
}

static void print_status()
{
  static elapsedMillis since;
  if (!prints || since < PRINT_MS) return;
  since = 0;
  say("%-18s limit %2d%% | sending: gear %c throttle %3d%% speed %3d%% steer %5u rotate %5u link %s",
      safe::Guard::name(guard.state()), guard.limit(), ugv::gear_letter(out.gear),
      (int)((out.throttle - ugv::kCentre) / safe::COUNTS_PER_PCT),
      (int)((out.rotate_speed - ugv::kCentre) / safe::COUNTS_PER_PCT), out.steering, out.rotate,
      out.link == ugv::kLinkOk ? "ok" : "LOST");
}

void setup()
{
  Serial.begin(115200);                    // USB: the rate is ignored
  LINK.begin(100000, SERIAL_8E2_RXINV);    // RX: inverted S.Bus. TX: the frame, plain, as the module sent it
  LINK.addMemoryForWrite(tx_extra, sizeof tx_extra);
  pinMode(LED_BUILTIN, OUTPUT);
  say("%s: disarmed. Arm: gear N, throttle and rotation speed at stop, 2 s. Speed limit %d%%.", BANNER,
      guard.limit());
}

void loop()
{
  poll_sbus();
  poll_usb();
  if (host_seen && millis() - host_last_ms >= OVERRIDE_MS) {
    for (int i = 0; i < 16; i++) ov_on[i] = false;
  }
  send_frame();
  print_status();
  // LED: on = armed; slow blink = disarmed / arming / stopped; fast blink = radio lost or kill switch.
  const safe::Guard::State st = guard.state();
  const bool fast = st == safe::Guard::kLost || st == safe::Guard::kKill;
  digitalWriteFast(LED_BUILTIN, guard.armed() || (millis() % (fast ? 200 : 1000)) < (fast ? 100 : 80));
}

#endif  // ARDUINO
