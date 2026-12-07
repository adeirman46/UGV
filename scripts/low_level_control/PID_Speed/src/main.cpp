// SPEED PID: the UGV's S.Bus -> UART firmware with a speed controller on the throttle, like cruise control.
// Control it from the Teensy's serial monitor (pio device monitor, /dev/ttyACM0), a line + Enter:
//   p        PID mode (armed, gear D or R, both speed sticks at stop). Then type a speed in km/h: 5 = 5 km/h,
//            0 = throttle to stop (still PID mode). It prints one line per speed reading: target, speed, throttle.
//   r        remote mode: the remote's throttle stick again (as at power-up)
//   s        STOP: disarm now (re-arm: gear N, throttle and rotation-speed sticks at stop, 2 s)
//   ?        status    h: help    g kp ki kd [kff]: gains until power-off
// Otherwise it prints only what changes (armed, disarmed, mode). The speed is the number on the UGV's display, read
// off its RS485 bus; that bus reaches only the PC (USB485 adapter), so speed_to_teensy.py runs there and sends each
// reading over USB (STX "M <speed>" LF: kept apart from what is typed). The PID itself runs here.
//
//   BAYCKRC receiver --S.Bus--> pin 0 (RX1)  [Teensy 4.1]  pin 8 (TX2) --UART frame--> UGV controller
//   UGV display bus (RS485) --USB485--> PC: speed_to_teensy.py --USB--> Teensy <--USB-- serial monitor (you)
//
// Built on RE_UGV_UART/src/sbus_to_uart_safe.cpp: frame, mapping and guards are the same code (namespaces ugv, safe);
// remote mode is that firmware. PID mode takes only the throttle, with no cap (0..100 %; the limit L is for the
// stick only) and no top speed, and gives the remote back the moment one of these fails, checked every frame (22 ms):
//   - armed, and the gear switch where it was when p was typed (D or R)
//   - both speed sticks (throttle, rotation speed) at stop: touch the throttle stick and the remote has it
//   - a speed reading in the last 2.5 s (speed_to_teensy.py stopped: the UGV rolls to a stop)
// The PID's throttle still passes the rise / fall ramps (A / B: how fast it may change) and the gear cut.
//
// THE PID (namespace cruise), throttle % of full, one step per speed reading (about one per 1.1 s):
//   e = target - speed;   out = kff * target + kp * e + ki * sum(e * dt) - kd * d(speed)/dt,   0 <= out <= 100
//   No windup at 0 or 100 %; a lower target scales the integral down with it. Speeds: the display's whole numbers.
// TUNING, UGV on blocks first: g with ki 0, raise kp until it gets near the target without swinging, then add ki.
// Put the good gains in KP / KI / KD / KFF below and reflash.
//
// Also, from sbus_to_uart_safe.cpp: C N X K L T F A B (see there). V <speed>: as a bare number. M <speed>: a reading.
// SAFE / FULL build (UGV_FULL_SPEED) as there: the stick's limit and the ramps.
//
// FIRST TEST: UGV on blocks, remote in hand. Arm, gear D, p, then 1: the tracks turn, the speed climbs to 1. Then
// touch the throttle stick, flip the gear, switch the remote off, stop speed_to_teensy.py: each gives remote mode.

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

// ── The guards (plain C++: test_speed_pid.cpp checks them on a PC) ──────────────────────────────────────────
namespace safe {

// The settings: change, rebuild, flash. Most can also be changed over USB until the next power-up.
#ifdef UGV_FULL_SPEED
constexpr int SPEED_LIMIT_PCT = 100;      // full stick = this % of full speed (throttle, rotation speed)
constexpr int SPEED_LIMIT_MAX_PCT = 100;  // the most "L <pct>" may set
constexpr int ROTATE_LIMIT_PCT = 100;     // rotate channel (left stick, bytes 2-3) travel, % of full
constexpr int RAMP_PCT_PER_S = 50;        // speed rises at most this % of full speed per second (0 -> 100 %: 2 s)
constexpr int FALL_PCT_PER_S = 80;        // ... and falls at most this fast (100 % -> stop: 1.25 s)
#else
constexpr int SPEED_LIMIT_PCT = 10;       // full stick = this % of full speed (throttle, rotation speed)
constexpr int SPEED_LIMIT_MAX_PCT = 30;   // the most "L <pct>" may set
constexpr int ROTATE_LIMIT_PCT = 30;      // rotate channel (left stick, bytes 2-3) travel, % of full
constexpr int RAMP_PCT_PER_S = 10;        // speed rises at most this % of full speed per second
constexpr int FALL_PCT_PER_S = 40;        // ... and falls at most this fast (10 % -> stop: 0.25 s)
#endif
constexpr int ROTATE_LIMIT_MAX_PCT = 100; // the most "T <pct>" may set
constexpr int RAMP_MAX_PCT_PER_S = 200;   // the most "A <pct>" may set (0 = at once)
constexpr int SMOOTH_MS = 500;            // steering and rotate: centre to full stick takes at least this long
constexpr int SMOOTH_MAX_MS = 2000;       // the most "F <ms>" may set (0 = no smoothing)
constexpr int STEER_LIMIT_PCT = 100;      // steering travel, % of full (100 = all of it)
constexpr int FALL_MAX_PCT_PER_S = 200;   // the most "B <pct>" may set (0 = at once)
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

  // valid: S.Bus (or the host) is in charge. thr_cmd >= 0: the speed control's throttle, counts above stop, in
  // place of the throttle stick's (same ramps and gear cut, but not the limit L); -1: the stick. Returns the fields.
  ugv::Fields update(const uint16_t raw[16], bool valid, uint32_t now_ms, int32_t thr_cmd = -1)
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

    // Gear changed: speed to stop at once, never ramped down into the new direction. If a speed stick was up,
    // no speed until both are back at stop.
    if (f.gear != last_gear_) {
      last_gear_ = f.gear;
      thr_out_ = spd_out_ = 0;
      if (!at_stop) gear_cut_ = true;
    }
    if (gear_cut_ && at_stop) gear_cut_ = false;
    if (gear_cut_) thr = spd = 0;

    // Scale to the limit, then ramp: up slowly, down a little faster (fall_pct_ 0: at once).
    const uint32_t ms = dt > 100 ? 100 : dt;
    const uint32_t max_rise = rise_pct_ ? COUNTS_PER_PCT * (uint32_t)rise_pct_ * ms / 1000 : ugv::kFull;
    const uint32_t max_fall = fall_pct_ ? COUNTS_PER_PCT * (uint32_t)fall_pct_ * ms / 1000 : ugv::kFull;
    uint32_t thr_target = thr * limit_pct_ / 100;
    if (thr_cmd >= 0 && !gear_cut_) {  // the speed control's: not scaled by L (that is for the stick), up to full
      thr_target = (uint32_t)thr_cmd < ugv::kCentre ? (uint32_t)thr_cmd : ugv::kCentre;
    }
    thr_out_ = ramp(thr_out_, thr_target, max_rise, max_fall);
    spd_out_ = ramp(spd_out_, spd * limit_pct_ / 100, max_rise, max_fall);
    f.throttle = (uint16_t)(ugv::kCentre + thr_out_);
    f.rotate_speed = (uint16_t)(ugv::kCentre + spd_out_);
    // Smoothing, on the stick: at most centre-to-full in smooth_ms_, both ways. Then the travel limits.
    const uint32_t max_step = smooth_ms_ ? ugv::kCentre * (dt > 100 ? 100 : dt) / (uint32_t)smooth_ms_ : ugv::kFull;
    steer_in_ = slew(steer_in_, f.steering, max_step);
    rotate_in_ = slew(rotate_in_, f.rotate, max_step);
    f.steering = travel(steer_in_, STEER_LIMIT_PCT);
    f.rotate = travel(rotate_in_, rotate_pct_);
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

  bool set_rotate_limit(int pct)
  {
    if (pct < 1 || pct > ROTATE_LIMIT_MAX_PCT) return false;
    rotate_pct_ = pct;
    return true;
  }

  int rotate_limit() const { return rotate_pct_; }

  bool set_smooth(int ms)
  {
    if (ms < 0 || ms > SMOOTH_MAX_MS) return false;
    smooth_ms_ = ms;
    return true;
  }

  int smooth() const { return smooth_ms_; }

  bool set_fall(int pct)
  {
    if (pct < 0 || pct > FALL_MAX_PCT_PER_S) return false;
    fall_pct_ = pct;
    return true;
  }

  int fall() const { return fall_pct_; }

  bool set_rise(int pct)
  {
    if (pct < 0 || pct > RAMP_MAX_PCT_PER_S) return false;
    rise_pct_ = pct;
    return true;
  }

  int rise() const { return rise_pct_; }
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

  // How far above stop a speed channel is, in counts; inside the stop band, or below stop: 0.
  static uint32_t speed_dev(uint16_t v)
  {
    if (v <= ugv::kCentre + STOP_BAND_PCT * COUNTS_PER_PCT) return 0;
    return v - ugv::kCentre;
  }

private:

  static uint32_t ramp(uint32_t now, uint32_t target, uint32_t max_rise, uint32_t max_fall)
  {
    if (target >= now) return target - now > max_rise ? now + max_rise : target;
    return now - target > max_fall ? now - max_fall : target;
  }

  // Move from `now` towards `target` by at most `max_step` counts.
  static uint16_t slew(uint16_t now, uint16_t target, uint32_t max_step)
  {
    if (target > now) return (uint32_t)(target - now) > max_step ? (uint16_t)(now + max_step) : target;
    return (uint32_t)(now - target) > max_step ? (uint16_t)(now - max_step) : target;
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
    steer_in_ = rotate_in_ = ugv::kCentre;  // what the failsafe frame sends; re-arming starts from here
    state_ = why;
    return ugv::failsafe();
  }

  bool started_ = false, armed_ = false, holding_ = false, gear_cut_ = false;
  uint32_t hold_since_ = 0, last_ms_ = 0, thr_out_ = 0, spd_out_ = 0;
  uint8_t last_gear_ = ugv::kGearN;
  int limit_pct_ = SPEED_LIMIT_PCT;
  int rotate_pct_ = ROTATE_LIMIT_PCT;
  int smooth_ms_ = SMOOTH_MS;
  int fall_pct_ = FALL_PCT_PER_S;
  int rise_pct_ = RAMP_PCT_PER_S;
  uint16_t steer_in_ = ugv::kCentre, rotate_in_ = ugv::kCentre;
  State state_ = kDisarmed;
};

}  // namespace safe

// ── The speed controller (plain C++ as well: test_speed_pid.cpp checks it on a PC) ──────────────────────────────
namespace cruise {

// The gains: "G" over USB changes them until the next power-up; once tuned, put them here and reflash.
// These are a cautious start, from test_speed_pid.cpp's simulated UGVs: steady on all of them, SAFE and FULL, up to
// 0.6 km/h per % of throttle (kp 2 already swings there in the FULL build); 5-20 s to reach the target.
constexpr float KP = 1.0f;   // throttle % per km/h of error
constexpr float KI = 1.0f;   // throttle % per km/h of error, per second
constexpr float KD = 0.0f;   // throttle % per km/h/s the speed changes. Readings are whole numbers 1.1 s apart: noise
constexpr float KFF = 0.0f;  // throttle % per km/h of target, at once (feed-forward): steady throttle / speed
constexpr float OUT_MAX = 100.0f;              // the PID's throttle ceiling, %: all of it (L is for the stick only)
constexpr float READING_MAX = 500.0f;          // a reading above this is a bad decode, not a speed: ignored
constexpr uint32_t READING_TIMEOUT_MS = 2500;  // no reading this long: back to remote mode (one comes every 1.1 s)
constexpr float DT_MIN = 0.05f, DT_MAX = 3.0f; // the time between two readings, s, as the PID uses it

struct Gains
{
  float kp, ki, kd, kff;
};

// The last step: out = ff + p + i + d, clamped to 0..OUT_MAX. Throttle %.
struct Terms
{
  float ff, p, i, d, out;
};

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

class Pid
{
public:
  // dt > 0: a new reading, dt s after the one before: integrate, and differentiate the speed (not the error, so
  // a new target does not kick). dt = 0: only the target moved: ff and p again, the integral as it is.
  // Returns the throttle %, 0..out_max.
  float step(float target, float speed, float dt, float out_max)
  {
    const float e = target - speed;
    t.ff = g.kff * target;
    t.p = g.kp * e;
    if (dt > 0) {
      t.d = have_prev_ ? -g.kd * (speed - prev_) / dt : 0.0f;
      prev_ = speed;
      have_prev_ = true;
      // No windup: the integral does not grow while the output is pinned at a limit and the error pushes further.
      const float before = t.ff + t.p + i_ + t.d;
      if (!(before >= out_max && e > 0) && !(before <= 0 && e < 0)) i_ += g.ki * e * dt;
    }
    i_ = clampf(i_, -out_max, out_max);
    t.i = i_;
    t.out = clampf(t.ff + t.p + t.i + t.d, 0.0f, out_max);
    return t.out;
  }

  // A lower target: the integral down in proportion (the throttle a speed needs is about proportional to it), so
  // slowing down does not wait for it to unwind. Not for a higher target: that would surge.
  void scale_integral(float f) { i_ *= f; }

  void reset()
  {
    i_ = prev_ = 0.0f;
    have_prev_ = false;
    t = Terms{};
  }

  Gains g{KP, KI, KD, KFF};
  Terms t{};

private:
  float i_ = 0.0f, prev_ = 0.0f;
  bool have_prev_ = false;
};

// Why PID mode is on, or why it is not (why it ended, or why p / a speed was refused).
enum Why { kRemote, kOn, kAskedR, kStopped, kNotArmed, kNoGear, kGearChanged, kStick, kNoReading, kBad, kNotPid };

inline const char * text(Why w)
{
  switch (w) {
    case kRemote: return "remote mode";
    case kOn: return "PID mode";
    case kAskedR: return "r";
    case kStopped: return "S: stopped and disarmed";
    case kNotArmed: return "not armed (arm: gear N, throttle and rotation-speed sticks at stop, 2 s)";
    case kNoGear: return "gear switch in N: D or R first";
    case kGearChanged: return "the gear switch moved";
    case kStick: return "a speed stick is off stop: the remote has the throttle";
    case kNoReading: return "no speed reading for 2.5 s (speed_to_teensy.py running on the PC?)";
    case kBad: return "not a speed";
    case kNotPid: return "remote mode: p first";
  }
  return "?";
}

// What the speed control needs from the rest, each frame.
struct In
{
  bool armed;           // the guard is armed and the radio (or the host) is in charge
  uint8_t gear;         // the gear switch: ugv::kGearR / kGearN / kGearD
  bool sticks_at_stop;  // throttle and rotation speed sticks both inside the stop band
};

// The In, from the channels in force. armed: the guard is armed and the radio (or the host) is in charge.
inline In inputs(const uint16_t raw[16], bool armed)
{
  const uint16_t thr = ugv::channel_value(raw[ugv::kChThrottle - 1], ugv::calib_for(ugv::kChThrottle));
  const uint16_t spd = ugv::channel_value(raw[ugv::kChRotateSpeed - 1], ugv::calib_for(ugv::kChRotateSpeed));
  return {armed, ugv::gear_byte(raw[ugv::kChGear - 1]),
          safe::Guard::speed_dev(thr) == 0 && safe::Guard::speed_dev(spd) == 0};
}

class SpeedControl
{
public:
  // "p": PID mode, target 0 (throttle at stop) until a speed is typed. Returns kOn, or why not.
  Why enter(const In & in, uint32_t now_ms)
  {
    if (!in.armed) return kNotArmed;
    if (in.gear != ugv::kGearD && in.gear != ugv::kGearR) return kNoGear;
    if (!in.sticks_at_stop) return kStick;
    if (!fresh(now_ms)) return kNoReading;
    if (!on_) {
      pid.reset();
      target_ = 0.0f;
    }
    on_ = true;
    gear_ = in.gear;
    why_ = kOn;
    pid.step(target_, speed_, 0.0f, OUT_MAX);
    return kOn;
  }

  // A typed speed, km/h, in PID mode: the new target, applied at once. 0: throttle to stop, still PID mode.
  Why set_target(float kmh)
  {
    if (!on_) return kNotPid;
    if (!(kmh >= 0 && kmh <= 1e6f)) return kBad;  // NaN, inf, negative
    if (kmh < target_) pid.scale_integral(kmh / target_);
    target_ = kmh;
    pid.step(target_, speed_, 0.0f, OUT_MAX);
    return kOn;
  }

  // "M": a reading of the UGV's speed, km/h. In PID mode: one PID step. False if not a speed (then ignored).
  bool reading(float kmh, uint32_t now_ms)
  {
    if (!(kmh >= 0 && kmh <= READING_MAX)) return false;
    const float dt = seen_ ? (float)(now_ms - read_ms_) / 1000.0f : DT_MAX;
    speed_ = kmh;
    read_ms_ = now_ms;
    seen_ = true;
    if (on_) pid.step(target_, speed_, clampf(dt, DT_MIN, DT_MAX), OUT_MAX);
    return true;
  }

  // Every frame, before the guard: the throttle in counts above stop, or -1: the remote's stick, as without this.
  int32_t frame(const In & in, uint32_t now_ms)
  {
    if (!on_) return -1;
    if (!in.armed) return cancel(kNotArmed);
    if (in.gear != gear_) return cancel(kGearChanged);
    if (!in.sticks_at_stop) return cancel(kStick);
    if (!fresh(now_ms)) return cancel(kNoReading);
    return (int32_t)(clampf(pid.t.out, 0.0f, OUT_MAX) * safe::COUNTS_PER_PCT + 0.5f);
  }

  // Remote mode now, the target back to 0. Returns -1 (the stick), for frame().
  int32_t cancel(Why why)
  {
    on_ = false;
    target_ = 0.0f;
    why_ = why;
    pid.reset();
    return -1;
  }

  bool on() const { return on_; }
  float target() const { return target_; }
  float speed() const { return speed_; }
  bool seen() const { return seen_; }
  uint32_t age_ms(uint32_t now_ms) const { return now_ms - read_ms_; }
  bool fresh(uint32_t now_ms) const { return seen_ && now_ms - read_ms_ < READING_TIMEOUT_MS; }
  Why why() const { return why_; }

  Pid pid;

private:
  bool on_ = false, seen_ = false;
  float target_ = 0.0f, speed_ = 0.0f;
  uint32_t read_ms_ = 0;
  uint8_t gear_ = ugv::kGearN;
  Why why_ = kRemote;
};

}  // namespace cruise

// ── USB input (plain C++ too: test_speed_pid.cpp checks it) ─────────────────────────────────────────────────────
namespace console {

constexpr char LINK = 0x02;      // STX: a line from speed_to_teensy.py follows, up to LF
constexpr uint8_t LINE_MAX = 63;

// Two senders share the USB serial: you, typing in a serial monitor (a byte per key, no echo of its own), and
// speed_to_teensy.py (STX "M <speed>" LF per reading, each in one write, so it arrives in one piece). They are kept
// apart: a reading that comes between two keys does not land in the line being typed.
class LineIn
{
public:
  enum Got { kNothing, kKey, kErase, kTyped, kLink };

  Got feed(char c)
  {
    if (c == LINK) {
      in_link_ = true;
      link_len_ = 0;
      return kNothing;
    }
    if (in_link_) {
      if (c == '\n' || c == '\r') {
        in_link_ = false;
        link_[link_len_] = '\0';
        return link_len_ ? kLink : kNothing;
      }
      if (link_len_ < LINE_MAX) link_[link_len_++] = c;
      return kNothing;
    }
    if (esc_ == 1) {  // an escape sequence (arrow keys ...): skipped
      esc_ = (c == '[' || c == 'O') ? 2 : 0;
      return kNothing;
    }
    if (esc_ == 2) {
      if (c >= 0x40 && c <= 0x7E) esc_ = 0;
      return kNothing;
    }
    if (c == 0x1B) {
      esc_ = 1;
      return kNothing;
    }
    if (c == '\n' || c == '\r') {
      if (!len_) return kNothing;  // an empty line, or the LF of CR LF
      line_[len_] = '\0';
      len_ = 0;
      return kTyped;
    }
    if (c == '\b' || c == 0x7F) {
      if (!len_) return kNothing;
      len_--;
      return kErase;
    }
    if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7E || len_ >= LINE_MAX) return kNothing;
    line_[len_++] = c;
    return kKey;
  }

  char * line() { return line_; }        // after kTyped
  char * link() { return link_; }        // after kLink
  const char * keys() const { return line_; }  // the keys typed so far: typing() of them
  uint8_t typing() const { return len_; }

private:
  char line_[LINE_MAX + 1] = {}, link_[LINE_MAX + 1] = {};
  uint8_t len_ = 0, link_len_ = 0, esc_ = 0;
  bool in_link_ = false;
};

}  // namespace console


#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#ifdef UGV_FULL_SPEED
#define BANNER "SPEED-PID-FULL v2"
#else
#define BANNER "SPEED-PID-SAFE v2"
#endif
#define SBUS_IN Serial1      // RX1 pin 0: S.Bus in (inverted). TX1 pin 1: not used
#define UGV_OUT Serial2      // TX2 pin 8: the UGV frame out (plain). RX2 pin 7: not used
#define RX_GAP_US 2500       // silence before a byte that makes it a frame start
#define RX_TIMEOUT_MS 100    // no S.Bus this long: the radio is lost
#define OVERRIDE_MS 500      // the host's overrides lapse this long after its last command
#define SETTLE_MS 300        // a new state is printed once it has held this long (a stick on the stop band's edge)

static uint8_t sb_buf[ugv::kSbusLen];
static uint8_t sb_idx = 0;
static uint32_t sb_last_byte_us = 0;
static uint16_t rx_raw[16];
static bool rx_seen = false, rx_failsafe = false;
static uint32_t rx_last_ms = 0, rx_frames = 0, rx_bad = 0, sb_bytes = 0;

static uint16_t ov_raw[16];
static bool ov_on[16];
static bool host_seen = false;
static uint32_t host_last_ms = 0;

static safe::Guard guard;
static cruise::SpeedControl speed_ctl;
static console::LineIn usb_in;
static ugv::Fields out = ugv::failsafe();
static uint8_t out_frame[ugv::kFrameLen];
static uint32_t frames_sent = 0, readings = 0, readings_bad = 0;
static elapsedMicros since_frame;
static int state_shown = -1;  // report_state(): what it printed last (-1: print the state again)
static uint8_t tx_extra[128];

static void usb_write(const char * s, int n)
{
  if (Serial.availableForWrite() >= n) Serial.write(s, n);  // only when it fits: a stalled host never stalls the UGV
}

// One line to USB. A half-typed line is printed over, then typed out again below it, so what the Teensy says
// never lands in the middle of what you type.
static void say(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char * fmt, ...)
{
  char buf[400];
  const int typing = usb_in.typing();
  int n = 0;
  if (typing) buf[n++] = '\r';
  va_list ap;
  va_start(ap, fmt);
  const int m = vsnprintf(buf + n, 300, fmt, ap);
  va_end(ap);
  if (m < 0) return;
  n += min(m, 299);
  while (typing && n < typing + 3) buf[n++] = ' ';  // covers "> " and the keys
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (typing) {
    buf[n++] = '>';
    buf[n++] = ' ';
    memcpy(buf + n, usb_in.keys(), typing);
    n += typing;
  }
  usb_write(buf, n);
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

static cruise::In control_in()
{
  uint16_t raw[16];
  effective_raw(raw);
  return cruise::inputs(raw, (rx_alive() || overriding()) && guard.armed());
}

static float throttle_pct() { return (float)((int32_t)out.throttle - (int32_t)ugv::kCentre) / safe::COUNTS_PER_PCT; }

static void poll_sbus()
{
  while (SBUS_IN.available()) {
    const uint8_t c = SBUS_IN.read();
    const uint32_t now = micros();
    sb_bytes++;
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
  const bool valid = rx_alive() || overriding();
  const uint32_t now = millis();
  const bool was_on = speed_ctl.on();
  const int32_t thr_cmd = speed_ctl.frame(cruise::inputs(raw, valid && guard.armed()), now);
  if (was_on && !speed_ctl.on()) say("REMOTE mode: %s", cruise::text(speed_ctl.why()));
  out = guard.update(raw, valid, now, thr_cmd);
  ugv::build(out, out_frame);
  UGV_OUT.write(out_frame, ugv::kFrameLen);
  frames_sent++;
}

// Why the radio is lost: 0 nothing on pin 0, 1 bytes but no good frame, 2 the receiver's failsafe, 3 frames stopped.
static uint8_t radio_why()
{
  const bool fresh = rx_seen && millis() - rx_last_ms < RX_TIMEOUT_MS;
  if (fresh && rx_failsafe) return 2;
  const bool bytes = sb_bytes > 0 && micros() - sb_last_byte_us < RX_TIMEOUT_MS * 1000UL;
  if (bytes) return 1;
  return rx_seen ? 3 : 0;
}

// What arming still needs: 1 gear switch to N, 2 throttle stick to stop, 4 rotation-speed stick to stop.
static uint8_t arm_needs()
{
  uint16_t raw[16];
  effective_raw(raw);
  const ugv::Fields f = ugv::from_sbus(raw);
  return (f.gear != ugv::kGearN ? 1 : 0) | (safe::Guard::speed_dev(f.throttle) ? 2 : 0) |
         (safe::Guard::speed_dev(f.rotate_speed) ? 4 : 0);
}

// The guard's state, printed when it changes (and has held SETTLE_MS); disarmed: what arming still needs.
static void report_state()
{
  static int seen = -1;
  static uint32_t since = 0;
  const safe::Guard::State st = guard.state();
  const bool waiting = st == safe::Guard::kDisarmed || st == safe::Guard::kStopped;
  const uint8_t need = waiting ? arm_needs() : st == safe::Guard::kLost ? radio_why() : 0;
  const int key = (int)st * 8 + need;
  const uint32_t now = millis();
  if (key != seen) {
    seen = key;
    since = now;
  }
  if (seen == state_shown || now - since < SETTLE_MS) return;
  state_shown = seen;
  switch (st) {
    case safe::Guard::kLost: {
      static const char * const why[] = {
          "no S.Bus on pin 0 (receiver powered? S.Bus wire to pin 0? GND shared?)",
          "S.Bus garbled (wire / GND?)",
          "receiver in failsafe: remote off, out of range or not bound",
          "S.Bus stopped (receiver lost power?)"};
      say("RADIO LOST: %s, disarmed", why[need & 3]);
      break;
    }
    case safe::Guard::kKill: say("KILL SWITCH: disarmed"); break;
    case safe::Guard::kArming: say("arming: hold 2 s"); break;
    case safe::Guard::kArmed: say("ARMED, %s", speed_ctl.on() ? "PID mode" : "remote mode (p = PID mode)"); break;
    case safe::Guard::kGearCut: say("GEAR CHANGED with the throttle up: throttle stick back to stop"); break;
    default:
      say("%s. To arm:%s%s%s hold 2 s", st == safe::Guard::kStopped ? "STOPPED (S)" : "DISARMED",
          need & 1 ? " gear switch to N," : "", need & 2 ? " throttle stick to stop," : "",
          need & 4 ? " rotation-speed stick to stop," : "");
  }
}

// PID mode: one line per speed reading.
static void say_pid()
{
  const cruise::Terms & t = speed_ctl.pid.t;
  const cruise::Gains & g = speed_ctl.pid.g;
  char more[40] = "";
  if (g.kd != 0 || g.kff != 0) snprintf(more, sizeof more, " d %.1f ff %.1f", t.d, t.ff);
  say("target %5.1f | speed %5.1f | throttle %5.1f%% (p %.1f i %.1f%s)", speed_ctl.target(), speed_ctl.speed(),
      throttle_pct(), t.p, t.i, more);
}

static void say_status()
{
  const uint32_t now = millis();
  char speed[48];
  if (!speed_ctl.seen()) {
    snprintf(speed, sizeof speed, "none (speed_to_teensy.py?)");
  } else {
    snprintf(speed, sizeof speed, "%.1f (%.1f s ago)", speed_ctl.speed(), speed_ctl.age_ms(now) / 1000.0f);
  }
  const cruise::Gains & g = speed_ctl.pid.g;
  say("%s %s | %s mode | gear %c | target %.1f | speed %s | throttle %.1f%%", BANNER,
      safe::Guard::name(guard.state()), speed_ctl.on() ? "PID" : "remote", ugv::gear_letter(out.gear),
      speed_ctl.target(), speed, throttle_pct());
  say("kp %g ki %g kd %g kff %g | stick limit %d%% | ramps up %d down %d %%/s | readings %lu bad %lu | S.Bus bytes %lu "
      "frames %lu bad %lu%s", g.kp, g.ki, g.kd, g.kff, guard.limit(), guard.rise(), guard.fall(),
      (unsigned long)readings, (unsigned long)readings_bad, (unsigned long)sb_bytes, (unsigned long)rx_frames,
      (unsigned long)rx_bad, rx_failsafe ? " (failsafe)" : "");
}

static void say_help()
{
  say("p = PID mode, then a speed in km/h + Enter (0 = stop) | r = remote mode | s = STOP | ? = status");
  say("g kp ki kd [kff] = gains | l <pct> = stick limit | a / b <pct/s> = ramps up / down | m <speed> = a reading");
}

static bool parse_long(char *& p, long & v)
{
  char * end;
  v = strtol(p, &end, 10);
  if (end == p) return false;
  p = end;
  return true;
}

static bool parse_float(char *& p, float & v)
{
  char * end;
  v = strtof(p, &end);
  if (end == p) return false;
  p = end;
  return true;
}

static void say_gains()
{
  const cruise::Gains & g = speed_ctl.pid.g;
  say("gains: kp %g ki %g kd %g kff %g", g.kp, g.ki, g.kd, g.kff);
}

static void handle(char * s)
{
  while (*s == ' ' || *s == '\t') s++;
  if (!*s) return;
  char cmd = toupper(*s);
  char * p = s + 1;
  if (isdigit((unsigned char)*s) || *s == '.') {  // a bare number: the target speed
    cmd = 'V';
    p = s;
  }
  long a, b;
  host_seen = true;
  host_last_ms = millis();
  switch (cmd) {
    case 'P': {
      const cruise::Why w = speed_ctl.enter(control_in(), millis());
      if (w == cruise::kOn) {
        say("PID mode: type a speed in km/h + Enter (0 = stop, r = remote mode)");
      } else {
        say("ERR p: %s", cruise::text(w));
      }
      break;
    }
    case 'R':  // remote mode; the host's channel overrides go too
      for (int i = 0; i < 16; i++) ov_on[i] = false;
      if (speed_ctl.on()) speed_ctl.cancel(cruise::kAskedR);
      say("REMOTE mode");
      break;
    case 'V': {
      float v;
      if (!parse_float(p, v)) {
        say("ERR usage: <speed in km/h>");
        return;
      }
      const cruise::Why w = speed_ctl.set_target(v);
      if (w == cruise::kOn) {
        say("target %.1f km/h", speed_ctl.target());
      } else {
        say("ERR %s", cruise::text(w));
      }
      break;
    }
    case 'M': {
      float v;
      if (!parse_float(p, v) || !speed_ctl.reading(v, millis())) {
        readings_bad++;
        say("ERR not a speed reading: %s", s);
        return;
      }
      readings++;
      if (speed_ctl.on()) say_pid();
      break;
    }
    case 'G': {
      float g[4];
      int n = 0;
      while (n < 4 && parse_float(p, g[n])) n++;
      if (n == 0) {
        say_gains();
        break;
      }
      bool ok = n >= 3;
      for (int i = 0; i < n; i++) ok = ok && g[i] >= 0 && g[i] <= 1000;
      if (!ok) {
        say("ERR usage: g <kp> <ki> <kd> [<kff>], each 0..1000");
        return;
      }
      speed_ctl.pid.g = {g[0], g[1], g[2], n == 4 ? g[3] : speed_ctl.pid.g.kff};
      say_gains();
      break;
    }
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
    case 'K':
      say("OK K");
      break;
    case 'S':
      speed_ctl.cancel(cruise::kStopped);
      guard.stop();
      say("STOP: disarmed, remote mode");
      break;
    case 'L':
      if (!parse_long(p, a) || !guard.set_limit((int)a)) {
        say("ERR usage: L <1-%d> (the stick's limit; the PID has none)", safe::SPEED_LIMIT_MAX_PCT);
        return;
      }
      say("OK L %d", guard.limit());
      break;
    case 'T':
      if (!parse_long(p, a) || !guard.set_rotate_limit((int)a)) {
        say("ERR usage: T <1-%d>", safe::ROTATE_LIMIT_MAX_PCT);
        return;
      }
      say("OK T %d", guard.rotate_limit());
      break;
    case 'F':
      if (!parse_long(p, a) || !guard.set_smooth((int)a)) {
        say("ERR usage: F <0-%d> (ms centre to full, 0 = off)", safe::SMOOTH_MAX_MS);
        return;
      }
      say("OK F %d", guard.smooth());
      break;
    case 'A':
      if (!parse_long(p, a) || !guard.set_rise((int)a)) {
        say("ERR usage: A <0-%d> (%% of full speed per second the speed may rise, 0 = at once)",
            safe::RAMP_MAX_PCT_PER_S);
        return;
      }
      say("OK A %d", guard.rise());
      break;
    case 'B':
      if (!parse_long(p, a) || !guard.set_fall((int)a)) {
        say("ERR usage: B <0-%d> (%% of full speed per second the speed may fall, 0 = at once)",
            safe::FALL_MAX_PCT_PER_S);
        return;
      }
      say("OK B %d", guard.fall());
      break;
    case '?':
      say_status();
      break;
    case 'H':
      say_help();
      break;
    default:
      say("ERR unknown: %s (h = help)", s);
  }
}

static void poll_usb()
{
  while (Serial.available()) {
    const char c = (char)Serial.read();
    switch (usb_in.feed(c)) {
      case console::LineIn::kKey:  // the serial monitor does not echo: the Teensy does
        if (usb_in.typing() == 1) usb_write("> ", 2);
        usb_write(&c, 1);
        break;
      case console::LineIn::kErase:
        if (usb_in.typing()) {
          usb_write("\b \b", 3);
        } else {
          usb_write("\r   \r", 5);
        }
        break;
      case console::LineIn::kTyped:
        usb_write("\r\n", 2);
        handle(usb_in.line());
        break;
      case console::LineIn::kLink:
        handle(usb_in.link());
        break;
      default:
        break;
    }
  }
}

void setup()
{
  Serial.begin(115200);                    // USB: the rate is ignored
  SBUS_IN.begin(100000, SERIAL_8E2_RXINV); // inverted S.Bus
  UGV_OUT.begin(100000, SERIAL_8E2);       // the frame, plain, as the module sent it
  UGV_OUT.addMemoryForWrite(tx_extra, sizeof tx_extra);
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop()
{
  poll_sbus();
  poll_usb();
  if (host_seen && millis() - host_last_ms >= OVERRIDE_MS) {
    for (int i = 0; i < 16; i++) ov_on[i] = false;
  }
  send_frame();
  // A serial monitor just opened: who this is, how to use it, and the state again.
  static bool usb_was = false;
  const bool usb = (bool)Serial;
  if (usb && !usb_was) {
    say("%s", BANNER);
    say_help();
    state_shown = -1;
  }
  usb_was = usb;
  report_state();
  // LED: on = armed; slow blink = disarmed / arming / stopped; fast blink = radio lost or kill switch.
  const safe::Guard::State st = guard.state();
  const bool fast = st == safe::Guard::kLost || st == safe::Guard::kKill;
  digitalWriteFast(LED_BUILTIN, guard.armed() || (millis() % (fast ? 200 : 1000)) < (fast ? 100 : 80));
}

#endif  // ARDUINO
