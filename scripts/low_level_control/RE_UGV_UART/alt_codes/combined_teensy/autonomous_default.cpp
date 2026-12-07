// DEFAULT (normal working): autonomous_safe.cpp with UGV_FULL_SPEED defined: every cap at 100 %, the DGX's caps too,
// quicker ramps; the same arming, failsafe, host gate, gear cut and smoothing. To flash it, put this file in src/
// instead of autonomous_safe.cpp (with combined/usb_names.c), then pio run -t upload. The banner then says
// UGV-AUTONOMOUS-DEFAULT.
#define UGV_FULL_SPEED 1
// The UGV's drive firmware for AUTONOMY: Teensy 4.1, S.Bus -> UART, with the DGX able to drive.
//
// Built on src/sbus_to_uart_safe.cpp (the frame, the mapping and every guard are the same code), with one thing
// added: a HOST GATE that decides, frame by frame, whether the DGX may drive. The remote is the safety pilot and
// always wins; while the DGX does not drive, this board drives exactly like sbus_to_uart_safe.cpp.
//
//   BAYCKRC receiver --S.Bus--> pin 0 (RX1)  [Teensy 4.1]  pin 8 (TX2) --UART frame--> UGV controller
//   DGX --USB serial--> Teensy: "H 1" to take the drive, then "D <gear> <thr> <steer> <speed> <rotate>" at 25 Hz
//
//   Where it is, in RE_UGV_UART/:
//     combined/autonomous_safe.cpp + combined/usb_names.c    what this board runs when the vehicle runs with the
//              DGX and the console (the Qt app): move src/sbus_to_uart_safe.cpp out of src/ and these two in
//              (usb_names.c names the board UGV-DRIVE: that is how the DGX finds it), then pio run -t upload.
//              Swap them back for the remote-only firmware. One firmware in src/ at a time.
//     alt_codes/combined_teensy/    both settings (a copy of this file, and the DEFAULT one) and the PC test.
//
//   Two settings, as sbus_to_uart has them:
//     SAFE     (this file, autonomous_safe.cpp): for first runs and tests. Everyone: speed
//              capped at 10 % (max 30 % over USB), rotate travel 30 %, slow ramps, steering smoothed. The DGX, on
//              top of that, may never go above HOST_SPEED_MAX_PCT (10 %) whatever "L" says, and has its steering
//              travel, rotate travel and steering rate cut further (HOST_* below).
//     DEFAULT  (alt_codes/combined_teensy/autonomous_default.cpp: this file with UGV_FULL_SPEED defined): normal
//              working. Every cap at 100 %, quicker ramps; the same arming, failsafe, gate, gear cut and smoothing.
//              It goes in src/ instead of autonomous_safe.cpp (with usb_names.c).
//   The banner says which one runs: UGV-AUTONOMOUS-SAFE or UGV-AUTONOMOUS-DEFAULT.
//
//   Test on a PC (no Teensy), from RE_UGV_UART/:  see alt_codes/combined_teensy/test_autonomous.cpp, first line.
//
// WHO DRIVES (namespace safe, class HostGate):
//
//   REMOTE  at power-on, and after anything below. The DGX's channels are ignored; the remote drives exactly as
//           with sbus_to_uart_safe.cpp (arming, limits, ramps, failsafe).
//   DGX     only after "H 1", and only while ALL of these hold, checked every frame (22 ms):
//             - the radio link is up (HOST_NEEDS_RC; the remote is the safety pilot)
//             - the remote is HANDS-OFF: gear switch at N, all four drive sticks within TAKEOVER_BAND_PCT of rest
//             - the mode switch (MODE_CH, if set) is high, and the kill switch (KILL_CH, if set) is not
//             - the DGX has sent a command in the last OVERRIDE_MS (500 ms)
//           The moment one fails the drive goes back to the remote and STAYS there: the DGX has to send "H 1"
//           again, and that is refused unless the remote is hands-off. So a pilot who touches a stick or flips
//           the gear switch has the vehicle, and the DGX cannot take it back by itself.
//   STOP    "S" disarms (as before) and hands the drive back to the remote.
//
// LIMITS WHILE THE DGX DRIVES (SAFE build; DEFAULT: all 100 %, no extra smoothing). The guard applies them on the
// DGX's frames only, on top of the limits everyone has, so the pilot keeps full authority to recover:
//   speed (throttle and rotation speed)  min(L, HOST_SPEED_MAX_PCT)   10 % of full speed; "L" cannot raise it
//   steering travel                      HOST_STEER_MAX_PCT           50 % of the stick's travel
//   rotate travel (pivot direction)      min(T, HOST_ROTATE_MAX_PCT)  30 %
//   steering / rotate rate               at least HOST_SMOOTH_MIN_MS  centre to full in no less than 1 s
//
//   Taking over from the remote: the vehicle is driving in D under the DGX; the pilot moves a stick. The remote's
//   gear switch is still at N, so the guard sees a gear change D -> N and cuts the speed at once: the vehicle
//   stops, then the pilot selects D/R and drives.
//
//   Arming is unchanged: gear N and both speed channels at stop for 2 s, from whoever drives. The remote resting
//   hands-off arms it; so does the DGX sending "D N 0 0 0 0" for 2 s after "H 1".
//
// Host (DGX), USB, one command per line:
//   H <0|1>      take (1) or give back (0) the drive. Answered "OK H 1" or "ERR H <reason>".
//   D <g> <thr> <steer> <speed> <rotate>
//                the whole drive in one line, applied only while the DGX drives; answered only on error (it is
//                sent at 25 Hz). g = R | N | D. thr 0..100 (% of stick, above stop), steer -100..100 (+ right),
//                speed 0..100 (rotation speed, % of stick), rotate -100..100 (+ right).
//   C <ch> <us>  one channel 1..16 to 1000..2000 us (bench tests; also only while the DGX drives)
//   N | R | X <ch>   all channels neutral | release all | release one
//   K  keep alive    S  STOP: disarm now, drive back to the remote    ?  status
//   L <pct>  speed limit    T <pct>  rotate travel    F <ms>  steering smoothing    A / B <pct>  rise / fall rates
//   P <0|1|2>    status print off / human-readable / machine-readable ("ST key=value ...", 10 Hz). Besides what
//                goes to the UGV (gear thr spd steer rot), "ST" carries the remote's own sticks, whoever drives:
//                rgear (R N D, - with the radio down) rthr rsteer rspd rrot, % of travel -100..100, 0 = centre.
//
// SUGGESTED FIRST TESTS, in this order:
//   1. Bench, no UGV: USB-TTL adapter on pin 8, python3 uart_sniff.py --decode --changes, and a
//      serial terminal on the Teensy. "H 1" with the remote off: ERR H rc_lost. Remote on, sticks at rest, gear N:
//      "H 1" -> OK. "D N 0 0 0 0" for 2 s: ARMED. "D D 50 0 0 0": throttle climbs to 20000 + 5 % at 10 %/s. Move
//      the steering stick: the drive drops back to the remote at once (ST ... host=0 why=rc_stick).
//   2. UGV on blocks, tracks off the ground: the same, then stop sending D: the tracks stop within 0.5 s.
//   3. On the ground, open space, someone at the UGV's power switch, the remote in hand, limit 10 %.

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

// Raw S.Bus -> 0..40000, 20000 at the centre (reproduces the CH32V003 module's numbers).
inline uint16_t channel_value(uint16_t raw, const Calib & c)
{
  if (raw <= c.lo) return 0;
  if (raw >= c.hi) return kFull;
  if (raw <= c.mid) return (uint16_t)((uint32_t)(raw - c.lo) * kCentre / (c.mid - c.lo));
  return (uint16_t)(kCentre + (uint32_t)(raw - c.mid) * kCentre / (c.hi - c.mid));
}

// The remote's pulse width -> raw S.Bus: what the receiver would send. For the host's channels.
inline uint16_t raw_from_us(long us, const Calib & c)
{
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;
  const uint32_t v = (uint32_t)(us - 1000) * 40;  // 0..40000
  if (v <= kCentre) return (uint16_t)(c.lo + (v * (c.mid - c.lo) + kCentre / 2) / kCentre);
  return (uint16_t)(c.mid + ((v - kCentre) * (c.hi - c.mid) + kCentre / 2) / kCentre);
}

inline int us_from_raw(uint16_t raw, const Calib & c) { return 1000 + (channel_value(raw, c) + 20) / 40; }

// The gear switch's three positions sit at raw ~191 (D), ~1004 (N), ~1792 (R): split halfway between.
// (So the host's D is 1000 us and R is 2000 us.)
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

// The remote's sticks and gear switch as the operator holds them, before any guard: % of travel, -100..100,
// 0 = centre (for throttle and rotation speed: stop; below it is negative, and the UGV ignores it). The status
// line carries them, so the DGX's console can show what the remote is doing, whoever drives.
struct RcSticks
{
  char gear;  // R N D
  int thr, steer, speed, rotate;
};

inline int stick_pct(uint16_t raw, int ch) { return ((int)channel_value(raw, calib_for(ch)) - (int)kCentre) / 200; }

inline RcSticks rc_sticks(const uint16_t raw[16])
{
  return {gear_letter(gear_byte(raw[kChGear - 1])), stick_pct(raw[kChThrottle - 1], kChThrottle),
          stick_pct(raw[kChSteering - 1], kChSteering), stick_pct(raw[kChRotateSpeed - 1], kChRotateSpeed),
          stick_pct(raw[kChRotate - 1], kChRotate)};
}

// CRC-8: poly 0x07, init 0, no reflection, no final xor (CRC-8/SMBUS).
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
  out[1] = crc8(out + 2, 11);  // bytes 2..12
  out[14] = crc8(out, 14);     // bytes 0..13, with byte 1 already in place
}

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

}  // namespace ugv

// ── The guards and the host gate (plain C++: alt_codes/combined_teensy/test_autonomous.cpp checks them on a PC) ──────────────────────────────────
namespace safe {

#ifdef UGV_FULL_SPEED
constexpr int SPEED_LIMIT_PCT = 100;      // full stick = this % of full speed (throttle, rotation speed)
constexpr int SPEED_LIMIT_MAX_PCT = 100;  // the most "L <pct>" may set
constexpr int ROTATE_LIMIT_PCT = 100;     // rotate channel (left stick, bytes 2-3) travel, % of full
constexpr int RAMP_PCT_PER_S = 50;        // speed rises at most this % of full speed per second
constexpr int FALL_PCT_PER_S = 80;        // ... and falls at most this fast
// While the DGX drives, on top of the above: no extra cap in the DEFAULT build.
constexpr int HOST_SPEED_MAX_PCT = 100;   // speed, % of full speed, whatever "L" says
constexpr int HOST_STEER_MAX_PCT = 100;   // steering travel, % of the stick's
constexpr int HOST_ROTATE_MAX_PCT = 100;  // rotate travel, % of full
constexpr int HOST_SMOOTH_MIN_MS = 0;     // steering / rotate: centre to full takes at least this long
#else
constexpr int SPEED_LIMIT_PCT = 10;
constexpr int SPEED_LIMIT_MAX_PCT = 30;
constexpr int ROTATE_LIMIT_PCT = 30;      // (on the UGV, 2026-12-05: no pivot at 10 %, pivots at 30 %)
constexpr int RAMP_PCT_PER_S = 10;
constexpr int FALL_PCT_PER_S = 40;
constexpr int HOST_SPEED_MAX_PCT = 10;    // the DGX never above 10 % of full speed, even after "L 30"
constexpr int HOST_STEER_MAX_PCT = 50;    // the DGX's steering: half the stick's travel
constexpr int HOST_ROTATE_MAX_PCT = 30;   // the DGX's pivot direction: as the remote's (30 % pivots, 10 % does not)
constexpr int HOST_SMOOTH_MIN_MS = 1000;  // the DGX's steering: centre to full in no less than 1 s
#endif
constexpr int ROTATE_LIMIT_MAX_PCT = 100;
constexpr int RAMP_MAX_PCT_PER_S = 200;
constexpr int SMOOTH_MS = 500;            // steering and rotate: centre to full stick takes at least this long
constexpr int SMOOTH_MAX_MS = 2000;
constexpr int STEER_LIMIT_PCT = 100;
constexpr int FALL_MAX_PCT_PER_S = 200;
constexpr int STOP_BAND_PCT = 3;          // within this % of stop counts as stop
constexpr uint32_t ARM_HOLD_MS = 2000;    // gear N and both speed channels at stop this long to arm
constexpr int KILL_CH = 0;                // remote switch channel (1..16) that disarms when high; 0 = none
constexpr int KILL_US = 1700;
constexpr uint16_t RAW_MIN = 100, RAW_MAX = 1950;  // a used channel outside this: the S.Bus frame is bad

// The host gate's settings.
constexpr bool HOST_NEEDS_RC = true;      // the DGX drives only while the radio link is up. false: beyond radio
                                          // range, the DGX's 0.5 s silence stop and its e-stop are all that remain
constexpr int MODE_CH = 0;                // remote switch (1..16) that must be HIGH for the DGX to drive; 0 = none,
                                          // then hands-off (gear N, sticks at rest) is the permission
constexpr int MODE_US = 1700;             //   "high" = above this many us
constexpr int TAKEOVER_BAND_PCT = 10;     // a remote stick further than this from rest takes the drive back
constexpr uint32_t HOST_SILENT_MS = 500;  // no command from the DGX this long: the drive goes back to the remote

constexpr uint32_t COUNTS_PER_PCT = ugv::kCentre / 100;  // 200 counts: one % of full speed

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

  // valid: someone (the remote, or the DGX through the gate) is in charge. host: the DGX is, and its tighter
  // limits apply (HOST_*). Returns the fields to send.
  ugv::Fields update(const uint16_t raw[16], bool valid, uint32_t now_ms, bool host = false)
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

    if (f.gear != last_gear_) {
      last_gear_ = f.gear;
      thr_out_ = spd_out_ = 0;
      if (!at_stop) gear_cut_ = true;
    }
    if (gear_cut_ && at_stop) gear_cut_ = false;
    if (gear_cut_) thr = spd = 0;

    const uint32_t ms = dt > 100 ? 100 : dt;
    const uint32_t max_rise = rise_pct_ ? COUNTS_PER_PCT * (uint32_t)rise_pct_ * ms / 1000 : ugv::kFull;
    const uint32_t max_fall = fall_pct_ ? COUNTS_PER_PCT * (uint32_t)fall_pct_ * ms / 1000 : ugv::kFull;
    const uint32_t limit = (uint32_t)(host ? host_limit() : limit_pct_);
    thr_out_ = ramp(thr_out_, thr * limit / 100, max_rise, max_fall);
    spd_out_ = ramp(spd_out_, spd * limit / 100, max_rise, max_fall);
    f.throttle = (uint16_t)(ugv::kCentre + thr_out_);
    f.rotate_speed = (uint16_t)(ugv::kCentre + spd_out_);
    const int smooth = host && smooth_ms_ < HOST_SMOOTH_MIN_MS ? HOST_SMOOTH_MIN_MS : smooth_ms_;
    const uint32_t max_step = smooth ? ugv::kCentre * (dt > 100 ? 100 : dt) / (uint32_t)smooth : ugv::kFull;
    steer_in_ = slew(steer_in_, f.steering, max_step);
    rotate_in_ = slew(rotate_in_, f.rotate, max_step);
    f.steering = travel(steer_in_, host ? host_steer_limit() : STEER_LIMIT_PCT);
    f.rotate = travel(rotate_in_, host ? host_rotate_limit() : rotate_pct_);
    state_ = gear_cut_ ? kGearCut : kArmed;
    return f;
  }

  void stop() { disarm(kStopped); }

  bool set_limit(int pct)
  {
    if (pct < 1 || pct > SPEED_LIMIT_MAX_PCT) return false;
    limit_pct_ = pct;
    return true;
  }
  int limit() const { return limit_pct_; }
  // What the DGX gets: never more than everyone's limit, never more than its own cap.
  int host_limit() const { return limit_pct_ < HOST_SPEED_MAX_PCT ? limit_pct_ : HOST_SPEED_MAX_PCT; }
  static int host_steer_limit() { return STEER_LIMIT_PCT < HOST_STEER_MAX_PCT ? STEER_LIMIT_PCT : HOST_STEER_MAX_PCT; }
  int host_rotate_limit() const { return rotate_pct_ < HOST_ROTATE_MAX_PCT ? rotate_pct_ : HOST_ROTATE_MAX_PCT; }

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

  // One word, for the machine-readable status.
  static const char * code(State s)
  {
    switch (s) {
      case kLost: return "LOST";
      case kKill: return "KILL";
      case kDisarmed: return "DISARMED";
      case kArming: return "ARMING";
      case kArmed: return "ARMED";
      case kGearCut: return "GEARCUT";
      case kStopped: return "STOPPED";
    }
    return "?";
  }

private:
  static uint32_t speed_dev(uint16_t v)
  {
    if (v <= ugv::kCentre + STOP_BAND_PCT * COUNTS_PER_PCT) return 0;
    return v - ugv::kCentre;
  }

  static uint32_t ramp(uint32_t now, uint32_t target, uint32_t max_rise, uint32_t max_fall)
  {
    if (target >= now) return target - now > max_rise ? now + max_rise : target;
    return now - target > max_fall ? now - max_fall : target;
  }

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
    steer_in_ = rotate_in_ = ugv::kCentre;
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

// Who drives: the remote, or the DGX. The remote always wins, and once it has won it keeps the drive until the
// DGX asks again AND the remote is hands-off at that moment.
class HostGate
{
public:
  enum Why { kNone, kNever, kRelease, kStop, kRcLost, kRcGear, kRcStick, kRcSwitch, kRcKill, kHostSilent };

  // Does the remote, right now, let the DGX drive? kNone if yes, else why not.
  static Why rc_blocks(bool rx_alive, const uint16_t raw[16])
  {
    if (!rx_alive) return HOST_NEEDS_RC ? kRcLost : kNone;  // no remote to defer to
    if (KILL_CH && ugv::us_from_raw(raw[KILL_CH - 1], ugv::calib_for(KILL_CH)) > KILL_US) return kRcKill;
    if (MODE_CH && ugv::us_from_raw(raw[MODE_CH - 1], ugv::calib_for(MODE_CH)) <= MODE_US) return kRcSwitch;
    const ugv::Fields f = ugv::from_sbus(raw);
    if (f.gear != ugv::kGearN) return kRcGear;
    const uint32_t band = TAKEOVER_BAND_PCT * COUNTS_PER_PCT;
    if (f.throttle > ugv::kCentre + band || f.rotate_speed > ugv::kCentre + band) return kRcStick;
    if (dev(f.steering) > band || dev(f.rotate) > band) return kRcStick;
    return kNone;
  }

  // "H 1". True if accepted; `why` says why not.
  bool engage(bool rx_alive, const uint16_t rx_raw[16], uint32_t now_ms, Why & why)
  {
    heard(now_ms);
    why = rc_blocks(rx_alive, rx_raw);
    if (why != kNone) return false;
    engaged_ = true;
    why_ = kNone;
    return true;
  }

  void release(Why why)
  {
    if (engaged_ || why_ == kNever) why_ = why;
    engaged_ = false;
  }

  void heard(uint32_t now_ms)
  {
    heard_ = true;
    last_heard_ms_ = now_ms;
  }

  // Every frame. Returns whether the DGX drives this frame; drops it for good on any remote input, radio loss
  // (with HOST_NEEDS_RC) or host silence.
  bool update(bool rx_alive, const uint16_t rx_raw[16], uint32_t now_ms)
  {
    if (!engaged_) return false;
    if (!heard_ || now_ms - last_heard_ms_ >= HOST_SILENT_MS) {
      release(kHostSilent);
      return false;
    }
    const Why w = rc_blocks(rx_alive, rx_raw);
    if (w != kNone) {
      release(w);
      return false;
    }
    return true;
  }

  bool engaged() const { return engaged_; }
  Why why() const { return why_; }

  static const char * name(Why w)
  {
    switch (w) {
      case kNone: return "-";
      case kNever: return "never_engaged";
      case kRelease: return "released";
      case kStop: return "stop";
      case kRcLost: return "rc_lost";
      case kRcGear: return "rc_gear";
      case kRcStick: return "rc_stick";
      case kRcSwitch: return "rc_mode_switch";
      case kRcKill: return "rc_kill";
      case kHostSilent: return "host_silent";
    }
    return "?";
  }

private:
  static uint32_t dev(uint16_t v) { return v > ugv::kCentre ? v - ugv::kCentre : ugv::kCentre - v; }

  bool engaged_ = false, heard_ = false;
  uint32_t last_heard_ms_ = 0;
  Why why_ = kNever;
};

// "D <g> <thr> <steer> <speed> <rotate>" -> the five drive channels, raw S.Bus, as the remote would send them.
// False if a value is out of range or the gear is not R / N / D.
struct DriveCmd
{
  char gear;
  int thr, steer, speed, rotate;
};

inline bool drive_valid(const DriveCmd & d)
{
  return (d.gear == 'R' || d.gear == 'N' || d.gear == 'D') && d.thr >= 0 && d.thr <= 100 && d.steer >= -100 &&
         d.steer <= 100 && d.speed >= 0 && d.speed <= 100 && d.rotate >= -100 && d.rotate <= 100;
}

inline void drive_to_raw(const DriveCmd & d, uint16_t raw[16], bool on[16])
{
  raw[ugv::kChThrottle - 1] = ugv::raw_from_us(1500 + 5L * d.thr, ugv::kStick);
  raw[ugv::kChSteering - 1] = ugv::raw_from_us(1500 + 5L * d.steer, ugv::kStick);
  raw[ugv::kChRotateSpeed - 1] = ugv::raw_from_us(1500 + 5L * d.speed, ugv::kStick);
  raw[ugv::kChRotate - 1] = ugv::raw_from_us(1500 + 5L * d.rotate, ugv::kStick);
  raw[ugv::kChGear - 1] = ugv::raw_from_us(d.gear == 'D' ? 1000 : d.gear == 'R' ? 2000 : 1500, ugv::kAux);
  on[ugv::kChThrottle - 1] = on[ugv::kChSteering - 1] = on[ugv::kChRotateSpeed - 1] = on[ugv::kChRotate - 1] =
      on[ugv::kChGear - 1] = true;
}

}  // namespace safe


#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>

#ifdef UGV_FULL_SPEED
#define BANNER "UGV-AUTONOMOUS-DEFAULT v1"
#else
#define BANNER "UGV-AUTONOMOUS-SAFE v1"
#endif
#define SBUS_IN Serial1  // RX1 pin 0: S.Bus in (inverted)
#define UGV_OUT Serial2  // TX2 pin 8: the UGV frame out (plain)
#define RX_GAP_US 2500
#define RX_TIMEOUT_MS 100
#define PRINT_MS 100
#define ERR_EVERY_MS 500  // "ERR D" at most this often: D streams at 25 Hz

static uint8_t sb_buf[ugv::kSbusLen];
static uint8_t sb_idx = 0;
static uint32_t sb_last_byte_us = 0;
static uint16_t rx_raw[16];
static bool rx_seen = false, rx_failsafe = false;
static uint32_t rx_last_ms = 0, rx_frames = 0, rx_bad = 0;

static uint16_t ov_raw[16];
static bool ov_on[16];
static uint32_t host_cmds = 0;

static safe::Guard guard;
static safe::HostGate gate;
static bool host_drives = false;
static ugv::Fields out = ugv::failsafe();
static uint8_t out_frame[ugv::kFrameLen];
static uint32_t frames_sent = 0;
static elapsedMicros since_frame;

static int prints = 1;  // 0 off, 1 human, 2 machine
static char line[64];
static uint8_t line_len = 0;
static bool line_overflow = false;
static uint8_t tx_extra[128];
static uint32_t last_err_ms = 0;

static void say(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char * fmt, ...)
{
  char buf[320];  // the ST line is ~260
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf - 2, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  n = min(n, (int)sizeof buf - 3);
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (Serial.availableForWrite() >= n) Serial.write(buf, n);  // never stall the UGV's frames on a slow host
}

static bool rx_alive() { return rx_seen && !rx_failsafe && millis() - rx_last_ms < RX_TIMEOUT_MS; }

static void clear_overrides()
{
  for (int i = 0; i < 16; i++) ov_on[i] = false;
}

// The channels in force: the receiver's (or the centre, with the receiver lost), the DGX's on top while it drives.
static void effective_raw(uint16_t raw[16], bool rx, bool host)
{
  for (int i = 0; i < 16; i++) {
    raw[i] = rx ? rx_raw[i] : ugv::calib_for(i + 1).mid;
    if (host && ov_on[i]) raw[i] = ov_raw[i];
  }
}

static void poll_sbus()
{
  while (SBUS_IN.available()) {
    const uint8_t c = SBUS_IN.read();
    const uint32_t now = micros();
    if (now - sb_last_byte_us > RX_GAP_US) sb_idx = 0;
    sb_last_byte_us = now;
    if (sb_idx == 0 && c != ugv::kSbusHeader) continue;
    sb_buf[sb_idx++] = c;
    if (sb_idx < ugv::kSbusLen) continue;
    sb_idx = 0;
    uint16_t raw[16];
    ugv::sbus_unpack(sb_buf, raw);
    if (!safe::plausible(raw)) {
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
  const bool rx = rx_alive();
  const bool was = host_drives;
  host_drives = gate.update(rx, rx_raw, millis());
  if (was && !host_drives) clear_overrides();
  uint16_t raw[16];
  effective_raw(raw, rx, host_drives);
  out = guard.update(raw, rx || host_drives, millis(), host_drives);
  ugv::build(out, out_frame);
  UGV_OUT.write(out_frame, ugv::kFrameLen);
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

static bool err_due()
{
  if (millis() - last_err_ms < ERR_EVERY_MS) return false;
  last_err_ms = millis();
  return true;
}

static void handle(char * s)
{
  while (*s == ' ' || *s == '\t') s++;
  const char cmd = toupper(*s);
  if (!cmd) return;
  char * p = s + 1;
  long a, b;
  host_cmds++;
  gate.heard(millis());
  switch (cmd) {
    case 'H': {
      if (!parse_long(p, a) || (a != 0 && a != 1)) {
        say("ERR usage: H <0|1>");
        return;
      }
      if (a == 0) {
        gate.release(safe::HostGate::kRelease);
        host_drives = false;
        clear_overrides();
        say("OK H 0");
        return;
      }
      safe::HostGate::Why why;
      clear_overrides();  // start from the remote's hands-off values: N, stop
      if (gate.engage(rx_alive(), rx_raw, millis(), why)) {
        say("OK H 1");
      } else {
        say("ERR H %s", safe::HostGate::name(why));
      }
      return;
    }
    case 'D': {
      while (*p == ' ' || *p == '\t') p++;
      safe::DriveCmd d;
      d.gear = (char)toupper(*p);
      if (*p) p++;
      long t, st, sp, r;
      if (!parse_long(p, t) || !parse_long(p, st) || !parse_long(p, sp) || !parse_long(p, r)) {
        if (err_due()) say("ERR usage: D <R|N|D> <thr 0..100> <steer -100..100> <speed 0..100> <rotate -100..100>");
        return;
      }
      d.thr = (int)t;
      d.steer = (int)st;
      d.speed = (int)sp;
      d.rotate = (int)r;
      if (!safe::drive_valid(d)) {
        if (err_due()) say("ERR D out of range");
        return;
      }
      if (!gate.engaged()) {  // never stored: a later "H 1" must not replay it
        if (err_due()) say("ERR D not driving: %s", safe::HostGate::name(gate.why()));
        return;
      }
      safe::drive_to_raw(d, ov_raw, ov_on);
      return;
    }
    case 'C':
      if (!parse_long(p, a) || !parse_long(p, b) || a < 1 || a > 16) {
        say("ERR usage: C <1-16> <1000-2000>");
        return;
      }
      if (!gate.engaged()) {
        say("ERR C not driving: %s (H 1 first)", safe::HostGate::name(gate.why()));
        return;
      }
      ov_raw[a - 1] = ugv::raw_from_us(b, ugv::calib_for(a));
      ov_on[a - 1] = true;
      say("OK C %ld %ld", a, constrain(b, 1000L, 2000L));
      break;
    case 'N':
      for (int i = 0; i < 16; i++) {
        ov_raw[i] = ugv::calib_for(i + 1).mid;
        ov_on[i] = gate.engaged();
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
      clear_overrides();
      say("OK R");
      break;
    case 'K':
      say("OK K");
      break;
    case 'S':
      guard.stop();
      gate.release(safe::HostGate::kStop);
      host_drives = false;
      clear_overrides();
      say("OK S: stopped and disarmed, drive back to the remote");
      break;
    case 'L':
      if (!parse_long(p, a) || !guard.set_limit((int)a)) {
        say("ERR usage: L <1-%d>", safe::SPEED_LIMIT_MAX_PCT);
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
        say("ERR usage: F <0-%d>", safe::SMOOTH_MAX_MS);
        return;
      }
      say("OK F %d", guard.smooth());
      break;
    case 'A':
      if (!parse_long(p, a) || !guard.set_rise((int)a)) {
        say("ERR usage: A <0-%d>", safe::RAMP_MAX_PCT_PER_S);
        return;
      }
      say("OK A %d", guard.rise());
      break;
    case 'B':
      if (!parse_long(p, a) || !guard.set_fall((int)a)) {
        say("ERR usage: B <0-%d>", safe::FALL_MAX_PCT_PER_S);
        return;
      }
      say("OK B %d", guard.fall());
      break;
    case 'P':
      if (!parse_long(p, a) || a < 0 || a > 2) {
        say("ERR usage: P <0|1|2>");
        return;
      }
      prints = (int)a;
      say("OK P %d", prints);
      break;
    case '?':
      say("%s %s host=%s why=%s limit=%d%% rotate_limit=%d%% smooth=%dms rise=%d%%/s fall=%d%%/s | DGX: "
          "speed<=%d%% steer<=%d%% rotate<=%d%% smooth>=%dms | rc_needed=%d mode_ch=%d sbus_frames=%lu bad=%lu "
          "frames_sent=%lu",
          BANNER, safe::Guard::name(guard.state()), host_drives ? "DRIVING" : "off",
          safe::HostGate::name(gate.why()), guard.limit(), guard.rotate_limit(), guard.smooth(), guard.rise(),
          guard.fall(), guard.host_limit(), safe::Guard::host_steer_limit(), guard.host_rotate_limit(),
          safe::HOST_SMOOTH_MIN_MS, safe::HOST_NEEDS_RC ? 1 : 0, safe::MODE_CH, (unsigned long)rx_frames,
          (unsigned long)rx_bad, (unsigned long)frames_sent);
      break;
    default:
      say("ERR unknown: H <0|1> | D <g> <thr> <steer> <speed> <rotate> | C <ch> <us> | N | X <ch> | R | K | S | "
          "L <pct> | T <pct> | F <ms> | A <pct> | B <pct> | P <0|1|2> | ?");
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
  const bool rx = rx_alive();
  const int thr = (int)((out.throttle - ugv::kCentre) / safe::COUNTS_PER_PCT);
  const int spd = (int)((out.rotate_speed - ugv::kCentre) / safe::COUNTS_PER_PCT);
  const safe::HostGate::Why ready = safe::HostGate::rc_blocks(rx, rx_raw);
  if (prints == 2) {
    // One line, key=value, fixed keys. ugv_drive (the DGX) parses this.
    const ugv::RcSticks rc = ugv::rc_sticks(rx_raw);
    say("ST st=%s host=%d why=%s ready=%s rx=%d gear=%c thr=%d spd=%d steer=%u rot=%u lim=%d rlim=%d "
        "hlim=%d hsteer=%d hrlim=%d rise=%d fall=%d sbus=%lu bad=%lu rgear=%c rthr=%d rsteer=%d rspd=%d rrot=%d",
        safe::Guard::code(guard.state()), host_drives ? 1 : 0, safe::HostGate::name(gate.why()),
        safe::HostGate::name(ready), rx ? 1 : 0, ugv::gear_letter(out.gear), thr, spd, out.steering, out.rotate,
        guard.limit(), guard.rotate_limit(), guard.host_limit(), safe::Guard::host_steer_limit(),
        guard.host_rotate_limit(), guard.rise(), guard.fall(), (unsigned long)rx_frames, (unsigned long)rx_bad,
        rx ? rc.gear : '-', rx ? rc.thr : 0, rx ? rc.steer : 0, rx ? rc.speed : 0, rx ? rc.rotate : 0);
    return;
  }
  uint16_t raw[16];
  effective_raw(raw, rx, host_drives);
  int us[8];
  for (int i = 0; i < 8; i++) us[i] = ugv::us_from_raw(raw[i], ugv::calib_for(i + 1));
  say("%-18s %s limit %2d%% | sending: gear %c throttle %3d%% speed %3d%% steer %5u rotate %5u link %s"
      " | in CH1-8: %4d %4d %4d %4d %4d %4d %4d %4d",
      safe::Guard::name(guard.state()), host_drives ? "DGX   " : "REMOTE", guard.limit(), ugv::gear_letter(out.gear),
      thr, spd, out.steering, out.rotate, out.link == ugv::kLinkOk ? "ok" : "LOST", us[0], us[1], us[2], us[3],
      us[4], us[5], us[6], us[7]);
}

void setup()
{
  Serial.begin(115200);
  SBUS_IN.begin(100000, SERIAL_8E2_RXINV);
  UGV_OUT.begin(100000, SERIAL_8E2);
  UGV_OUT.addMemoryForWrite(tx_extra, sizeof tx_extra);
  pinMode(LED_BUILTIN, OUTPUT);
  say("%s: disarmed, the remote drives. Arm: gear N, throttle and rotation speed at stop, 2 s. DGX: H 1, then D. "
      "Speed limit %d%%, DGX %d%%.", BANNER, guard.limit(), guard.host_limit());
}

void loop()
{
  poll_sbus();
  poll_usb();
  send_frame();
  print_status();
  // LED: on = armed (double blink while the DGX drives); slow blink = disarmed; fast blink = radio lost / kill.
  const safe::Guard::State st = guard.state();
  const bool fast = st == safe::Guard::kLost || st == safe::Guard::kKill;
  const uint32_t t = millis();
  bool led;
  if (guard.armed()) {
    led = !host_drives || (t % 1000) > 200;  // DGX driving: a short dark gap every second
  } else {
    led = (t % (fast ? 200 : 1000)) < (fast ? 100 : 80);
  }
  digitalWriteFast(LED_BUILTIN, led);
}

#endif  // ARDUINO
