// auto_teensy_safe.cpp: auto_teensy.cpp with the speed, the turning and the acceleration limited, for driving near
// people. The same commands, the same status line (plus safe=1 ...), the same USB name UGV-DRIVE (combined/usb_names.c):
// ugv_drive, autonomy and the console work with it unchanged. Flash it in place of auto_teensy.cpp.
//
// What it adds (the SAFE settings below; all of them on top of auto_teensy.cpp's own safety):
//   * speed: C at most MAX_KMH forward, REVERSE_MAX_KMH backward. The sticks (T): at most MANUAL_MAX_PCT throttle
//     forward, MANUAL_REVERSE_MAX_PCT backward, and a governor: with a speed reading, above MANUAL_MAX_KMH
//     (MANUAL_REVERSE_MAX_KMH backward) the throttle is cut GOV_CUT_PCT_PER_KMH per km/h over, and given back
//     GOV_RECOVER_PCT_PER_S once the speed is GOV_BAND_KMH under the limit
//   * acceleration: the throttle rises at most RISE_PCT_PER_S (any mode); C's target speed at most ACCEL_KMH_PER_S
//     (a lower one at once). Letting go stops as fast as before (FALL_PCT_PER_S)
//   * turning: steering at most STEER_MAX_PCT, and less with speed: from STEER_FULL_KMH it narrows to
//     STEER_AT_SPEED_PCT at MAX_KMH (with a speed reading); steering moves straight -> full in STEER_MS.
//     Pivot: rotation speed at most ROT_SPEED_MAX_PCT, rising PIVOT_RISE_PCT_PER_S; the rotate channel moves in ROTATE_MS
//
// From here on, auto_teensy.cpp's description, true of this one too (with the numbers below):
//
// auto_teensy.cpp: the DGX drives the UGV (autonomy and the console), no remote. Teensy 4.1, USB name UGV-DRIVE (combined/usb_names.c).
//
//   DGX --USB--> [Teensy 4.1] pin 8 (TX2) --UART frame--> UGV controller   (GND shared; no S.Bus receiver)
//
// pid_teensy.cpp (the speed PID, tested on the vehicle 2026-12-07) and wasd_ugv.cpp (steering) with the DGX's
// ugv_drive in place of the keyboard. Flash: copy this and usb_names.c into src/ (nothing else there), then
// pio run -t upload. ugv_drive (drive.yaml firmware: auto) sends, about 25 times a second, one line each:
//
//   C <km/h> <steer %>        drive at this speed, held by the PID on the measured speed: + forward (gear D),
//                             - backward (gear R), 0 stop (gear kept). Steering -100..100 % of travel, + = right.
//                             Autonomy: Nav2's /cmd_vel, turned into speed and steering by ugv_drive.
//   T <throttle %> <steer %>  the same open loop: throttle % of full, signed, no PID (the console's sticks)
//   P <speed %> <rotate %>    pivot, in gear N only (G N first): rotation speed 0..100 % (at most ROT_SPEED_MAX_PCT),
//                             rotate -100..100 % of the rotate channel, + = right. Open loop, like T.
//   G <D|N|R>                 the gear, at a standstill (the console's gear switch: D or R shows on the UGV before
//                             the throttle moves; a T / C of the other sign changes it again)
//   M <km/h>                  the measured speed, a magnitude: the UGV's RS485 dashboard (whole km/h, ~1 s apart)
//                             or the V6X's GNSS speed (10 Hz), whichever ugv_drive has
//   X                         stop now: throttle 0 at once (no ramp), steering straight, gear N. Commands are
//                             ignored while X keeps coming and for ESTOP_HOLD_MS after the last one.
//   ?                         status now
// Anything else (the old firmware's "P 2", "H 0", ...) is ignored.
//
// It answers 10 times a second in the old firmware's format, so ugv_drive's parser reads it unchanged:
//   ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=12 spd=0 steer=21000 rot=20000 lim=50 rlim=0 hlim=50
//      hsteer=80 hrlim=0 rgear=- fw=auto mode=PID want=D tgt=3.0 kmh=2.0 cmd=40
//   st ARMED, or STOPPED (why=estop) while X holds; why=host_silent once no command came for CMD_TIMEOUT_MS.
//   thr: throttle % being sent; tgt: the PID's target km/h; kmh: the last measured speed (- if none for
//   READING_TIMEOUT_MS); cmd: ms since the last C / T. rx=1 and rgear=-: there is no remote.
//
// Safety, here, whatever the DGX does:
//   * no C / T for CMD_TIMEOUT_MS: target and throttle to 0, steering straight (the DGX, its node or USB hung)
//   * the port closed (DTR down) or USB gone: the radio-lost frame at once: the UGV does not move
//   * X: throttle 0 at once, gear N
//   * pivot only in gear N, never with throttle; rotation speed at most ROT_SPEED_MAX_PCT
//   * at most MAX_KMH, OUT_MAX_PCT throttle (PID), MANUAL_MAX_PCT throttle (open loop), STEER_MAX_PCT steering;
//     the throttle sent rises at most RISE_PCT_PER_S and falls at most FALL_PCT_PER_S, as in pid_teensy.cpp
//   * a new direction: throttle to stop, the UGV read at 0 km/h (or no reading) for GEAR_WAIT_MS, then the gear
//   * PID with no reading for READING_TIMEOUT_MS: paused, throttle held (RS485 readings have gaps to 3.3 s); none
//     for NO_SPEED_STOP_MS: target 0. With no reading at all the PID never adds throttle.
//
// THE PID (pid_teensy.cpp's): one step per reading, e = target - speed,
//   throttle % = KFF * target + KP * e + KI * sum(e * dt) - KD * d(speed)/dt, 0..OUT_MAX_PCT, no windup.
//
// The frame (sbus_to_uart.cpp, reverse engineered in uart_reverse.ipynb):
//   [0xDC][crc][rotate][rotation speed][steering][throttle][gear][0x00][link][0xCD][crc]
//   channels 16-bit big-endian, 0..40000, 20000 = centre / stop. 100000 baud 8E2, every 22 ms. Pivot never used.
//
// On a PC (from RE_UGV_UART): g++ -std=c++17 -Wall -Wextra alt_codes/auto_teensy_safe/test_auto_teensy_safe.cpp -o /tmp/t && /tmp/t
//
// FIRST TEST: UGV on blocks, tracks off the ground, someone at its power switch. ugv_drive running (drive.sh), the
// console in TELEOPERATION: the right stick turns the tracks (open loop). Then AUTONOMOUS with a short plan, or by
// hand: ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}" and watch kmh follow tgt.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace autot {

// ── Settings: change, rebuild, flash ─────────────────────────────────────────
// SAFE: speed
constexpr float MAX_KMH = 5.0f;                // C: forward at most (Nav2's vx_max 1.4 m/s = 5 km/h)
constexpr float REVERSE_MAX_KMH = 2.0f;        // C: backward at most (Nav2 reverses at 0.5 m/s = 1.8 km/h)
constexpr float OUT_MAX_PCT = 35.0f;           // PID: the throttle's ceiling, % of full
constexpr int MANUAL_MAX_PCT = 20;             // T forward: the throttle's ceiling, % of full
constexpr int MANUAL_REVERSE_MAX_PCT = 12;     // T backward: the throttle's ceiling, % of full
constexpr float MANUAL_MAX_KMH = 4.0f;         // T forward: the governor's limit (with a speed reading)
constexpr float MANUAL_REVERSE_MAX_KMH = 2.0f; // T backward: the governor's limit
constexpr float GOV_CUT_PCT_PER_KMH = 4.0f;    // over the limit: the throttle's ceiling this much under the throttle, per km/h
constexpr float GOV_RECOVER_PCT_PER_S = 2.0f;  // under the limit by GOV_BAND_KMH: the ceiling comes back this fast
constexpr float GOV_BAND_KMH = 0.5f;
// SAFE: acceleration
constexpr float ACCEL_KMH_PER_S = 1.0f;        // C: the target speed rises at most this fast (0 -> 5 km/h: 5 s)
// SAFE: turning
constexpr int STEER_MAX_PCT = 60;              // steering: at most this % of its travel, slow
constexpr int STEER_AT_SPEED_PCT = 30;         // ... and at most this at MAX_KMH (with a speed reading)
constexpr float STEER_FULL_KMH = 2.0f;         // ... narrowing from this speed up
constexpr int ROT_SPEED_MAX_PCT = 15;          // P: rotation speed, at most this % of full
constexpr int ROTATE_MAX_PCT = 100;            // P: the rotate channel, at most this % of its travel
constexpr int PIVOT_RISE_PCT_PER_S = 5;        // P: the rotation speed rises at most this fast (0 -> 15 %: 3 s)
constexpr int ROTATE_MS = 1000;                // P: the rotate channel, centre to full travel
// The gains: pid_teensy.cpp's, tuned on blocks first (KI 0, raise KP until the speed nears the target without
// swinging, then add KI).
constexpr float KP = 1.5f;                     // throttle % per km/h of error (1.0 -> 1.5 on 2026-12-14: "motor not reactive enough")
constexpr float KI = 1.0f;                     // throttle % per km/h of error, per second
constexpr float KD = 0.0f;                     // throttle % per km/h/s the speed changes
constexpr float KFF = 0.0f;                    // throttle % per km/h of target, at once (feed-forward)
constexpr uint32_t CMD_TIMEOUT_MS = 500;       // no C / T this long: stop
constexpr uint32_t ESTOP_HOLD_MS = 1000;       // X: commands ignored this long after the last one
constexpr uint32_t READING_TIMEOUT_MS = 4000;  // no M this long: the PID pauses (throttle held)
constexpr uint32_t NO_SPEED_STOP_MS = 8000;    // no M this long while the PID drives: target 0
constexpr float READING_MAX = 500.0f;          // an M above this is not a speed: ignored
constexpr float DT_MIN = 0.02f, DT_MAX = 4.0f; // the time between two readings, s, as the PID uses it
constexpr float MIN_KMH = 0.05f;               // C below this: 0
constexpr int RISE_PCT_PER_S = 15;             // SAFE: the throttle sent rises at most this % of full per second (0 -> 20 %: 1.3 s; 8 -> 15 on 2026-12-14, "not reactive enough")
constexpr int FALL_PCT_PER_S = 60;             // ... and falls at most this fast
constexpr int STEER_MS = 1000;                 // SAFE: steering: straight to full travel takes this long, both ways
constexpr uint32_t GEAR_WAIT_MS = 500;         // a new direction: throttle at stop this long (and 0 km/h) first
constexpr uint32_t USB_SETTLE_MS = 300;        // DTR up this long = the DGX is there
constexpr uint32_t USB_DROP_MS = 50;           // DTR down this long = it is gone: stop
constexpr uint32_t STATUS_MS = 100;            // an ST line this often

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

inline void build(uint16_t steering, uint16_t throttle, uint8_t gear, uint8_t link, uint8_t f[kFrameLen],
                  uint16_t rotate = (uint16_t)kCentre, uint16_t rot_speed = (uint16_t)kCentre)
{
  const uint16_t ch[4] = {rotate, rot_speed, steering, throttle};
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
inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
inline int clampi(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }

// ── The PID (pid_teensy.cpp's) ───────────────────────────────────────────────
struct Terms
{
  float ff, p, i, d, out;
};

class Pid
{
public:
  // dt > 0: a new reading dt s after the one before: integrate, differentiate the speed (not the error, so a new
  // target does not kick). dt = 0: only the target moved: ff and p again, the integral as it is. Throttle %.
  float step(float target, float speed, float dt, float out_max)
  {
    const float e = target - speed;
    t.ff = KFF * target;
    t.p = KP * e;
    if (dt > 0) {
      t.d = have_prev_ ? -KD * (speed - prev_) / dt : 0.0f;
      prev_ = speed;
      have_prev_ = true;
      const float before = t.ff + t.p + i_ + t.d;  // no windup at the limits
      if (!(before >= out_max && e > 0) && !(before <= 0 && e < 0)) i_ += KI * e * dt;
    }
    i_ = clampf(i_, -out_max, out_max);
    t.i = i_;
    t.out = clampf(t.ff + t.p + t.i + t.d, 0.0f, out_max);
    return t.out;
  }
  void scale_integral(float f) { i_ *= f; }  // a lower target: slowing down does not wait for the integral
  void preload(float pct) { i_ = pct; }      // start from the throttle there is: no jerk on taking over
  void reset()
  {
    i_ = prev_ = 0.0f;
    have_prev_ = false;
    t = Terms{};
  }
  Terms t{};

private:
  float i_ = 0.0f, prev_ = 0.0f;
  bool have_prev_ = false;
};

// ── Commands -> what to send ─────────────────────────────────────────────────
enum Mode { kStop, kPid, kOpen, kPivot };
inline const char * mode_name(Mode m)
{
  return m == kPid ? "PID" : m == kOpen ? "OPEN" : m == kPivot ? "PIVOT" : "STOP";
}

struct Drive
{
  Mode mode = kStop;
  int dir = 0;              // +1 forward, -1 backward, 0 neither yet (gear N)
  uint8_t gear = kGearN;    // the gear being sent: follows dir once the UGV is at stop
  float target = 0.0f;      // PID: km/h, a magnitude
  int open_pct = 0;         // open loop: throttle %, a magnitude
  int steer_cmd = 0;        // steering asked for, % (+ right), clamped
  int32_t out = 0;          // throttle being sent, counts above stop
  int32_t steer = kCentre;  // steering being sent
  int pivot_pct = 0;        // P: rotation speed asked for, %
  int rot_cmd = 0;          // P: rotate asked for, % (+ right)
  int32_t piv = 0;          // rotation speed being sent, counts above stop
  int32_t rot = kCentre;    // rotate being sent
  float ramp = 0.0f;        // SAFE: the target the PID is given, km/h: target, reached at ACCEL_KMH_PER_S
  float gov = MANUAL_MAX_PCT;  // SAFE: the governor's throttle ceiling for T, %
  int steer_cap = STEER_MAX_PCT;  // SAFE: steering allowed now, % (narrows with speed)
  uint32_t moved_ms = 0;    // the last time out was above stop
  uint32_t last_ms = 0;
  uint32_t cmd_ms = 0;      // the last C / T
  bool commanded = false;   // a C / T came within CMD_TIMEOUT_MS
  bool silent = false;      // ... and then none came: stopped for it (until the next)
  bool estop = false;
  uint32_t estop_ms = 0;
  float speed = 0.0f;       // the last reading, km/h
  bool seen = false;
  uint32_t read_ms = 0;
  uint32_t pid_since = 0;   // when the PID last started (for NO_SPEED_STOP_MS with no reading at all)
  bool paused = false;      // PID driving, no reading: throttle held
  Pid pid;

  uint8_t want() const { return dir > 0 ? kGearD : dir < 0 ? kGearR : kGearN; }
  bool in_gear() const { return dir != 0 && gear == want(); }
  bool fresh(uint32_t now) const { return seen && now - read_ms < READING_TIMEOUT_MS; }
  bool estopped(uint32_t now) const { return estop && now - estop_ms < ESTOP_HOLD_MS; }
  bool pid_driving() const { return mode == kPid && target > 0.0f; }
  // SAFE: T's throttle ceiling in the direction being driven, and the governor's speed limit
  int manual_cap() const { return dir < 0 ? MANUAL_REVERSE_MAX_PCT : MANUAL_MAX_PCT; }
  float manual_kmh() const { return dir < 0 ? MANUAL_REVERSE_MAX_KMH : MANUAL_MAX_KMH; }

  // A new direction starts from stop; the gear follows in step(). 0 keeps the gear (stopping does not shift).
  void direction(int d)
  {
    if (d == 0 || d == dir) return;
    dir = d;
    target = 0.0f;
    ramp = 0.0f;
    open_pct = 0;
    gov = (float)manual_cap();
    pid.reset();
  }

  void heard(uint32_t now)
  {
    cmd_ms = now;
    commanded = true;
    silent = false;
  }

  // C: km/h signed, steering %. False if refused (X holds, or not a number).
  bool command_speed(float kmh, int steer_pct, uint32_t now)
  {
    if (estopped(now) || !(kmh == kmh)) return false;  // NaN
    heard(now);
    pivot_pct = 0;
    rot_cmd = 0;
    steer_cmd = clampi(steer_pct, -STEER_MAX_PCT, STEER_MAX_PCT);
    kmh = clampf(kmh, -REVERSE_MAX_KMH, MAX_KMH);
    if (fabsf(kmh) < MIN_KMH) kmh = 0.0f;
    direction(kmh > 0 ? 1 : kmh < 0 ? -1 : 0);
    const float mag = fabsf(kmh);
    if (mode != kPid || target <= 0.0f) {  // taking over (from open loop, stop, or a standstill): from the throttle there is
      if (mag > 0.0f) {
        pid.reset();
        pid.preload((float)out / kPerPct);
        pid_since = now;
        ramp = fresh(now) && out > 0 ? (speed < mag ? speed : mag) : 0.0f;  // SAFE: from the speed it has
      }
    } else if (mag < target) {
      pid.scale_integral(mag / target);
    }
    mode = kPid;
    if (mag == 0.0f) pid.reset();
    target = mag;
    if (ramp > target) ramp = target;  // SAFE: slower at once, faster at ACCEL_KMH_PER_S (in step())
    if (in_gear() && target > 0.0f && fresh(now)) pid.step(ramp, speed, 0.0f, OUT_MAX_PCT);
    return true;
  }

  // P: pivot, gear N only: rotation speed %, rotate % (+ right). Anything else in N stops first.
  bool command_pivot(int speed_pct, int rotate_pct, uint32_t now)
  {
    if (estopped(now)) return false;
    heard(now);
    if (dir != 0) {          // pivoting is from N: the drive stops, the gear goes to N, then it turns
      dir = 0;
      target = 0.0f;
      open_pct = 0;
      pid.reset();
    }
    mode = kPivot;
    pivot_pct = clampi(speed_pct, 0, ROT_SPEED_MAX_PCT);
    rot_cmd = clampi(rotate_pct, -ROTATE_MAX_PCT, ROTATE_MAX_PCT);
    return true;
  }

  // T: throttle % signed, steering %. Open loop: no PID, no speed needed.
  bool command_open(int pct, int steer_pct, uint32_t now)
  {
    if (estopped(now)) return false;
    heard(now);
    pivot_pct = 0;
    rot_cmd = 0;
    steer_cmd = clampi(steer_pct, -STEER_MAX_PCT, STEER_MAX_PCT);
    direction(pct > 0 ? 1 : pct < 0 ? -1 : 0);
    if (mode == kPid) pid.reset();
    mode = kOpen;
    target = 0.0f;
    open_pct = clampi(pct < 0 ? -pct : pct, 0, manual_cap());
    return true;
  }

  // G: the gear the operator chose, from a standstill (throttle to stop first, as for any new direction).
  bool command_gear(char g, uint32_t now)
  {
    if (estopped(now) || !(g == 'D' || g == 'N' || g == 'R')) return false;
    const int d = g == 'D' ? 1 : g == 'R' ? -1 : 0;
    if (d == dir) return true;
    if (d == 0) {
      dir = 0;
      target = 0.0f;
      open_pct = 0;
      pid.reset();
    } else {
      direction(d);
    }
    return true;
  }

  // X: everything to stop at once, gear N.
  void command_stop(uint32_t now)
  {
    estop = true;
    estop_ms = now;
    mode = kStop;
    target = 0.0f;
    open_pct = 0;
    steer_cmd = 0;
    dir = 0;
    out = 0;
    pivot_pct = 0;
    rot_cmd = 0;
    piv = 0;                 // at once, like the throttle
    ramp = 0.0f;
    gov = (float)MANUAL_MAX_PCT;
    commanded = false;
    pid.reset();
  }

  // M: a reading, km/h (a magnitude). One PID step while the PID drives. False if it is not a speed.
  bool reading(float kmh, uint32_t now)
  {
    if (!(kmh >= 0.0f && kmh <= READING_MAX)) return false;  // NaN too
    const float dt = seen ? (float)(now - read_ms) / 1000.0f : 0.0f;
    speed = kmh;
    read_ms = now;
    seen = true;
    paused = false;
    if (in_gear() && pid_driving()) pid.step(ramp, speed, dt > 0 ? clampf(dt, DT_MIN, DT_MAX) : 0.0f, OUT_MAX_PCT);
    // SAFE: the sticks' governor: over the limit, the ceiling goes under the throttle being sent
    if (mode == kOpen && dir != 0 && speed > manual_kmh()) {
      const float now_pct = (float)out / kPerPct;
      const float cut = (gov < now_pct ? gov : now_pct) - GOV_CUT_PCT_PER_KMH * (speed - manual_kmh());
      gov = cut > 0.0f ? cut : 0.0f;
    }
    return true;
  }

  // One frame. usb: the DGX's port is open. False: send the radio-lost frame.
  bool step(bool usb, uint32_t now)
  {
    uint32_t dt = now - last_ms;
    last_ms = now;
    if (dt > 100) dt = 100;
    if (!usb) {  // back to the power-up state
      mode = kStop;
      dir = 0;
      gear = kGearN;
      target = 0.0f;
      open_pct = 0;
      steer_cmd = 0;
      out = 0;
      steer = kCentre;
      pivot_pct = rot_cmd = 0;
      piv = 0;
      rot = kCentre;
      ramp = 0.0f;
      gov = (float)MANUAL_MAX_PCT;
      moved_ms = now;
      commanded = silent = paused = false;
      pid.reset();
      return false;
    }
    if (estop && !estopped(now)) estop = false;
    // The DGX went quiet: stop (the gear stays; the next command carries on from there).
    if (commanded && now - cmd_ms >= CMD_TIMEOUT_MS) {
      commanded = false;
      silent = true;
      target = 0.0f;
      open_pct = 0;
      steer_cmd = 0;
      pivot_pct = 0;
      rot_cmd = 0;
      ramp = 0.0f;
      pid.reset();
    }
    // SAFE: C's target, reached at ACCEL_KMH_PER_S; the PID follows it between readings too
    if (!pid_driving()) {
      ramp = 0.0f;
    } else if (ramp < target) {
      ramp += ACCEL_KMH_PER_S * (float)dt / 1000.0f;
      if (ramp > target) ramp = target;
      if (in_gear() && fresh(now)) pid.step(ramp, speed, 0.0f, OUT_MAX_PCT);
    }
    // SAFE: the governor's ceiling comes back once the speed is well under the limit (with a reading); at a
    // standstill it is whole again
    if (out == 0 && now - moved_ms >= GEAR_WAIT_MS) {
      gov = (float)manual_cap();
    } else if (fresh(now) && speed < manual_kmh() - GOV_BAND_KMH && gov < manual_cap()) {
      gov += GOV_RECOVER_PCT_PER_S * (float)dt / 1000.0f;
      if (gov > manual_cap()) gov = (float)manual_cap();
    }
    // SAFE: steering narrows with speed
    if (fresh(now) && speed > STEER_FULL_KMH) {
      const float k = clampf((speed - STEER_FULL_KMH) / (MAX_KMH - STEER_FULL_KMH), 0.0f, 1.0f);
      steer_cap = (int)lroundf(STEER_MAX_PCT - k * (STEER_MAX_PCT - STEER_AT_SPEED_PCT));
    } else {
      steer_cap = STEER_MAX_PCT;
    }
    // No speed: pause (the throttle stays where the last reading put it), then stop.
    if (!pid_driving()) {
      paused = false;
    } else {
      const uint32_t since = seen ? now - read_ms : now - pid_since;
      if (since >= NO_SPEED_STOP_MS) {
        target = 0.0f;
        pid.reset();
        paused = false;
      } else if (!fresh(now)) {
        paused = true;
      }
    }

    // Gear: only with the throttle at stop for GEAR_WAIT_MS and, if the speed is known, the UGV at 0 km/h.
    int32_t goal = 0;
    bool gear_changed = false;
    if (gear != want()) {
      if (out == 0 && now - moved_ms >= GEAR_WAIT_MS && (!fresh(now) || speed == 0.0f)) {
        gear = want();
        gear_changed = true;
        if (pid_driving() && fresh(now)) pid.step(ramp, speed, 0.0f, OUT_MAX_PCT);  // asked for while it waited
      }
    } else if (dir == 0) {
      goal = 0;
    } else if (mode == kOpen) {
      const float g = (float)open_pct < gov ? (float)open_pct : gov;   // SAFE: the governor's ceiling
      goal = (int32_t)(g * kPerPct + 0.5f);
    } else if (pid_driving()) {
      goal = (int32_t)(pid.t.out * kPerPct + 0.5f);
    }
    if (!gear_changed) {  // the frame that changes the gear goes at stop
      const int32_t up = RISE_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      const int32_t down = FALL_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      out = goal > out ? (out + up < goal ? out + up : goal) : (out - down > goal ? out - down : goal);
    }
    // Pivot: only in N with the throttle at stop (the drive and the pivot are never sent together).
    const bool pivoting = mode == kPivot && gear == kGearN && dir == 0 && out == 0;
    const int32_t pgoal = pivoting ? pivot_pct * kPerPct : 0;
    {
      const int32_t up = PIVOT_RISE_PCT_PER_S * kPerPct * (int32_t)dt / 1000;   // SAFE: its own, slower rise
      const int32_t down = FALL_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      piv = pgoal > piv ? (piv + up < pgoal ? piv + up : pgoal) : (piv - down > pgoal ? piv - down : pgoal);
    }
    const int32_t rgoal = kCentre + (pivoting ? rot_cmd : 0) * kPerPct;
    const int32_t rstep = kCentre * (int32_t)dt / ROTATE_MS;
    rot = rgoal > rot ? (rot + rstep < rgoal ? rot + rstep : rgoal) : (rot - rstep > rgoal ? rot - rstep : rgoal);
    if (out > 0 || piv > 0) moved_ms = now;

    // Steering: slewed both ways, STEER_MS from straight to full travel.
    const int32_t sgoal = kCentre + clampi(steer_cmd, -steer_cap, steer_cap) * kPerPct;   // SAFE: narrower with speed
    const int32_t sstep = kCentre * (int32_t)dt / STEER_MS;
    steer = sgoal > steer ? (steer + sstep < sgoal ? steer + sstep : sgoal)
                          : (steer - sstep > sgoal ? steer - sstep : sgoal);
    return true;
  }

  void frame(bool driving, uint8_t f[kFrameLen]) const
  {
    if (driving) build((uint16_t)steer, (uint16_t)(kCentre + out), gear, kLinkOk, f, (uint16_t)rot, (uint16_t)(kCentre + piv));
    else build((uint16_t)kCentre, (uint16_t)kCentre, 0x00, kLinkLost, f);  // radio lost: the UGV does not move
  }

  // The ST line (no line end). The old firmware's keys first, so ugv_drive's parser reads it as it is.
  int status(char * buf, int n, uint32_t now) const
  {
    char kmh[16];
    if (fresh(now)) snprintf(kmh, sizeof kmh, "%.1f", speed);
    else snprintf(kmh, sizeof kmh, "-");
    const bool stopped = estopped(now);
    const char * why = stopped ? "estop" : silent ? "host_silent" : "-";
    const uint32_t age = cmd_ms ? now - cmd_ms : 99999;
    return snprintf(buf, n,
                    "ST st=%s host=1 why=%s ready=- rx=1 gear=%c thr=%d spd=%d steer=%ld rot=%ld lim=%d rlim=0 "
                    "hlim=%d hsteer=%d hrlim=0 rgear=- fw=auto mode=%s want=%c tgt=%.1f kmh=%s cmd=%lu paused=%d "
                    "safe=1 ramp=%.1f glim=%d slim=%d max=%.0f/%.0f",
                    stopped ? "STOPPED" : "ARMED", why, gear_letter(gear), (int)(out / kPerPct), (int)(piv / kPerPct),
                    (long)steer, (long)rot, (int)OUT_MAX_PCT, (int)OUT_MAX_PCT, steer_cap, mode_name(mode),
                    gear_letter(want()), target, kmh, (unsigned long)(age > 99999 ? 99999 : age), paused ? 1 : 0,
                    ramp, (int)(gov + 0.5f), steer_cap, MAX_KMH, REVERSE_MAX_KMH);
  }
};

// ── USB lines -> commands ────────────────────────────────────────────────────
enum Got { kNothing, kLine };

class LineIn
{
public:
  Got feed(char c)
  {
    if (c == 0x02) return kNothing;  // STX (speed_to_teensy.py's framing): not part of the line
    if (c == '\n' || c == '\r') {
      if (!len_) return kNothing;
      buf_[len_] = '\0';
      const bool ok = !over_;
      len_ = 0;
      over_ = false;
      return ok ? kLine : kNothing;
    }
    if (len_ < LEN) buf_[len_++] = c;
    else over_ = true;
    return kNothing;
  }
  const char * line() const { return buf_; }

private:
  static constexpr int LEN = 63;
  char buf_[LEN + 1] = {};
  int len_ = 0;
  bool over_ = false;
};

enum Cmd { kNone, kSpeed, kOpenLoop, kMeasured, kStopNow, kStatus, kGear, kPivotCmd };

struct Parsed
{
  Cmd cmd = kNone;
  float a = 0.0f;
  int b = 0;
};

// "C 3.5 -20", "T 15 0", "M 2", "X", "?". Anything else: kNone.
inline Parsed parse(const char * s)
{
  Parsed p;
  char * end;
  const char c = s[0];
  if (c == 'G' && s[1] == ' ' && (s[2] == 'D' || s[2] == 'N' || s[2] == 'R') && s[3] == '\0') {
    p.cmd = kGear;
    p.b = s[2];
    return p;
  }
  if ((c == 'X' || c == '?') && (s[1] == '\0' || s[1] == ' ')) {
    p.cmd = c == 'X' ? kStopNow : kStatus;
    return p;
  }
  if (!(c == 'C' || c == 'T' || c == 'M' || c == 'P') || s[1] != ' ') return p;
  const float a = strtof(s + 2, &end);
  if (end == s + 2) return p;
  if (c == 'M') {
    while (*end == ' ') end++;
    if (*end != '\0') return p;
    p.cmd = kMeasured;
    p.a = a;
    return p;
  }
  char * end2;
  const long b = strtol(end, &end2, 10);
  if (end2 == end) return p;
  while (*end2 == ' ') end2++;
  if (*end2 != '\0') return p;
  p.cmd = c == 'C' ? kSpeed : c == 'P' ? kPivotCmd : kOpenLoop;
  p.a = a;
  p.b = (int)clampi((int)(b > 1000 ? 1000 : b < -1000 ? -1000 : b), -1000, 1000);
  return p;
}

// One line in: applied to drive. Returns what it was.
inline Cmd apply(Drive & d, const char * line, uint32_t now)
{
  const Parsed p = parse(line);
  switch (p.cmd) {
    case kSpeed: d.command_speed(p.a, p.b, now); break;
    case kOpenLoop: d.command_open((int)lroundf(p.a), p.b, now); break;
    case kMeasured: d.reading(p.a, now); break;
    case kStopNow: d.command_stop(now); break;
    case kGear: d.command_gear((char)p.b, now); break;
    case kPivotCmd: d.command_pivot((int)lroundf(p.a), p.b, now); break;
    default: break;
  }
  return p.cmd;
}

// The DGX is there: DTR up for USB_SETTLE_MS; gone once it has been down USB_DROP_MS.
struct UsbPresence
{
  bool on = false, high = false;
  uint32_t since = 0;

  bool update(bool dtr, uint32_t now)
  {
    if (dtr != high) {
      high = dtr;
      since = now;
    }
    if (high && !on && now - since >= USB_SETTLE_MS) on = true;
    if (!high && on && now - since >= USB_DROP_MS) on = false;
    return on;
  }
};

}  // namespace autot


#ifdef ARDUINO
#include <Arduino.h>

#define UGV_OUT Serial2  // TX2 pin 8: the UGV frame

static autot::Drive drive;
static autot::LineIn input;
static autot::UsbPresence presence;
static elapsedMicros since_frame;
static elapsedMillis since_status;

// One line to USB, only when it fits, so a host that stopped reading never stalls the frames.
static void say(const char * text)
{
  const int n = (int)strlen(text);
  if (Serial.availableForWrite() >= n + 2) {
    Serial.write(text, n);
    Serial.write("\r\n", 2);
  }
}

static void status()
{
  char buf[320];
  drive.status(buf, sizeof buf, millis());
  say(buf);
}

void setup()
{
  Serial.begin(115200);               // USB: the rate is ignored
  UGV_OUT.begin(100000, SERIAL_8E2);  // the frame, as the module sent it
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop()
{
  const bool usb = presence.update(usb_configuration && Serial.dtr(), millis());
  static bool was_usb = false;
  if (usb && !was_usb) say("UGV-AUTO auto_teensy_safe.cpp built " __DATE__ " " __TIME__ ": C <km/h> <steer%>, T <thr%> <steer%>, "
                           "G <D|N|R>, P <speed%> <rotate%>, M <km/h>, X, ?");
  was_usb = usb;

  while (Serial.available()) {
    if (input.feed((char)Serial.read()) == autot::kLine && usb) {
      if (autot::apply(drive, input.line(), millis()) == autot::kStatus) status();
    }
  }

  if (since_frame >= autot::kPeriodUs) {
    since_frame -= autot::kPeriodUs;
    if (since_frame > autot::kPeriodUs) since_frame = 0;
    uint8_t f[autot::kFrameLen];
    drive.frame(drive.step(usb, millis()), f);
    UGV_OUT.write(f, autot::kFrameLen);
  }

  if (usb && since_status >= autot::STATUS_MS) {
    since_status = 0;
    status();
  }

  // LED: on = the DGX commanding; fast blink = connected, no commands; slow blink = no DGX.
  const uint32_t ms = millis();
  const bool led = usb ? (drive.commanded || (ms % 200) < 100) : (ms % 1000) < 80;
  digitalWriteFast(LED_BUILTIN, led);
}

#endif  // ARDUINO
