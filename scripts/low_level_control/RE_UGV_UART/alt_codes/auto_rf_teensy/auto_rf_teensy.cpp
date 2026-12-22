// auto_rf_teensy.cpp: the drive Teensy (at the front), driven by the DGX or by the RF remote. The DGX side is
// auto_teensy.cpp but the sticks' cap (autonomy, the console; 4G / Starlink). The remote's receiver sits on a second
// Teensy at the rear, which runs sbus_to_uart's guard and sends its UGV frame here over Ethernet
// (ethernet_combined/rear: sbus_to_ethernet.cpp or sbus_to_ethernet_safe.cpp); this Teensy passes it on to the UGV
// while the remote has the drive. The DGX's limits: auto_teensy.cpp's for autonomy (8 km/h, 50 % throttle under the
// PID), but the console's sticks at FULL throttle and pivot power (auto_teensy.cpp: 30 % each); the remote's limits
// are the rear Teensy's (sbus_to_ethernet.cpp: FULL SPEED, every cap at 100 %). auto_rf_teensy_safe.cpp is this
// file with auto_teensy_safe.cpp's SAFE limits, for driving near people.
//
//   BAYCKRC receiver --S.Bus--> [rear Teensy 4.1] ==Ethernet (UDP)==> [THIS Teensy 4.1] pin 8 (TX2) --UART--> UGV
//                                        DGX --USB (UGV-DRIVE)-------------^          GND shared with the UGV controller
//
// WHO DRIVES
//   DGX off, or nothing has its USB port open (ugv_drive not running): the REMOTE.
//   DGX on (ugv_drive has the port open): the DGX, exactly as auto_teensy.cpp. The remote is not passed on.
//   DGX on and the console's Remote button: ugv_drive sends "H 0" and the REMOTE drives, over its own 2.4 GHz radio,
//     while the video and everything else still go over 4G / Starlink. TELEOPERATION, AUTONOMOUS or HOLD send "H 1":
//     the DGX again. The choice holds until the other H (a USB glitch does not change it) or until this Teensy
//     restarts (then the DGX first, as at power-up).
//   Every change of hands starts from stop. The DGX, given the drive, starts from gear N and stop, as when its USB
//   connects. The remote, given it, passes only once its gear switch has been at N and both speed sticks at stop for
//   ARM_HOLD_MS (2 s), however its sticks were left and whatever the rear Teensy's own guard says (it arms the same
//   way at power-up); the same after every loss of the rear Teensy (no packet for RF_TIMEOUT_MS: the radio-lost frame
//   at once) and after X. The remote's own radio lost: the rear Teensy's guard sends the radio-lost frame and
//   disarms, as sbus_to_uart did; arm it again (gear N, sticks at rest, 2 s).
//
// USB: auto_teensy.cpp's commands, plus H:
//   C <km/h> <steer %>        drive at this speed (the PID): + forward, - backward, 0 stop; steering -100..100 %, + right
//   T <throttle %> <steer %>  open loop (the console's sticks)
//   P <speed %> <rotate %>    pivot, in gear N
//   G <D|N|R>                 the gear, at a standstill
//   M <km/h>                  the measured speed
//   X                         stop now: throttle 0, steering straight, gear N; the remote stopped too
//   ?                         status now
//   H 0 | H 1                 the remote drives | the DGX drives. While the remote drives, C T P G are ignored.
// The ST line, 10 a second, is auto_teensy.cpp's with the remote in the old remote firmware's keys, so ugv_drive and
// the console show it (the console lights Remote and shows the remote's sticks):
//   host=1 the DGX drives, 0 the remote; why=released while the remote drives; rx=1 the remote's radio up (and the
//   rear Teensy's packets coming); st: the DGX's ARMED / STOPPED, or for the remote LOST, DISARMED / ARMING (the
//   hand-over waiting for it at rest), then the rear Teensy's guard (ARMED GEARCUT DISARMED ARMING LOST STOPPED KILL);
//   gear thr spd steer rot: what goes to the UGV, whoever sends it; rgear rthr rsteer rspd rrot: the remote's gear
//   switch and sticks (% of travel), whoever drives, - and 0 while it is down; lim rlim: the remote's speed and
//   rotate limits % (the rear Teensy's), hlim hsteer: the DGX's; fw=auto_rf; at the end src=DGX|RF, eth=1 (the
//   Ethernet link up), rfage (ms since the rear Teensy's last packet), rfpk / rfbad (packets taken / dropped), rfst
//   (the rear Teensy's guard), rfhost=1 (a USB host overrides channels on the rear Teensy).
//   The DGX side and its PID: auto_teensy.cpp's own description (combined/auto_teensy.cpp) holds here word for word,
//   but for host, rx and rgear, which say what is written above.
//
// ETHERNET: the Teensy 4.1's own port (the Ethernet kit: a MagJack on its 6-pin header) into the vehicle's switch
// (TP-Link TL-SG1016DE), like the rear Teensy's, the DGX's, the V6X's and the LiDAR's; one cable straight to the
// rear Teensy works the same. 192.168.77.x is the two Teensys' own network. This Teensy is FRONT_IP and only
// LISTENS: it takes the packets from REAR_IP to RF_PORT, drops the rest of what the switch sends every port (the
// V6X's broadcast MAVLink, everyone's ARP; nobody asks for 192.168.77.2, so it never answers) and sends nothing. On purpose: FNET, the stack under Teensyduino's NativeEthernet, waits for the Ethernet hardware
// with no timeout when it sends, and the Teensy that drives the UGV must never wait. NativeEthernet itself is not
// used for the same reason: its begin() with a fixed address waits for a cable for ever, and this Teensy sends the
// UGV its frame every 22 ms, rear Teensy or not. Nothing to install: FNET comes with Teensyduino.
//
// FLASH: this file and ethernet_combined/front/usb_names.c (UGV-DRIVE) into RE_UGV_UART/src/, nothing else there,
// then pio run -t upload (or reboot the DGX: its boot service flashes src/). The rear Teensy has its own project,
// ethernet_combined/rear: never put its file in RE_UGV_UART/src/ (the boot service would flash it onto this one).
//
// LED: on = someone drives (the DGX commanding, or the remote's frames passing); fast blink = the DGX connected, no
// commands; the remote's turn: one slow blink a second = waiting for it (at rest 2 s, or its own arming), two = no
// remote (no packets, or its radio down).
//
// On a PC (from RE_UGV_UART), with the rear Teensy's own code in front of it, from the remote's sticks to the frame:
//   g++ -std=c++17 -Wall -Wextra alt_codes/auto_rf_teensy/test_auto_rf_teensy.cpp -o /tmp/t && /tmp/t
//
// FIRST TEST: UGV on blocks, tracks off the ground, someone at its power switch. DGX off: arm the remote (gear N,
// sticks at rest, 2 s): LED on, the tracks follow the sticks; pull an Ethernet cable: they stop at once. DGX on, the
// console: TELEOPERATION drives from the screen; Remote: the tracks stop, the remote at rest 2 s, then it drives and
// the console shows its sticks; TELEOPERATION again: the console drives.
#define AUTO_RF_FILE "auto_rf_teensy.cpp"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace autot {

// ── Settings: change, rebuild, flash ─────────────────────────────────────────
constexpr float MAX_KMH = 8.0f;                // C: the fastest the DGX may ask for, either way
constexpr float OUT_MAX_PCT = 50.0f;           // PID: the throttle's ceiling, % of full
constexpr int MANUAL_MAX_PCT = 100;            // T: the throttle's ceiling, % of full (30 -> 100 on 2026-12-22:
                                               // the console's sticks at full speed, as the remote; it was ~5 km/h)
constexpr int STEER_MAX_PCT = 80;              // steering: at most this % of its travel
constexpr int ROT_SPEED_MAX_PCT = 100;         // P: rotation speed (the pivot's power), at most this % of full (30 -> 100
                                               // on 2026-12-22: pivoting stalled, "no power"; as the remote)
constexpr int ROTATE_MAX_PCT = 100;            // P: the rotate channel, at most this % of its travel
// The sticks' speed limit (2026-12-22, "max 30 km/h"): the console's T and the RF remote alike. Over it, measured, the
// throttle's ceiling comes down; under it again, back up. It needs the DGX's speed (M): without one, no km/h limit.
constexpr float MANUAL_MAX_KMH = 30.0f;        // the sticks: at most this fast, either way (with a speed reading)
constexpr float GOV_CUT_PCT_PER_KMH_S = 10.0f; // over it: the ceiling falls this % of full per second, per km/h over
constexpr float GOV_RECOVER_PCT_PER_S = 10.0f; // GOV_BAND_KMH under it: the ceiling comes back this fast
constexpr float GOV_BAND_KMH = 1.0f;
// It must never hold the UGV back on a wrong speed (a GNSS jump by a building):
constexpr float GOV_SLEW_KMH_PER_S = 8.0f;     // the speed it goes by rises at most this fast (the UGV gains about 4)
constexpr float GOV_MIN_PCT = 30.0f;           // and the ceiling stays at least this: 5.5 km/h on the flat (2026-12-22)
constexpr float GOV_STILL_KMH = 1.0f;          // throttle at stop and slower than this (or no reading): ceiling whole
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
constexpr int RISE_PCT_PER_S = 20;             // the throttle sent rises at most this % of full per second
constexpr int FALL_PCT_PER_S = 60;             // ... and falls at most this fast
constexpr int PIVOT_RISE_PCT_PER_S = 50;       // P: the rotation speed rises at most this fast (the remote's ramp,
                                               // sbus_to_ethernet.cpp; 0 -> 100 %: 2 s; was the throttle's 20 %/s)
constexpr int STEER_MS = 500;                  // steering: straight to full travel takes this long, both ways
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

// ── The sticks' speed limit ─────────────────────────────────────────────────
// A throttle ceiling, % of full: down while the speed is over MANUAL_MAX_KMH (from the throttle being sent, so it
// bites at once), back up once it is GOV_BAND_KMH under; whole again with the throttle at stop and the UGV (nearly)
// still. With the reading stale it holds where it is.
struct Governor
{
  float cap = 100.0f;
  float v = 0.0f;  // the speed it goes by, km/h: the reading, but rising no faster than GOV_SLEW_KMH_PER_S
  // Every frame: the throttle being sent (%), the speed (km/h) and whether it is fresh, ms since the frame before.
  void update(float thr, float kmh, bool fresh, uint32_t dt_ms)
  {
    const float dt = (float)dt_ms / 1000.0f;
    if (fresh) v = clampf(kmh, 0.0f, v + GOV_SLEW_KMH_PER_S * dt);
    if (thr <= 0.0f && (!fresh || kmh < GOV_STILL_KMH)) {
      cap = 100.0f;
    } else if (fresh && v > MANUAL_MAX_KMH) {
      const float from = cap < thr ? cap : thr;
      cap = clampf(from - GOV_CUT_PCT_PER_KMH_S * (v - MANUAL_MAX_KMH) * dt, GOV_MIN_PCT, 100.0f);
    } else if (fresh && v < MANUAL_MAX_KMH - GOV_BAND_KMH) {
      cap = clampf(cap + GOV_RECOVER_PCT_PER_S * dt, GOV_MIN_PCT, 100.0f);
    }
  }
  void reset() { cap = 100.0f; }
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
  Governor gov;             // T: the sticks' speed limit (MANUAL_MAX_KMH)

  uint8_t want() const { return dir > 0 ? kGearD : dir < 0 ? kGearR : kGearN; }
  bool in_gear() const { return dir != 0 && gear == want(); }
  bool fresh(uint32_t now) const { return seen && now - read_ms < READING_TIMEOUT_MS; }
  bool estopped(uint32_t now) const { return estop && now - estop_ms < ESTOP_HOLD_MS; }
  bool pid_driving() const { return mode == kPid && target > 0.0f; }

  // A new direction starts from stop; the gear follows in step(). 0 keeps the gear (stopping does not shift).
  void direction(int d)
  {
    if (d == 0 || d == dir) return;
    dir = d;
    target = 0.0f;
    open_pct = 0;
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
    kmh = clampf(kmh, -MAX_KMH, MAX_KMH);
    if (fabsf(kmh) < MIN_KMH) kmh = 0.0f;
    direction(kmh > 0 ? 1 : kmh < 0 ? -1 : 0);
    const float mag = fabsf(kmh);
    if (mode != kPid || target <= 0.0f) {  // taking over (from open loop, stop, or a standstill): from the throttle there is
      if (mag > 0.0f) {
        pid.reset();
        pid.preload((float)out / kPerPct);
        pid_since = now;
      }
    } else if (mag < target) {
      pid.scale_integral(mag / target);
    }
    mode = kPid;
    if (mag == 0.0f) pid.reset();
    target = mag;
    if (in_gear() && target > 0.0f && fresh(now)) pid.step(target, speed, 0.0f, OUT_MAX_PCT);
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
    open_pct = clampi(pct < 0 ? -pct : pct, 0, MANUAL_MAX_PCT);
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
    if (in_gear() && pid_driving()) pid.step(target, speed, dt > 0 ? clampf(dt, DT_MIN, DT_MAX) : 0.0f, OUT_MAX_PCT);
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
      moved_ms = now;
      commanded = silent = paused = false;
      pid.reset();
      gov.reset();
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
      pid.reset();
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

    // The sticks' speed limit: T's throttle ceiling from the measured speed
    if (mode == kOpen) gov.update((float)out / kPerPct, speed, fresh(now), dt);
    else gov.reset();
    // Gear: only with the throttle at stop for GEAR_WAIT_MS and, if the speed is known, the UGV at 0 km/h.
    int32_t goal = 0;
    bool gear_changed = false;
    if (gear != want()) {
      if (out == 0 && now - moved_ms >= GEAR_WAIT_MS && (!fresh(now) || speed == 0.0f)) {
        gear = want();
        gear_changed = true;
        if (pid_driving() && fresh(now)) pid.step(target, speed, 0.0f, OUT_MAX_PCT);  // asked for while it waited
      }
    } else if (dir == 0) {
      goal = 0;
    } else if (mode == kOpen) {
      const float g = (float)open_pct < gov.cap ? (float)open_pct : gov.cap;  // the sticks' speed limit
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
      const int32_t up = PIVOT_RISE_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      const int32_t down = FALL_PCT_PER_S * kPerPct * (int32_t)dt / 1000;
      piv = pgoal > piv ? (piv + up < pgoal ? piv + up : pgoal) : (piv - down > pgoal ? piv - down : pgoal);
    }
    const int32_t rgoal = kCentre + (pivoting ? rot_cmd : 0) * kPerPct;
    const int32_t rstep = kCentre * (int32_t)dt / STEER_MS;
    rot = rgoal > rot ? (rot + rstep < rgoal ? rot + rstep : rgoal) : (rot - rstep > rgoal ? rot - rstep : rgoal);
    if (out > 0 || piv > 0) moved_ms = now;

    // Steering: slewed both ways, STEER_MS from straight to full travel.
    const int32_t sgoal = kCentre + steer_cmd * kPerPct;
    const int32_t sstep = kCentre * (int32_t)dt / STEER_MS;
    steer = sgoal > steer ? (steer + sstep < sgoal ? steer + sstep : sgoal)
                          : (steer - sstep > sgoal ? steer - sstep : sgoal);
    return true;
  }

  // auto_rf_teensy.cpp: what its ST line takes from the build (front::Front::status)
  int steer_now() const { return STEER_MAX_PCT; }
  int status_tail(char * buf, int n) const
  {
    if (n > 0) buf[0] = '\0';
    return 0;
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
                    "hlim=%d hsteer=%d hrlim=0 rgear=- fw=auto mode=%s want=%c tgt=%.1f kmh=%s cmd=%lu paused=%d",
                    stopped ? "STOPPED" : "ARMED", why, gear_letter(gear), (int)(out / kPerPct), (int)(piv / kPerPct),
                    (long)steer, (long)rot, (int)OUT_MAX_PCT, (int)OUT_MAX_PCT, STEER_MAX_PCT, mode_name(mode),
                    gear_letter(want()), target, kmh, (unsigned long)(age > 99999 ? 99999 : age), paused ? 1 : 0);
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

// ══ auto_rf: who drives, and the remote's frames from the rear Teensy ═══════════════════════════════════════════
namespace front {

// ── Settings: change, rebuild, flash. The rear Teensy (sbus_to_ethernet*.cpp) has the same addresses. ───────────
constexpr uint8_t FRONT_IP[4] = {192, 168, 77, 2};  // this Teensy
constexpr uint8_t REAR_IP[4] = {192, 168, 77, 3};   // the rear Teensy: a packet from any other address is dropped
constexpr uint8_t NETMASK[4] = {255, 255, 255, 0};
constexpr uint16_t RF_PORT = 7700;                   // the rear Teensy sends to 192.168.77.255, this port
constexpr uint32_t RF_TIMEOUT_MS = 100;              // no packet this long: the remote is lost (sbus_to_uart's 100 ms)
constexpr uint32_t ARM_HOLD_MS = 2000;               // given the drive, the remote passes only after its gear switch
                                                     // at N and both speed sticks at stop this long (sbus_to_uart's)
constexpr int STOP_BAND_PCT = 3;                     // "at stop": within this % of it (sbus_to_uart's)

// ── The rear Teensy's packet (sbus_to_ethernet*.cpp, rear::pack), one every 22 ms ───────────────────────────────
// 63 bytes, little-endian:
//    0  "UGRF"                          4  version (1)
//    5  flags: 1 = its radio up, 2 = the receiver's failsafe bit, 4 = a USB host overrides channels on the rear
//    6  its guard: 0 LOST 1 KILL 2 DISARMED 3 ARMING 4 ARMED 5 GEARCUT 6 STOPPED
//    7  its speed limit %               8  its rotate limit %              9  0
//   10  sequence number (+1 a packet)
//   14  the UGV frame (15 bytes): exactly what sbus_to_uart*.cpp would send the UGV now
//   29  the receiver's 16 channels, raw S.Bus (centred with the radio down): the remote's sticks, for the console
//   61  CRC-16/CCITT-FALSE of bytes 0..60
constexpr int kPacketLen = 63;
constexpr uint8_t kVersion = 1;
constexpr uint8_t kFlagRadio = 0x01, kFlagFailsafe = 0x02, kFlagHost = 0x04;
constexpr const char * kStateName[7] = {"LOST", "KILL", "DISARMED", "ARMING", "ARMED", "GEARCUT", "STOPPED"};

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor.
inline uint16_t crc16(const uint8_t * d, int n)
{
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) {
    c ^= (uint16_t)(d[i] << 8);
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

inline uint16_t rd16(const uint8_t * p) { return (uint16_t)(p[0] | p[1] << 8); }
inline uint32_t rd32(const uint8_t * p)
{
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// ── The remote's channels (sbus_to_uart.cpp's mapping): for the console, and the hand-over ─────────────────────
struct Calib
{
  uint16_t lo, mid, hi;
};
constexpr Calib kStick = {174, 992, 1811};  // CH1..CH4: the gimbal sticks
constexpr Calib kAux = {191, 1004, 1792};   // CH5..CH16: switches and knobs
constexpr int kChSteering = 1, kChThrottle = 2, kChRotateSpeed = 3, kChRotate = 4, kChGear = 7;
inline const Calib & calib_for(int ch) { return ch <= 4 ? kStick : kAux; }

// Raw S.Bus -> 0..40000, 20000 at the centre (sbus_to_uart's ugv::channel_value).
inline int32_t channel_value(uint16_t raw, const Calib & c)
{
  if (raw <= c.lo) return 0;
  if (raw >= c.hi) return 40000;
  if (raw <= c.mid) return (int32_t)((uint32_t)(raw - c.lo) * 20000u / (uint32_t)(c.mid - c.lo));
  return (int32_t)(20000u + (uint32_t)(raw - c.mid) * 20000u / (uint32_t)(c.hi - c.mid));
}

// A stick, % of its travel from the centre (-100..100): ugv_drive's rthr / rsteer / rspd / rrot.
inline int stick_pct(const uint16_t raw[16], int ch) { return (channel_value(raw[ch - 1], calib_for(ch)) - 20000) / 200; }

// The gear switch: D at raw ~191, N ~1004, R ~1792, split halfway (sbus_to_uart's ugv::gear_byte).
inline char gear_of(const uint16_t raw[16])
{
  const uint16_t r = raw[kChGear - 1];
  if (r < (kAux.lo + kAux.mid) / 2) return 'D';
  if (r > (kAux.mid + kAux.hi) / 2) return 'R';
  return 'N';
}

// The remote at its arm pose: gear N, throttle and rotation speed at stop (within STOP_BAND_PCT, or below).
inline bool at_rest(const uint16_t raw[16])
{
  const int32_t band = 20000 + STOP_BAND_PCT * 200;
  return gear_of(raw) == 'N' && channel_value(raw[kChThrottle - 1], kStick) <= band &&
         channel_value(raw[kChRotateSpeed - 1], kStick) <= band;
}

// ── UGV frames ──────────────────────────────────────────────────────────────────────────────────────────────────
inline uint16_t ch16(const uint8_t f[autot::kFrameLen], int at) { return (uint16_t)(f[at] << 8 | f[at + 1]); }

// A UGV frame: start, end and both CRCs right.
inline bool frame_ok(const uint8_t f[autot::kFrameLen])
{
  return f[0] == 0xDC && f[11] == 0x00 && f[13] == 0xCD && autot::crc8(f + 2, 11) == f[1] && autot::crc8(f, 14) == f[14];
}

// A frame that does not move the UGV: radio lost, or throttle and rotation speed at stop.
inline bool frame_still(const uint8_t f[autot::kFrameLen])
{
  return f[12] != autot::kLinkOk || (ch16(f, 8) == autot::kCentre && ch16(f, 4) == autot::kCentre);
}

inline char frame_gear(const uint8_t f[autot::kFrameLen])
{
  if (f[12] != autot::kLinkOk) return '-';
  return f[10] == autot::kGearD ? 'D' : f[10] == autot::kGearR ? 'R' : f[10] == autot::kGearN ? 'N' : '-';
}

// ── The remote, as the rear Teensy's packets bring it ──────────────────────────────────────────────────────────
struct RfIn
{
  uint8_t frame[autot::kFrameLen] = {};  // the rear Teensy's last UGV frame
  uint16_t raw[16] = {};                 // the receiver's channels
  uint8_t flags = 0, state = 0, limit = 0, rlimit = 0;
  bool seen = false;                     // a packet came, ever
  uint32_t last_ms = 0;                  // when the last one was taken
  uint32_t seq = 0;
  uint32_t packets = 0, bad = 0;

  bool fresh(uint32_t now) const { return seen && now - last_ms < RF_TIMEOUT_MS; }  // the rear Teensy is there
  bool radio(uint32_t now) const                                                    // ... and the remote is on
  {
    return fresh(now) && (flags & kFlagRadio) && !(flags & kFlagFailsafe);
  }
  const char * state_name() const { return state < 7 ? kStateName[state] : "?"; }

  // One datagram from the rear Teensy. False if it is not a packet (counted in bad) or an old one.
  bool packet(const uint8_t * p, int n, uint32_t now)
  {
    if (n != kPacketLen || p[0] != 'U' || p[1] != 'G' || p[2] != 'R' || p[3] != 'F' || p[4] != kVersion ||
        crc16(p, kPacketLen - 2) != rd16(p + kPacketLen - 2) || !frame_ok(p + 14)) {
      bad++;
      return false;
    }
    const uint32_t s = rd32(p + 10);
    // A repeat or an older one: dropped. A restarted rear Teensy counts from 0 again: taken once RF_TIMEOUT_MS passed.
    if (fresh(now) && (int32_t)(s - seq) <= 0) return false;
    memcpy(frame, p + 14, sizeof frame);
    for (int i = 0; i < 16; i++) raw[i] = rd16(p + 29 + 2 * i);
    flags = p[5];
    state = p[6];
    limit = p[7];
    rlimit = p[8];
    seq = s;
    last_ms = now;
    seen = true;
    packets++;
    return true;
  }
};

// The hand-over: the remote's frames reach the UGV only once it has been at rest (gear N, speed sticks at stop, its
// frame not moving) for ARM_HOLD_MS, whatever the rear Teensy's own guard says; again after every change of hands,
// every loss of the rear Teensy, and X. A loss of the radio alone is the rear Teensy's guard's (it disarms itself).
struct Gate
{
  bool open = false, holding = false;
  uint32_t since = 0;

  void close() { open = holding = false; }

  // valid: packets coming; rest: the remote at its arm pose, its frame not moving.
  bool update(bool valid, bool rest, uint32_t now)
  {
    if (!valid) {
      close();
      return false;
    }
    if (open) return true;
    if (!rest) {
      holding = false;
      return false;
    }
    if (!holding) {
      holding = true;
      since = now;
    }
    if (now - since >= ARM_HOLD_MS) open = true;
    return open;
  }
};

enum Source { kDgx, kRf };

struct Front
{
  autot::Drive drive;         // the DGX's side (auto_teensy*.cpp's, unchanged)
  RfIn rf;
  Gate gate;
  bool remote_asked = false;  // "H 0": the DGX handed the drive to the remote; "H 1" takes it back
  Source src = kRf;           // who drives this frame
  uint8_t sent[autot::kFrameLen] = {};  // the last frame to the UGV
  uint32_t handovers = 0;
  autot::Governor rgov;       // the sticks' speed limit on the remote's throttle (the DGX's speed reading)
  uint32_t last_ms = 0;

  Source who(bool usb) const { return usb && !remote_asked ? kDgx : kRf; }

  // One line from the DGX (only while it is there). Returns what it was: kStatus = answer now.
  autot::Cmd line(const char * s, uint32_t now)
  {
    if (s[0] == 'H' && s[1] == ' ' && (s[2] == '0' || s[2] == '1') && s[3] == '\0') {
      remote_asked = s[2] == '0';
      return autot::kNone;
    }
    const autot::Cmd c = autot::parse(s).cmd;
    if (c == autot::kStopNow) gate.close();  // X stops the remote too
    if (remote_asked &&
        (c == autot::kSpeed || c == autot::kOpenLoop || c == autot::kGear || c == autot::kPivotCmd)) {
      return c;                              // the remote drives: the DGX's driving commands are not applied
    }
    return autot::apply(drive, s, now);
  }

  // One frame, every 22 ms: what goes to the UGV. usb: the DGX's port is open.
  void step(bool usb, uint32_t now, uint8_t f[autot::kFrameLen])
  {
    uint32_t dt = now - last_ms;
    last_ms = now;
    if (dt > 100) dt = 100;
    const Source s = who(usb);
    if (s != src) {
      handovers++;
      gate.close();
    }
    src = s;
    if (s == kDgx) {
      drive.frame(drive.step(true, now), f);
    } else {
      drive.step(false, now);  // the DGX's side at its power-up state: it starts from stop when it takes over
      const bool valid = rf.fresh(now) && !drive.estopped(now);  // X: stopped until ESTOP_HOLD_MS after the last
      const bool rest = rf.radio(now) && at_rest(rf.raw) && frame_still(rf.frame);
      if (gate.update(valid, rest, now)) {
        memcpy(f, rf.frame, autot::kFrameLen);
        limit_remote(f, now, dt);
      } else {
        autot::build((uint16_t)autot::kCentre, (uint16_t)autot::kCentre, 0x00, autot::kLinkLost, f);  // radio lost
        rgov.reset();
      }
    }
    if (s == kDgx) rgov.reset();
    memcpy(sent, f, autot::kFrameLen);
  }

  // The sticks' speed limit on the remote's frame (D or R): its throttle no higher than the ceiling, the frame's CRCs
  // made again. The speed is the DGX's M (it keeps sending it while the remote drives); none: no km/h limit.
  void limit_remote(uint8_t f[autot::kFrameLen], uint32_t now, uint32_t dt)
  {
    const bool driving = f[12] == autot::kLinkOk && (f[10] == autot::kGearD || f[10] == autot::kGearR);
    const int32_t thr = driving ? (int32_t)ch16(f, 8) - autot::kCentre : 0;
    rgov.update(thr > 0 ? (float)thr / autot::kPerPct : 0.0f, drive.speed, drive.fresh(now), dt);
    const int32_t cap = (int32_t)(rgov.cap * autot::kPerPct + 0.5f);
    if (thr > cap) {
      const uint16_t v = (uint16_t)(autot::kCentre + cap);
      f[8] = (uint8_t)(v >> 8);
      f[9] = (uint8_t)(v & 0xFF);
      f[1] = autot::crc8(f + 2, 11);
      f[14] = autot::crc8(f, 14);
    }
  }

  // The ST line (no line end): auto_teensy*.cpp's, with the remote in the old remote firmware's keys.
  int status(char * buf, int n, uint32_t now, bool eth) const
  {
    const bool dgx = src == kDgx;
    const bool rx = rf.radio(now);
    const bool stopped = drive.estopped(now);
    char kmh[16];
    if (drive.fresh(now)) snprintf(kmh, sizeof kmh, "%.1f", drive.speed);
    else snprintf(kmh, sizeof kmh, "-");
    const char * st = stopped ? "STOPPED" : dgx ? "ARMED" : !rf.fresh(now) ? "LOST"
                      : !gate.open ? (gate.holding ? "ARMING" : "DISARMED") : rf.state_name();
    const char * why = stopped ? "estop" : !dgx ? "released" : drive.silent ? "host_silent" : "-";
    const char gear = dgx ? autot::gear_letter(drive.gear) : frame_gear(sent);
    const int thr = dgx ? (int)(drive.out / autot::kPerPct) : ((int)ch16(sent, 8) - (int)autot::kCentre) / (int)autot::kPerPct;
    const int spd = dgx ? (int)(drive.piv / autot::kPerPct) : ((int)ch16(sent, 4) - (int)autot::kCentre) / (int)autot::kPerPct;
    const long steer = dgx ? (long)drive.steer : (long)ch16(sent, 6);
    const long rot = dgx ? (long)drive.rot : (long)ch16(sent, 2);
    const bool known = rf.fresh(now);
    const uint32_t age = drive.cmd_ms ? now - drive.cmd_ms : 99999;
    const uint32_t rfage = rf.seen ? now - rf.last_ms : 99999;
    int len = snprintf(buf, n,
                       "ST st=%s host=%d why=%s ready=- rx=%d gear=%c thr=%d spd=%d steer=%ld rot=%ld lim=%d rlim=%d "
                       "hlim=%d hsteer=%d hrlim=0 rgear=%c rthr=%d rsteer=%d rspd=%d rrot=%d fw=auto_rf mode=%s "
                       "want=%c tgt=%.1f kmh=%s cmd=%lu paused=%d",
                       st, dgx ? 1 : 0, why, rx ? 1 : 0, gear, thr, spd, steer, rot, known ? rf.limit : 0,
                       known ? rf.rlimit : 0, (int)autot::OUT_MAX_PCT, drive.steer_now(), rx ? gear_of(rf.raw) : '-',
                       rx ? stick_pct(rf.raw, kChThrottle) : 0, rx ? stick_pct(rf.raw, kChSteering) : 0,
                       rx ? stick_pct(rf.raw, kChRotateSpeed) : 0, rx ? stick_pct(rf.raw, kChRotate) : 0,
                       dgx ? autot::mode_name(drive.mode) : "RF", autot::gear_letter(drive.want()), drive.target, kmh,
                       (unsigned long)(age > 99999 ? 99999 : age), drive.paused ? 1 : 0);
    if (len < 0 || len >= n) return len;
    const int tail = drive.status_tail(buf + len, n - len);  // the SAFE build's own keys (none in the other)
    if (tail > 0) len += tail;
    if (len >= n) return len;
    // vmax: the sticks' speed limit, km/h; gcap: its throttle ceiling now, % (the DGX's T, or the remote's)
    const int more = snprintf(buf + len, n - len,
                              " src=%s eth=%d rfage=%lu rfpk=%lu rfbad=%lu rfst=%s rfhost=%d vmax=%.0f gcap=%d",
                              dgx ? "DGX" : "RF", eth ? 1 : 0, (unsigned long)(rfage > 99999 ? 99999 : rfage),
                              (unsigned long)rf.packets, (unsigned long)rf.bad, known ? rf.state_name() : "-",
                              known && (rf.flags & kFlagHost) ? 1 : 0, autot::MANUAL_MAX_KMH,
                              (int)((dgx ? drive.gov.cap : rgov.cap) + 0.5f));
    return more > 0 ? len + more : len;
  }
};

}  // namespace front


#ifdef ARDUINO
#include <Arduino.h>
#include <fnet.h>

#define UGV_OUT Serial2  // TX2 pin 8: the UGV frame

static front::Front fr;
static autot::LineIn input;
static autot::UsbPresence presence;
static elapsedMicros since_frame, since_poll;
static elapsedMillis since_status, since_link;

// ── Ethernet: FNET directly, listening only (why: at the top) ─────────────────────────────────────────────────
static fnet_netif_desc_t eth_if = FNET_NULL;
static fnet_socket_t eth_sock = FNET_NULL;
static bool eth_link = false;
static const char * eth_state = "not started";

static fnet_return_t eth_mutex_init(fnet_mutex_t *) { return FNET_OK; }  // one thread, no RTOS: no locks (as NativeEthernet)
static void eth_mutex_nop(fnet_mutex_t *) {}
static fnet_time_t eth_ms() { return millis(); }
static fnet_ip4_addr_t ip4(const uint8_t a[4]) { return FNET_IP4_ADDR_INIT(a[0], a[1], a[2], a[3]); }

// The stack, this board's port (its MAC address from its fuses) at FRONT_IP, one UDP socket on RF_PORT. Returns at
// once, cable or not. False: no Ethernet, so no remote while the DGX is off; the DGX still drives (eth=0).
static bool eth_begin()
{
  static fnet_mutex_api_t mutex_api;
  static fnet_timer_api_t timer_api;
  mutex_api.mutex_init = eth_mutex_init;
  mutex_api.mutex_release = eth_mutex_nop;
  mutex_api.mutex_lock = eth_mutex_nop;
  mutex_api.mutex_unlock = eth_mutex_nop;
  timer_api.timer_get_ms = eth_ms;
  timer_api.timer_delay = nullptr;
  struct fnet_init_params init;
  memset(&init, 0, sizeof init);
  init.netheap_size = 64u * 1024u;  // NativeEthernet's
  init.netheap_ptr = new uint8_t[init.netheap_size];
  init.mutex_api = &mutex_api;
  init.timer_api = &timer_api;
  if (fnet_init(&init) == FNET_ERR) {
    eth_state = "the FNET stack did not start";
    return false;
  }
  uint8_t mac[6];
  const uint32_t m1 = HW_OCOTP_MAC1, m0 = HW_OCOTP_MAC0;
  mac[0] = (uint8_t)(m1 >> 8);
  mac[1] = (uint8_t)m1;
  mac[2] = (uint8_t)(m0 >> 24);
  mac[3] = (uint8_t)(m0 >> 16);
  mac[4] = (uint8_t)(m0 >> 8);
  mac[5] = (uint8_t)m0;
  if (fnet_netif_init(FNET_CPU_ETH0_IF, mac, sizeof mac) == FNET_ERR || !(eth_if = fnet_netif_get_default())) {
    eth_state = "no Ethernet port (a Teensy 4.1 without its Ethernet chip?)";
    return false;
  }
  fnet_netif_set_ip4_addr(eth_if, ip4(front::FRONT_IP), ip4(front::NETMASK));
  eth_sock = fnet_socket(AF_INET, SOCK_DGRAM, 0u);
  struct fnet_sockaddr_in local;
  memset(&local, 0, sizeof local);
  local.sin_family = AF_INET;
  local.sin_port = FNET_HTONS(front::RF_PORT);
  local.sin_addr.s_addr = INADDR_ANY;
  if (eth_sock == FNET_NULL || fnet_socket_bind(eth_sock, (struct fnet_sockaddr *)&local, sizeof local) == FNET_ERR) {
    eth_state = "no UDP socket";
    eth_sock = FNET_NULL;
    return false;
  }
  eth_state = "listening";
  return true;
}

// The rear Teensy's packets, all that came since the last loop.
static void eth_receive()
{
  if (eth_sock == FNET_NULL) return;
  for (int i = 0; i < 16; i++) {
    uint8_t buf[128];
    struct fnet_sockaddr from;
    fnet_size_t from_len = sizeof from;
    const fnet_ssize_t n = fnet_socket_recvfrom(eth_sock, buf, sizeof buf, 0u, &from, &from_len);
    if (n <= 0) break;
    if (((struct fnet_sockaddr_in *)&from)->sin_addr.s_addr != ip4(front::REAR_IP)) {
      fr.rf.bad++;  // not the rear Teensy
      continue;
    }
    fr.rf.packet(buf, (int)n, millis());
  }
}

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
  char buf[448];
  fr.status(buf, sizeof buf, millis(), eth_link);
  say(buf);
}

void setup()
{
  Serial.begin(115200);               // USB: the rate is ignored
  UGV_OUT.begin(100000, SERIAL_8E2);  // the frame, as the module sent it
  pinMode(LED_BUILTIN, OUTPUT);
  eth_begin();
}

void loop()
{
  const bool usb = presence.update(usb_configuration && Serial.dtr(), millis());
  static bool was_usb = false;
  if (usb && !was_usb) {
    char banner[320];
    snprintf(banner, sizeof banner,
             "UGV-AUTO %s built " __DATE__ " " __TIME__ ": C <km/h> <steer%%>, T <thr%%> <steer%%>, G <D|N|R>, "
             "P <speed%%> <rotate%%>, M <km/h>, X, ?, H <0|1> (0: the RF remote drives, 1: the DGX). Ethernet "
             "%u.%u.%u.%u: %s",
             AUTO_RF_FILE, front::FRONT_IP[0], front::FRONT_IP[1], front::FRONT_IP[2], front::FRONT_IP[3], eth_state);
    say(banner);
  }
  was_usb = usb;

  while (Serial.available()) {
    if (input.feed((char)Serial.read()) == autot::kLine && usb) {
      if (fr.line(input.line(), millis()) == autot::kStatus) status();
    }
  }
  eth_receive();

  if (since_frame >= autot::kPeriodUs) {
    since_frame -= autot::kPeriodUs;
    if (since_frame > autot::kPeriodUs) since_frame = 0;
    uint8_t f[autot::kFrameLen];
    fr.step(usb, millis(), f);
    UGV_OUT.write(f, autot::kFrameLen);
  }

  if (usb && since_status >= autot::STATUS_MS) {
    since_status = 0;
    status();
  }

  if (eth_if != FNET_NULL) {
    if (since_poll >= 1000) {  // the stack's timers, once a millisecond (NativeEthernet: an interrupt; here the loop)
      since_poll = 0;
      fnet_poll();
    }
    if (since_link >= 100) {
      since_link = 0;
      eth_link = fnet_netif_is_connected(eth_if) == FNET_TRUE;
    }
  }

  // LED: on = someone drives; fast blink = the DGX there, no commands; the remote's turn: one slow blink a second =
  // waiting for it (at rest 2 s, or its own arming), two = no remote (no packets, or its radio down).
  const uint32_t ms = millis(), t = ms % 1000;
  bool led;
  if (fr.src == front::kDgx) led = fr.drive.commanded || (ms % 200) < 100;
  else if (fr.gate.open && fr.sent[12] == autot::kLinkOk) led = true;
  else if (fr.rf.radio(ms)) led = t < 80;
  else led = t < 80 || (t >= 200 && t < 280);
  digitalWriteFast(LED_BUILTIN, led);
}

#endif  // ARDUINO
