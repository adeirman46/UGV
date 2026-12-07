// pid_teensy.cpp: drive the UGV from the keyboard, by hand (throttle %) or at a set speed (PID). Teensy 4.1, no remote.
//
//   PC --USB--> [Teensy 4.1] pin 8 (TX2) --UART frame--> UGV controller   (GND shared; the S.Bus receiver is not used)
//   UGV display bus --RS485--> USB485 --> PC: speed_to_teensy.py (RE.py decodes it) --USB--> Teensy: the speed
//
//   Flash:  pio run -t upload
//   Speed:  python3 speed_to_teensy.py   (leave it running: about one speed reading a second; PID mode needs it)
//   Drive:  pio device monitor           (each key acts the moment it is pressed)
//
//   F      forward: gear D        B  backward: gear R       (both modes; a new direction starts from stop)
//   A / D  steer left / right while held; straight again when let go (both modes)
//   SPACE  stop: speed / throttle 0, steering straight (both modes; the gear stays)
//   ?      status
//   m      MANUAL mode (at power-up): W / S throttle up / down MANUAL_STEP_PCT (2 %) a press, up to MANUAL_MAX_PCT
//   p      PID mode: type a speed in km/h + Enter: 5 = 5 km/h, 10 = 10 km/h, 0 = stop. W / S: +-1 km/h.
//          Until a speed is typed the throttle stays where it was.
//
// THE PID runs here, one step per speed reading (about one every 1.1 s, the display's whole numbers):
//   e = target - speed;   throttle % = KFF * target + KP * e + KI * sum(e * dt) - KD * d(speed)/dt,   0..OUT_MAX_PCT
//   No windup at 0 or OUT_MAX_PCT; a lower target scales the integral down with it. The first speed typed starts the
//   integral at the throttle there is, so p while moving does not jerk. The speed is a magnitude: F / B give the
//   direction. The throttle sent moves at most RISE_PCT_PER_S up and FALL_PCT_PER_S down, in both modes.
//
// F <-> B: speed / throttle to 0; the gear changes once the throttle has been at stop GEAR_WAIT_MS and the UGV reads
//   0 km/h (or no speed is coming). At power-up, and whenever the monitor was closed: manual mode, gear N.
// A speed typed in PID mode holds until you type 0 (or SPACE). It STOPS BY ITSELF only when the monitor is closed
//   (Ctrl+C) or USB is gone: the "radio lost" frame at once, then back to the power-up state.
// NO SPEED READING for READING_TIMEOUT_MS, or speed_to_teensy.py quit: the PID pauses: the throttle stays where the last
//   reading put it, the target stays, and the PID carries on when readings come back. (Until 2026-12-07 this set the
//   target to 0; readings went missing for > 4 s whenever stream.sh read the same RS485 adapter as the forwarder.)
//
// Prints one line per speed reading while the PID drives, otherwise only what changes.
//
// speed_to_teensy.py sends each reading as STX "M <km/h>" LF in one write (STX "Q" LF when it quits); they are kept
// apart from the keys. It opens the port only for that write, so DTR still tells whether the monitor is open: DTR
// must be up USB_SETTLE_MS before the keyboard counts as there. The DTR bit itself is read, not (bool)Serial: Linux
// re-sends the line state on every open, and (bool)Serial reads false for 15 ms after each one; with the forwarder
// opening the port once a second that looked like the monitor closing (back to gear N every reading, 2026-12-07).
//
// The frame is the one in sbus_to_uart.cpp / wasd_ugv.cpp (reverse engineered, uart_reverse.ipynb):
//   [0xDC][crc][rotate][rotation speed][steering][throttle][gear][0x00][link][0xCD][crc]
//   channels 16-bit big-endian, 0..40000, 20000 = centre / stop. 100000 baud 8E2, every 22 ms. Pivot never used.
//
// On a PC (from RE_UGV_UART): g++ -std=c++17 -Wall -Wextra alt_codes/pid_teensy/test_pid_teensy.cpp -o /tmp/t && /tmp/t
//
// FIRST TEST: UGV on blocks, tracks off the ground, someone at its power switch. speed_to_teensy.py running and
// showing 0 km/h. In the monitor: f, then w a few times (manual): the tracks turn, the speed shows. SPACE. Then p, 1 +
// Enter: the speed climbs to 1 and stays. 0 + Enter, b, 1 + Enter: the same backwards. Then close the monitor while
// moving: it stops. Stop speed_to_teensy.py while the PID drives: the throttle holds, and the PID resumes when you
// start it again.

#include <stdint.h>
#include <stdlib.h>

namespace pidt {

// ── Settings: change, rebuild, flash ─────────────────────────────────────────
// Manual mode
constexpr int MANUAL_MAX_PCT = 30;             // W stops here: % of full throttle
constexpr int MANUAL_STEP_PCT = 2;             // one W / S press
// PID mode. The gains are a cautious start from PID_Speed's simulations (test_speed_pid.cpp), not from the vehicle.
// Tuning, on blocks first: KI 0, raise KP until the speed gets near the target without swinging, then add KI.
constexpr float KP = 1.0f;                     // throttle % per km/h of error
constexpr float KI = 1.0f;                     // throttle % per km/h of error, per second
constexpr float KD = 0.0f;                     // throttle % per km/h/s the speed changes (whole-number readings: noisy)
constexpr float KFF = 0.0f;                    // throttle % per km/h of target, at once (feed-forward)
constexpr float OUT_MAX_PCT = 100.0f;          // the PID's throttle ceiling, % of full
constexpr float TARGET_STEP_KMH = 1.0f;        // one W / S press in PID mode
constexpr uint32_t READING_TIMEOUT_MS = 4000;  // no speed reading this long: the PID pauses. One comes every ~1.1 s,
                                               // but the RS485 logs of 2026-12-07 miss one now and then: gaps to 3.3 s
constexpr float READING_MAX = 500.0f;          // a reading (or a typed speed) above this is not a speed: ignored
constexpr float DT_MIN = 0.05f, DT_MAX = 4.0f; // the time between two readings, s, as the PID uses it
// Both modes
constexpr int RISE_PCT_PER_S = 20;             // the throttle sent rises at most this % of full per second
constexpr int FALL_PCT_PER_S = 60;             // ... and falls at most this fast
constexpr int STEER_PCT = 50;                  // A / D held: steering to this % of its travel
constexpr int STEER_MS = 500;                  // steering: straight to full travel takes this long, both ways
constexpr uint32_t FIRST_HOLD_MS = 700;        // A / D pressed: steers at least this long (the keyboard's repeat delay)
constexpr uint32_t REPEAT_HOLD_MS = 200;       // A / D held: straight again this long after the last repeat
constexpr uint32_t GEAR_WAIT_MS = 500;         // F <-> B: throttle at stop this long (and 0 km/h read) first
constexpr uint32_t USB_SETTLE_MS = 300;        // DTR up this long = the monitor is open (the forwarder's opens: ms)
constexpr uint32_t USB_DROP_MS = 50;           // DTR down this long = the monitor is closed: stop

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

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

// ── The PID ──────────────────────────────────────────────────────────────────
struct Gains
{
  float kp, ki, kd, kff;
};

// The last step: out = ff + p + i + d, clamped to 0..out_max. Throttle %.
struct Terms
{
  float ff, p, i, d, out;
};

class Pid
{
public:
  // dt > 0: a new reading, dt s after the one before: integrate, and differentiate the speed (not the error, so a new
  // target does not kick). dt = 0: only the target moved: ff and p again, the integral as it is. Returns throttle %.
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

  // Start from the throttle there is (%), so taking over does not jerk.
  void preload(float pct) { i_ = pct; }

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

// ── Keys and speed readings -> what to send ──────────────────────────────────
enum Mode { kManual, kPid };

// What just happened that the keyboard should hear about; the caller prints it and clears it.
enum Event { kNone, kNeedGear, kNoSpeed, kPaused, kSpeedQuit, kResumed, kNeedTarget, kBadNumber, kNotPid };

struct Drive
{
  Mode mode = kManual;
  int dir = 0;              // +1 forward (F), -1 reverse (R), 0 neither yet: gear N
  uint8_t gear = kGearN;    // the gear being sent: follows dir once the UGV is at stop
  int manual_pct = 0;       // manual: the throttle W / S set, %
  bool pid_set = false;     // PID: a speed has been typed since p (until then the throttle holds at hold)
  int32_t hold = 0;         // PID, before a speed is typed: the throttle, counts
  float target = 0.0f;      // PID: km/h
  int32_t out = 0;          // throttle being sent, counts above stop
  int steer_dir = 0;        // -1 left, +1 right, 0 straight
  uint32_t steer_until = 0;
  int32_t steer = kCentre;  // steering being sent
  uint32_t moved_ms = 0;    // the last time out was above stop
  uint32_t last_ms = 0;
  float speed = 0.0f;       // the last reading, km/h
  bool seen = false;        // a reading has come (and speed_to_teensy.py has not quit since)
  uint32_t read_ms = 0;
  bool paused = false;      // PID driving, but no speed reading: throttle held where the last reading put it
  Pid pid;
  Event event = kNone;

  uint8_t want() const { return dir > 0 ? kGearD : dir < 0 ? kGearR : kGearN; }
  bool in_gear() const { return dir != 0 && gear == want(); }
  bool fresh(uint32_t now) const { return seen && now - read_ms < READING_TIMEOUT_MS; }
  bool pid_driving() const { return mode == kPid && pid_set && target > 0; }

  void key(char c, uint32_t now)
  {
    switch (c) {
      case 'm': case 'M': manual(); break;
      case 'p': case 'P': pid_mode(); break;
      case 'f': case 'F': direction(+1); break;
      case 'b': case 'B': direction(-1); break;
      case 'w': case 'W': if (mode == kManual) manual_step(+1); else nudge(+1, now); break;
      case 's': case 'S': if (mode == kManual) manual_step(-1); else nudge(-1, now); break;
      case 'a': case 'A': steer_key(-1, now); break;
      case 'd': case 'D': steer_key(+1, now); break;
      case ' ': stop(); break;
    }
  }

  // m: by hand, carrying on at the throttle there is now (up to MANUAL_MAX_PCT).
  void manual()
  {
    if (mode == kManual) return;
    const int pct = (int)((out + kPerPct / 2) / kPerPct);
    manual_pct = pct > MANUAL_MAX_PCT ? MANUAL_MAX_PCT : pct;
    mode = kManual;
    pid_set = false;
    target = 0.0f;
    pid.reset();
  }

  // p: PID mode. The throttle stays where manual mode had it until a speed is typed.
  void pid_mode()
  {
    if (mode == kPid) return;
    mode = kPid;
    hold = dir ? manual_pct * kPerPct : 0;
    pid_set = false;
    target = 0.0f;
    pid.reset();
  }

  // F / B: a new direction starts from stop; the gear follows in step().
  void direction(int d)
  {
    if (d == dir) return;
    dir = d;
    manual_pct = 0;
    if (mode == kPid) {
      pid_set = true;  // target 0: type a speed again
      target = 0.0f;
    }
    pid.reset();
  }

  void stop()
  {
    steer_dir = 0;
    manual_pct = 0;
    if (mode == kPid) {
      pid_set = true;
      target = 0.0f;
    }
    pid.reset();
  }

  void manual_step(int s)
  {
    if (!dir) {
      if (s > 0) event = kNeedGear;
      return;
    }
    const int p = manual_pct + s * MANUAL_STEP_PCT;
    manual_pct = p < 0 ? 0 : p > MANUAL_MAX_PCT ? MANUAL_MAX_PCT : p;
  }

  // PID mode, W / S: the typed speed +- TARGET_STEP_KMH.
  void nudge(int s, uint32_t now)
  {
    if (!pid_set) {
      event = kNeedTarget;
      return;
    }
    const float t = target + s * TARGET_STEP_KMH;
    set_speed(t < 0.0f ? 0.0f : t, now);
  }

  // PID mode: a typed speed, km/h (0 = stop). False if refused; event says why.
  bool set_speed(float kmh, uint32_t now)
  {
    if (mode != kPid) {
      event = kNotPid;
      return false;
    }
    if (!(kmh >= 0.0f && kmh <= READING_MAX)) {  // NaN too
      event = kBadNumber;
      return false;
    }
    if (kmh == 0.0f) {
      pid_set = true;
      target = 0.0f;
      pid.reset();
      return true;
    }
    if (!dir) {
      event = kNeedGear;
      return false;
    }
    if (!fresh(now)) {
      event = kNoSpeed;
      return false;
    }
    if (!pid_driving()) {  // taking over: from the throttle there is
      pid.reset();
      pid.preload((float)out / kPerPct);
    } else if (kmh < target) {
      pid.scale_integral(kmh / target);
    }
    target = kmh;
    pid_set = true;
    if (in_gear()) pid.step(target, speed, 0.0f, OUT_MAX_PCT);
    return true;
  }

  // The terminal sends no key-up: a held key repeats. Steer while the repeats keep coming.
  void steer_key(int d, uint32_t now)
  {
    if (d == steer_dir) {
      const uint32_t u = now + REPEAT_HOLD_MS;
      if ((int32_t)(u - steer_until) > 0) steer_until = u;
    } else {
      steer_dir = d;
      steer_until = now + FIRST_HOLD_MS;
    }
  }

  // A speed reading, km/h: one PID step while the PID drives. False if it is not a speed (then ignored).
  bool reading(float kmh, uint32_t now)
  {
    if (!(kmh >= 0.0f && kmh <= READING_MAX)) return false;  // NaN too
    const float dt = seen ? (float)(now - read_ms) / 1000.0f : 0.0f;
    speed = kmh;
    read_ms = now;
    seen = true;
    if (paused) {
      paused = false;
      if (pid_driving()) event = kResumed;
    }
    if (in_gear() && pid_driving()) pid.step(target, speed, dt > 0 ? clampf(dt, DT_MIN, DT_MAX) : 0.0f, OUT_MAX_PCT);
    return true;
  }

  // speed_to_teensy.py quit: no speed from now on. The PID pauses (throttle held) until readings come back.
  void lost()
  {
    seen = false;
    if (pid_driving() && !paused) {
      paused = true;
      event = kSpeedQuit;
    }
  }

  // One frame. usb: the monitor is open. False: send the radio-lost frame.
  bool step(bool usb, uint32_t now)
  {
    uint32_t dt = now - last_ms;
    last_ms = now;
    if (dt > 100) dt = 100;
    if (!usb) {  // back to the power-up state
      mode = kManual;
      dir = 0;
      gear = kGearN;
      manual_pct = 0;
      pid_set = false;
      hold = 0;
      target = 0.0f;
      out = 0;
      steer_dir = 0;
      steer = kCentre;
      moved_ms = now;
      paused = false;
      pid.reset();
      return false;
    }
    // No speed reading for READING_TIMEOUT_MS: the PID pauses. No steps come without readings, so its throttle stays
    // where the last one put it; the target stays too. Only 0 / SPACE / closing the monitor stop it.
    if (!pid_driving()) paused = false;
    else if (!fresh(now) && !paused) {
      paused = true;
      event = kPaused;
    }

    // Gear: changes only with the throttle at stop for GEAR_WAIT_MS and, if the speed is known, the UGV at 0 km/h.
    int32_t goal = 0;
    bool gear_changed = false;
    if (gear != want()) {
      if (out == 0 && now - moved_ms >= GEAR_WAIT_MS && (!fresh(now) || speed == 0.0f)) {
        gear = want();
        gear_changed = true;
        if (pid_driving()) pid.step(target, speed, 0.0f, OUT_MAX_PCT);  // a speed typed while it waited
      }
    } else if (dir == 0) {
      goal = 0;
    } else if (mode == kManual) {
      goal = manual_pct * kPerPct;
    } else if (!pid_set) {
      goal = hold;
    } else if (target > 0.0f) {
      goal = (int32_t)(pid.t.out * kPerPct + 0.5f);
    }
    if (!gear_changed) {  // the frame that changes the gear goes at stop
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

// ── USB input: keys from the monitor, readings from speed_to_teensy.py ───────
constexpr char STX = 0x02;  // a message from speed_to_teensy.py follows, up to LF
constexpr int MSG_MAX = 31;

class Input
{
public:
  enum Got { kNothing, kKey, kMsg };

  Got feed(char c)
  {
    if (c == STX) {
      in_msg_ = true;
      len_ = 0;
      over_ = false;
      esc_ = 0;
      return kNothing;
    }
    if (in_msg_) {
      if (c == '\n' || c == '\r') {
        in_msg_ = false;
        msg_[len_] = '\0';
        return len_ && !over_ ? kMsg : kNothing;
      }
      if (len_ < MSG_MAX) msg_[len_++] = c;
      else over_ = true;
      return kNothing;
    }
    // Escape sequences (arrow keys: ESC [ A .. D, which must not steer or speed up) are skipped whole.
    if (esc_ == 2) {
      if (c >= 0x40 && c <= 0x7E) esc_ = 0;  // the final byte
      return kNothing;
    }
    if (esc_ == 1) {
      esc_ = 0;
      if (c == '[' || c == 'O') {
        esc_ = 2;
        return kNothing;
      }
    }
    if (c == 0x1B) {
      esc_ = 1;
      return kNothing;
    }
    key_ = c;
    return kKey;
  }

  char key() const { return key_; }
  const char * msg() const { return msg_; }

private:
  char msg_[MSG_MAX + 1] = {};
  char key_ = 0;
  uint8_t len_ = 0, esc_ = 0;
  bool in_msg_ = false, over_ = false;
};

// PID mode: the speed being typed. Digits and '.', backspace; Enter ends it.
class NumberIn
{
public:
  enum Got { kNo, kTyped, kErased, kEnter };

  Got feed(char c)
  {
    if ((c >= '0' && c <= '9') || c == '.') {
      if (n_ < LEN) {
        buf_[n_++] = c;
        buf_[n_] = '\0';
      }
      return kTyped;
    }
    if (c == '\b' || c == 0x7F) {
      if (!n_) return kNo;
      buf_[--n_] = '\0';
      return kErased;
    }
    if ((c == '\r' || c == '\n') && n_) return kEnter;  // the LF of CR LF, an empty line: nothing
    return kNo;
  }

  // After kEnter: the number (false if it is not one), and the line is cleared.
  bool take(float & v)
  {
    char * end;
    v = strtof(buf_, &end);
    const bool ok = end != buf_ && *end == '\0';
    clear();
    return ok;
  }

  void clear()
  {
    n_ = 0;
    buf_[0] = '\0';
  }
  const char * text() const { return buf_; }
  int len() const { return n_; }

private:
  static constexpr int LEN = 7;
  char buf_[LEN + 1] = {};
  int n_ = 0;
};

// "M <km/h>": a reading.
inline bool parse_reading(const char * s, float & v)
{
  if (s[0] != 'M' || s[1] != ' ') return false;
  char * end;
  v = strtof(s + 2, &end);
  if (end == s + 2) return false;
  while (*end == ' ') end++;
  return *end == '\0';
}

// The monitor is open: DTR up for USB_SETTLE_MS (speed_to_teensy.py's open-write-close raises it for a few ms only),
// and closed once DTR has been down USB_DROP_MS.
struct UsbPresence
{
  bool on = false, high = false;
  uint32_t since = 0;  // when DTR last went up / down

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

}  // namespace pidt


#ifdef ARDUINO
#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#define UGV_OUT Serial2  // TX2 pin 8: the UGV frame

static pidt::Drive drive;
static pidt::Input input;
static pidt::NumberIn number;
static pidt::UsbPresence presence;
static elapsedMicros since_frame;

// One line to USB, only when it fits, so a host that stopped reading never stalls the frames. A half-typed speed is
// cleared first and typed out again below, so what the Teensy says never lands in the middle of it.
static void say(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
static void say(const char * fmt, ...)
{
  char buf[240];
  int n = 0;
  if (number.len()) n = snprintf(buf, sizeof buf, "\r\x1b[K");
  va_list ap;
  va_start(ap, fmt);
  const int m = vsnprintf(buf + n, sizeof buf - n - 2, fmt, ap);
  va_end(ap);
  if (m < 0) return;
  n += m;
  if (n > (int)sizeof buf - 3) n = sizeof buf - 3;
  buf[n++] = '\r';
  buf[n++] = '\n';
  if (number.len()) n += snprintf(buf + n, sizeof buf - n, "speed> %s", number.text());
  if (n > (int)sizeof buf - 1) n = sizeof buf - 1;
  if (Serial.availableForWrite() >= n) Serial.write(buf, n);
}

static void status()
{
  const uint32_t now = millis();
  char gear[32], spd[48], what[96];
  if (drive.gear == drive.want()) snprintf(gear, sizeof gear, "%c", pidt::gear_letter(drive.gear));
  else snprintf(gear, sizeof gear, "%c -> %c (stopping first)", pidt::gear_letter(drive.gear),
                pidt::gear_letter(drive.want()));
  if (drive.fresh(now)) snprintf(spd, sizeof spd, "%g km/h", drive.speed);
  else if (drive.seen) snprintf(spd, sizeof spd, "-- (no reading for %lu s)", (unsigned long)((now - drive.read_ms) / 1000));
  else snprintf(spd, sizeof spd, "-- (run speed_to_teensy.py)");
  const int now_pct = (int)(drive.out / pidt::kPerPct);
  if (drive.mode == pidt::kManual) {
    snprintf(what, sizeof what, "throttle set %d%% now %d%%", drive.manual_pct, now_pct);
  } else if (!drive.pid_set) {
    snprintf(what, sizeof what, "type a speed + Enter | throttle %d%% (held)", now_pct);
  } else if (drive.target > 0 && drive.paused) {
    snprintf(what, sizeof what, "target %g km/h | throttle %d%% HELD (PID paused: no speed reading)", drive.target,
             now_pct);
  } else if (drive.target > 0) {
    const pidt::Terms & t = drive.pid.t;
    snprintf(what, sizeof what, "target %g km/h | throttle %d%% (pid %.1f: p %.1f i %.1f%s)", drive.target, now_pct,
             t.out, t.p, t.i, (t.d != 0 || t.ff != 0) ? " +d/ff" : "");
  } else {
    snprintf(what, sizeof what, "target 0 | throttle %d%%", now_pct);
  }
  const char * st = drive.steer_dir < 0 ? "LEFT" : drive.steer_dir > 0 ? "RIGHT" : "straight";
  say("%s | gear %s | %s | speed %s | steer %s", drive.mode == pidt::kManual ? "MANUAL" : "PID", gear, what, spd, st);
}

static void help()
{
  say("pid_teensy.cpp built %s %s (a speed holds until 0; no reading: PID paused, throttle held)", __DATE__, __TIME__);
  say("PID-UGV: F forward, B backward, A/D steer while held, SPACE stop, ? status. m MANUAL: W/S throttle +/-%d%% "
      "(max %d%%). p PID: type a speed in km/h + Enter (0 = stop), W/S +/-1 km/h. Speed from: python3 speed_to_teensy.py",
      pidt::MANUAL_STEP_PCT, pidt::MANUAL_MAX_PCT);
}

static void report_event()
{
  switch (drive.event) {
    case pidt::kNone: return;
    case pidt::kNeedGear: say("press F (forward) or B (backward) first"); break;
    case pidt::kNoSpeed: say("no speed reading: the PID needs one (python3 speed_to_teensy.py running? RS485 adapter?)"); break;
    case pidt::kPaused:
      say("no speed reading for %lu s: PID paused, throttle held at %d%%, target kept (0 + Enter or SPACE stops). "
          "Is anything else reading the RS485 adapter?",
          (unsigned long)(pidt::READING_TIMEOUT_MS / 1000), (int)(drive.out / pidt::kPerPct));
      break;
    case pidt::kSpeedQuit:
      say("speed_to_teensy.py quit: PID paused, throttle held at %d%%, target kept (0 + Enter or SPACE stops)",
          (int)(drive.out / pidt::kPerPct));
      break;
    case pidt::kResumed: say("speed readings back: PID running"); break;
    case pidt::kNeedTarget: say("PID mode: type a speed in km/h + Enter first"); break;
    case pidt::kBadNumber: say("not a speed (0..%g km/h)", pidt::READING_MAX); break;
    case pidt::kNotPid: say("numbers are speeds in PID mode: p first"); break;
  }
  drive.event = pidt::kNone;
}

// A key from the monitor. PID mode: digits make a speed (typed out as they come), Enter sets it.
static void on_key(char c)
{
  if (c == '?') {
    status();
    return;
  }
  if (drive.mode == pidt::kPid) {
    const int before = number.len();
    switch (number.feed(c)) {
      case pidt::NumberIn::kTyped:
        if (number.len() > before) {
          if (!before) Serial.write("speed> ");
          Serial.write(c);
        }
        return;
      case pidt::NumberIn::kErased: Serial.write("\b \b"); return;
      case pidt::NumberIn::kEnter: {
        Serial.write("\r\x1b[K");
        float v;
        if (!number.take(v)) drive.event = pidt::kBadNumber;
        else drive.set_speed(v, millis());
        return;
      }
      case pidt::NumberIn::kNo: break;
    }
  } else if ((c >= '0' && c <= '9') || c == '.') {
    drive.event = pidt::kNotPid;
    return;
  }
  const pidt::Mode was = drive.mode;
  drive.key(c, millis());
  if (drive.mode != was) {
    number.clear();
    if (drive.mode == pidt::kPid) say("PID mode: type a speed in km/h + Enter (0 = stop); m: manual");
    else say("MANUAL mode: W/S throttle; p: PID");
  }
}

void setup()
{
  Serial.begin(115200);               // USB: the rate is ignored
  UGV_OUT.begin(100000, SERIAL_8E2);  // the frame, as the module sent it
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop()
{
  const bool usb = presence.update(usb_configuration && Serial.dtr(), millis());  // not (bool)Serial: see the top
  static bool was_usb = false;
  if (usb && !was_usb) {
    number.clear();
    help();
    status();
  }
  was_usb = usb;

  while (Serial.available()) {
    const pidt::Input::Got got = input.feed((char)Serial.read());
    if (got == pidt::Input::kMsg) {
      float v;
      if (pidt::parse_reading(input.msg(), v)) {
        if (drive.reading(v, millis()) && usb && drive.pid_driving()) status();  // one line per reading
      } else if (input.msg()[0] == 'Q' && input.msg()[1] == '\0') {
        drive.lost();
      }
    } else if (got == pidt::Input::kKey && usb) {
      on_key(input.key());
    }
    report_event();
  }

  if (since_frame >= pidt::kPeriodUs) {
    since_frame -= pidt::kPeriodUs;
    if (since_frame > pidt::kPeriodUs) since_frame = 0;
    uint8_t f[pidt::kFrameLen];
    drive.frame(drive.step(usb, millis()), f);
    UGV_OUT.write(f, pidt::kFrameLen);
    report_event();
  }

  // One line whenever what you asked for changes (not on every repeat).
  static int last_manual = 0, last_dir = 0, last_steer = 0;
  static float last_target = 0.0f;
  static bool last_set = false;
  static uint8_t last_gear = pidt::kGearN;
  if (usb && (drive.manual_pct != last_manual || drive.target != last_target || drive.pid_set != last_set ||
              drive.dir != last_dir || drive.gear != last_gear || drive.steer_dir != last_steer))
    status();
  last_manual = drive.manual_pct;
  last_target = drive.target;
  last_set = drive.pid_set;
  last_dir = drive.dir;
  last_gear = drive.gear;
  last_steer = drive.steer_dir;

  // LED: on = monitor open and the speed coming; fast blink = monitor open, no speed; slow blink = no monitor.
  const uint32_t ms = millis();
  const bool led = usb ? (drive.fresh(ms) || (ms % 200) < 100) : (ms % 1000) < 80;
  digitalWriteFast(LED_BUILTIN, led);
}

#endif  // ARDUINO
