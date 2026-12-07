// src/main.cpp on a PC: the speed control and the guards together, with a simulated clock (one frame every 22 ms),
// a simulated UGV (throttle -> speed, with a dead zone and a lag) and the display's readings (whole numbers, every
// 1.1 s). The situations that matter on the vehicle, a sweep over UGVs the gains must cope with, a random fuzz of the
// safety invariants, and the USB input (typed keys and speed_to_teensy.py's readings on one stream). From PID_Speed/:
//
//   g++ -std=c++17 -Wall -Wextra test_speed_pid.cpp -o /tmp/test_pid && /tmp/test_pid
//   and the full-speed build: the same with -DUGV_FULL_SPEED.   /tmp/test_pid -v: the closed-loop runs, second by second
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "src/main.cpp"

static int fails = 0;
static bool verbose = false;
#define CHECK(cond, ...)                                    \
  do {                                                      \
    if (!(cond)) {                                          \
      fails++;                                              \
      std::printf("  FAIL line %d: %s: ", __LINE__, #cond); \
      std::printf(__VA_ARGS__);                             \
      std::printf("\n");                                    \
    }                                                       \
  } while (0)

// The remote: gear 'R' / 'N' / 'D'; sticks in % (-100..100, 0 = stop / centre).
struct Sticks
{
  char gear = 'N';
  int throttle = 0, speed = 0, steer = 0, rotate = 0;
};

static uint16_t stick_raw(int pct) { return ugv::raw_from_us(1500 + pct * 5, ugv::kStick); }

static void to_raw(const Sticks & s, uint16_t raw[16])
{
  for (int i = 0; i < 16; i++) raw[i] = ugv::calib_for(i + 1).mid;
  raw[ugv::kChThrottle - 1] = stick_raw(s.throttle);
  raw[ugv::kChRotateSpeed - 1] = stick_raw(s.speed);
  raw[ugv::kChSteering - 1] = stick_raw(s.steer);
  raw[ugv::kChRotate - 1] = stick_raw(s.rotate);
  raw[ugv::kChGear - 1] = s.gear == 'D' ? 191 : s.gear == 'R' ? 1792 : 1004;
}

// The Teensy's send_frame() and the UGV, one frame at a time.
struct Sim
{
  safe::Guard guard;
  cruise::SpeedControl ctl;
  Sticks rc;
  bool radio = true;
  ugv::Fields out = ugv::failsafe();
  uint32_t now = 1000;
  // The UGV: steady speed = k * (throttle % - dead), reached with a lag of tau s; the display smooths it (disp_tau)
  // and shows it as a whole number every reading_ms, which speed_to_teensy.py passes on as "M".
  double v = 0, shown = 0, k = 0.2, dead = 3, tau = 0.8, disp_tau = 0.3;
  uint32_t reading_ms = 1110, next_reading = 1500;
  bool readings = true;
  cruise::Why last_off = cruise::kRemote;
  cruise::In seen{};          // what the speed control saw in the last frame,
  bool seen_fresh = false;    // ... whether its reading was fresh then,
  bool on_after = false;      // ... and whether it stayed on


  double thr() const { return ((int)out.throttle - (int)ugv::kCentre) / (double)safe::COUNTS_PER_PCT; }
  int reading() const { return (int)std::lround(shown); }

  void frame()
  {
    uint16_t raw[16];
    to_raw(rc, raw);
    const bool was_on = ctl.on();
    seen = cruise::inputs(raw, radio && guard.armed());
    seen_fresh = ctl.fresh(now);
    const int32_t cmd = ctl.frame(seen, now);
    on_after = ctl.on();
    if (was_on && !ctl.on()) last_off = ctl.why();
    out = guard.update(raw, radio, now, cmd);
    const bool moving = out.gear == ugv::kGearD || out.gear == ugv::kGearR;
    const double target = moving && thr() > dead ? k * (thr() - dead) : 0.0;
    v += (target - v) * 0.022 / tau;
    shown += (v - shown) * 0.022 / disp_tau;
    now += 22;
    if (now >= next_reading) {
      next_reading += reading_ms;
      if (readings) ctl.reading((float)reading(), now);
    }
  }

  void run(uint32_t ms)
  {
    for (const uint32_t end = now + ms; now < end;) frame();
  }

  // "p": PID mode.
  cruise::Why pid()
  {
    uint16_t raw[16];
    to_raw(rc, raw);
    return ctl.enter(cruise::inputs(raw, radio && guard.armed()), now);
  }

  // "p" if not in PID mode yet, then a typed speed.
  cruise::Why set(float kmh)
  {
    if (!ctl.on()) {
      const cruise::Why w = pid();
      if (w != cruise::kOn) return w;
    }
    return ctl.set_target(kmh);
  }

  // Arm (gear N, sticks at stop, 2 s), then gear D.
  void arm_and_drive()
  {
    rc = Sticks{};
    run(2200);
    rc.gear = 'D';
    run(200);
  }
};

static void test_pid_alone()
{
  std::printf("PID, alone\n");
  cruise::Pid pid;
  pid.g = {2.0f, 1.0f, 0.0f, 0.0f};
  float out = pid.step(5, 0, 0, 30);  // a new target: p only
  CHECK(std::fabs(out - 10) < 1e-4f && pid.t.i == 0, "out %g i %g", out, pid.t.i);
  out = pid.step(5, 0, 1, 30);  // a reading 1 s later: + ki * 5 * 1
  CHECK(std::fabs(out - 15) < 1e-4f, "out %g", out);
  pid.g.kff = 2;
  out = pid.step(5, 5, 1, 30);  // on target: ff 10 + i 5
  CHECK(std::fabs(out - 15) < 1e-4f && pid.t.p == 0, "out %g p %g", out, pid.t.p);
  // Pinned at the limit: the integral stops growing.
  pid.reset();
  pid.g = {2.0f, 1.0f, 0.0f, 0.0f};
  for (int i = 0; i < 50; i++) out = pid.step(20, 0, 1, 10);
  CHECK(out == 10 && pid.t.i <= 10, "out %g i %g", out, pid.t.i);
  const float i_then = pid.t.i;
  for (int i = 0; i < 50; i++) pid.step(20, 0, 1, 10);
  CHECK(pid.t.i == i_then, "integral grew while pinned: %g -> %g", i_then, pid.t.i);
  // Pinned at 0 (too fast): it does not go further negative either.
  pid.reset();
  for (int i = 0; i < 50; i++) out = pid.step(1, 10, 1, 10);
  CHECK(out == 0 && pid.t.i == 0, "out %g i %g", out, pid.t.i);
  // Derivative on the speed: a new target does not kick it.
  pid.reset();
  pid.g = {0.0f, 0.0f, 1.0f, 0.0f};
  pid.step(5, 2, 1, 30);
  pid.step(8, 2, 0, 30);
  CHECK(pid.t.d == 0, "d %g", pid.t.d);
  pid.step(8, 3, 1, 30);
  CHECK(std::fabs(pid.t.d + 1) < 1e-4f, "d %g (speed rose 1 km/h in 1 s)", pid.t.d);
}

static void test_target_changes()
{
  std::printf("target changes while it drives\n");
  Sim s;
  s.arm_and_drive();
  s.set(4);
  s.run(30000);
  CHECK(s.reading() == 4, "at 4: %d", s.reading());
  const float i4 = s.ctl.pid.t.i;
  s.set(2);  // lower: the integral scaled with it, the throttle drops at once
  CHECK(std::fabs(s.ctl.pid.t.i - i4 * 0.5f) < 1e-3f, "i %g -> %g", i4, s.ctl.pid.t.i);
  s.run(30000);
  CHECK(s.reading() == 2, "down to 2: %d", s.reading());
  const float i2 = s.ctl.pid.t.i;
  s.set(3);  // higher: the integral as it was, only p jumps
  CHECK(s.ctl.pid.t.i == i2, "i %g -> %g", i2, s.ctl.pid.t.i);
  s.run(30000);
  CHECK(s.reading() == 3, "up to 3: %d", s.reading());
}

static void test_when_it_may_drive()
{
  std::printf("when the speed control may drive\n");
  Sim s;
  s.run(1000);
  CHECK(s.ctl.set_target(2) == cruise::kNotPid, "a speed in remote mode");
  CHECK(s.set(2) == cruise::kNotArmed, "before arming");
  s.rc = Sticks{};
  s.run(2200);
  CHECK(s.guard.armed(), "armed");
  CHECK(s.set(2) == cruise::kNoGear, "in N");
  s.rc.gear = 'D';
  s.rc.throttle = 50;
  s.run(200);
  CHECK(s.set(2) == cruise::kStick, "throttle stick up");
  s.rc.throttle = 0;
  s.rc.speed = 30;
  s.run(200);
  CHECK(s.set(2) == cruise::kStick, "rotation speed stick up");
  s.rc.speed = 2;  // inside the stop band: counts as stop
  s.run(200);
  s.readings = false;
  s.run(3000);
  CHECK(s.set(2) == cruise::kNoReading, "no reading for 3 s");
  s.readings = true;
  s.run(1200);
  CHECK(s.pid() == cruise::kOn && s.ctl.on() && s.ctl.target() == 0, "p: in D, sticks at stop, readings coming");
  CHECK(s.set(-1) == cruise::kBad && s.set(NAN) == cruise::kBad && s.set(INFINITY) == cruise::kBad, "not a speed");
  CHECK(s.ctl.on() && s.ctl.target() == 0, "still PID mode, target 0");
  s.run(3000);
  CHECK(s.ctl.on() && s.thr() == 0, "PID mode, target 0: throttle %g", s.thr());
  CHECK(s.set(2) == cruise::kOn && s.ctl.target() == 2, "a speed");
  CHECK(s.set(150) == cruise::kOn && s.ctl.target() == 150, "no top speed");
  CHECK(s.set(2) == cruise::kOn, "back to 2");
  CHECK(s.ctl.reading(-1, s.now) == false && s.ctl.reading(999, s.now) == false, "bad readings refused");
  CHECK(s.ctl.on() && s.ctl.speed() >= 0 && s.ctl.speed() <= 2, "a bad reading changes nothing");
  // R works the same; the target is a speed, the gear switch the direction.
  Sim r;
  r.arm_and_drive();
  r.rc.gear = 'R';
  r.run(200);
  CHECK(r.set(1) == cruise::kOn, "in R");
}

static void test_ends()
{
  std::printf("what ends it\n");
  const double lim = safe::SPEED_LIMIT_PCT;
  {  // The throttle stick: the remote has the throttle at once, the PID's throttle ramps to the stick's.
    Sim s;
    s.arm_and_drive();
    CHECK(s.set(3) == cruise::kOn, "on");
    s.run(8000);
    CHECK(s.thr() > 0, "throttle %g", s.thr());
    s.rc.throttle = 50;
    s.run(22);
    CHECK(!s.ctl.on() && s.last_off == cruise::kStick && s.ctl.target() == 0, "off: %s", cruise::text(s.last_off));
    s.run(3000);
    CHECK(std::fabs(s.thr() - lim * 0.5) < 0.6, "throttle %g, the stick's %g", s.thr(), lim * 0.5);
    s.rc.throttle = 0;
    s.run(3000);
    CHECK(!s.ctl.on() && s.thr() == 0, "stays off with the stick back at stop: throttle %g", s.thr());
  }
  {  // The gear switch: speed cut at once, and off.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    s.rc.gear = 'N';
    s.run(22);
    CHECK(!s.ctl.on() && s.last_off == cruise::kGearChanged, "off: %s", cruise::text(s.last_off));
    CHECK(s.thr() == 0, "throttle cut at once: %g", s.thr());
    s.rc.gear = 'D';
    s.run(3000);
    CHECK(!s.ctl.on() && s.thr() == 0, "back in D: still off, throttle %g", s.thr());
  }
  {  // D -> R straight: the same.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    s.rc.gear = 'R';
    s.run(22);
    CHECK(!s.ctl.on() && s.thr() == 0 && s.last_off == cruise::kGearChanged, "D -> R: throttle %g", s.thr());
  }
  {  // Readings stop (speed_to_teensy.py quit, adapter unplugged): off within the timeout, the UGV rolls to a stop.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    const double thr_before = s.thr();
    s.readings = false;
    const uint32_t t0 = s.now;
    while (s.ctl.on() && s.now - t0 < 10000) s.run(22);
    const uint32_t took = s.now - t0;
    CHECK(s.last_off == cruise::kNoReading && took <= cruise::READING_TIMEOUT_MS + 22,
          "off after %u ms: %s", (unsigned)took, cruise::text(s.last_off));
    s.run(2000);
    CHECK(s.thr() == 0, "throttle %g -> %g", thr_before, s.thr());
  }
  {  // Radio lost: the radio-lost frame at once, disarmed, and the target gone when the radio comes back.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    s.radio = false;
    s.run(22);
    CHECK(s.out.link == ugv::kLinkLost && s.out.throttle == ugv::kCentre && s.out.gear == 0x00, "radio-lost frame");
    s.run(22);
    CHECK(!s.ctl.on() && s.last_off == cruise::kNotArmed, "off: %s", cruise::text(s.last_off));
    s.radio = true;
    s.run(5000);
    CHECK(!s.ctl.on() && !s.guard.armed() && s.thr() == 0, "radio back: disarmed, off");
  }
  {  // "S": disarmed and off.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    s.ctl.cancel(cruise::kStopped);
    s.guard.stop();
    s.run(22);
    CHECK(!s.ctl.on() && s.out.throttle == ugv::kCentre && s.out.link == ugv::kLinkLost, "S");
  }
  {  // 0: still PID mode, the throttle to stop; then r: remote mode, the stick's throttle again.
    Sim s;
    s.arm_and_drive();
    s.set(3);
    s.run(8000);
    CHECK(s.set(0) == cruise::kOn && s.ctl.on(), "0");
    s.run(3000);
    CHECK(s.thr() == 0 && s.guard.armed() && s.ctl.on(), "throttle %g, armed, PID mode", s.thr());
    s.ctl.cancel(cruise::kAskedR);
    s.rc.throttle = 50;
    s.run(3000);
    CHECK(!s.ctl.on() && std::fabs(s.thr() - lim * 0.5) < 0.6, "r: the stick's throttle %g", s.thr());
  }
}

static void test_limits()
{
  std::printf("no cap on the PID: 0..100 %%; L is for the stick only\n");
  Sim s;
  s.k = 0.1;  // slow: a target of 20 needs 203 %%, it can never be reached
  s.arm_and_drive();
  s.set(20);
  double most = 0;
  for (int i = 0; i < 3000; i++) {
    s.run(22);
    most = std::fmax(most, s.thr());
  }
  CHECK(most >= 99.9 && most <= 100 + 1e-9, "throttle at most %g: should reach 100, never above", most);
  CHECK(s.guard.limit() == 100 || most > s.guard.limit(), "above the stick's limit %d", s.guard.limit());
  CHECK(s.ctl.pid.t.out <= 100 && s.ctl.pid.t.i <= 100, "out %g i %g", s.ctl.pid.t.out, s.ctl.pid.t.i);
  // After all that time pinned at 100 %, a target below the speed: the throttle comes off at once.
  s.set(0.1f);
  CHECK(s.ctl.pid.t.out < 1, "lower target: out %g", s.ctl.pid.t.out);
  s.run(3000);
  CHECK(s.ctl.pid.t.out < 1, "and stays down: out %g", s.ctl.pid.t.out);
  // L changes nothing for the PID; once the remote has the throttle again, L holds for the stick.
  s.set(20);
  s.run(15000);
  s.guard.set_limit(5);
  s.run(3000);
  CHECK(s.ctl.on() && s.thr() > 50, "L 5: the PID still drives, throttle %g", s.thr());
  s.rc.throttle = 100;
  s.run(5000);
  CHECK(!s.ctl.on() && s.thr() <= 5 + 1e-9, "the stick, full: throttle %g, L 5", s.thr());
}

// Target `target` on UGV `s` for `secs`: reached? held? Returns the worst overshoot (readings above the target).
static void closed_loop(const char * what, Sim s, float target, int secs, bool show)
{
  s.arm_and_drive();
  CHECK(s.set(target) == cruise::kOn, "%s: on", what);
  int top = 0, reached = -1, last_off_by = 0, n = 0;
  double err_sum = 0;
  for (int t = 0; t < secs; t++) {
    s.run(1000);
    top = std::max(top, s.reading());
    if (reached < 0 && s.reading() >= target) reached = t + 1;
    if (t >= secs - 15) {  // the last 15 s: settled?
      last_off_by = std::max(last_off_by, std::abs(s.reading() - (int)std::lround(target)));
      err_sum += std::fabs(s.v - target);
      n++;
    }
    if (show)
      std::printf("    %3d s  reading %2d  speed %5.2f  throttle %5.1f%%  out %5.1f = p %5.1f + i %5.1f\n", t + 1,
                  s.reading(), s.v, s.thr(), s.ctl.pid.t.out, s.ctl.pid.t.p, s.ctl.pid.t.i);
  }
  std::printf("  %-42s reached in %3d s, top reading %d, last 15 s: off by <= %d, mean |error| %.2f km/h\n", what,
              reached, top, last_off_by, err_sum / n);
  CHECK(reached > 0, "%s: never reached %g", what, target);
  CHECK(last_off_by <= 1, "%s: not settled, off by %d", what, last_off_by);
  CHECK(top <= target + 2, "%s: overshoot to %d", what, top);
  CHECK(err_sum / n < 0.8, "%s: mean error %.2f", what, err_sum / n);
}

static void test_closed_loop()
{
  std::printf("closed loop, default gains kp %g ki %g kd %g kff %g, ramp up %d %%/s: UGVs the gains must cope with\n",
              cruise::KP, cruise::KI, cruise::KD, cruise::KFF, safe::RAMP_PCT_PER_S);
  const struct
  {
    double k, dead, tau;
    float target;
  } ugvs[] = {
      {0.2, 3, 0.8, 3},   // the middle guess
      {0.1, 5, 1.5, 2},   // sluggish, big dead zone: 2 km/h needs 25 %
      {0.4, 0, 0.3, 3},   // twitchy: 1 % of throttle is 0.4 km/h
      {0.4, 5, 1.5, 4},   // twitchy and slow
      {0.15, 2, 0.5, 2},  // a low target
      {0.6, 0, 0.2, 4},   // very twitchy: full throttle would be 60 km/h
      {0.2, 3, 3.0, 3},   // a slow display (or a heavy UGV): 3 s lag
  };
  for (const auto & u : ugvs) {
    Sim s;
    s.k = u.k;
    s.dead = u.dead;
    s.tau = u.tau;
    char what[96];
    std::snprintf(what, sizeof what, "k %.2f km/h/%%, dead %.0f %%, lag %.1f s, target %.0f", u.k, u.dead, u.tau,
                  (double)u.target);
    closed_loop(what, s, u.target, 60, verbose);
  }
}

// Random sticks, gear, radio, readings and targets; after every frame, the safety invariants.
static void test_fuzz()
{
  std::printf("fuzz\n");
  std::mt19937 rng(7);
  auto pick = [&](int n) { return (int)(rng() % (uint32_t)n); };
  int violations = 0, on_frames = 0;
  for (int run = 0; run < 200; run++) {
    Sim s;
    s.arm_and_drive();
    double prev_thr = 0;
    for (int i = 0; i < 3000; i++) {
      switch (pick(400)) {
        case 0: s.rc.gear = "RND"[pick(3)]; break;
        case 1: s.rc.throttle = pick(3) ? 0 : pick(201) - 100; break;
        case 2: s.rc.speed = pick(3) ? 0 : pick(201) - 100; break;
        case 3: s.radio = pick(5) != 0; break;
        case 4: s.readings = pick(4) != 0; break;
        case 5: case 6: case 7: s.set((float)pick(80) / 4.0f - 2.0f); break;
        case 11: s.ctl.cancel(cruise::kAskedR); break;
        case 8: s.guard.set_limit(1 + pick(safe::SPEED_LIMIT_MAX_PCT)); break;
        case 9: s.ctl.cancel(cruise::kStopped); s.guard.stop(); break;
        case 10: s.rc = Sticks{}; break;
        default: break;
      }
      s.run(22);
      const cruise::In & in = s.seen;
      bool bad = false;
      // Never above 100 %; above L only in PID mode, or falling to L at the fall rate (the PID just ended, L lowered).
      if (s.thr() > 100 + 1e-9) bad = true;
      if (!s.on_after && s.thr() > s.guard.limit() + 1e-9 && s.thr() >= prev_thr) bad = true;
      prev_thr = s.thr();
      if (!s.radio && (s.out.link != ugv::kLinkLost || s.out.throttle != ugv::kCentre)) bad = true;
      if (!s.guard.armed() && s.out.throttle != ugv::kCentre) bad = true;                 // disarmed: no throttle
      if (s.on_after) {  // it drove this frame: everything it needs held
        on_frames++;
        if (!in.armed || (in.gear != ugv::kGearD && in.gear != ugv::kGearR) || !in.sticks_at_stop || !s.seen_fresh)
          bad = true;
      }
      if (bad) {
        violations++;
        if (violations <= 5)
          std::printf("  run %d frame %d: thr %g lim %d radio %d armed %d on %d gear %c sticks %d/%d age %u\n", run,
                      i, s.thr(), s.guard.limit(), s.radio, s.guard.armed(), s.ctl.on(), s.rc.gear, s.rc.throttle,
                      s.rc.speed, (unsigned)s.ctl.age_ms(s.now));

      }
    }
  }
  std::printf("  %d frames with the speed control on\n", on_frames);
  CHECK(violations == 0, "%d frames broke an invariant", violations);
  CHECK(on_frames > 10000, "the fuzz hardly ever had it on: %d", on_frames);
}

static void test_console()
{
  std::printf("USB input: typed keys and readings on one stream\n");
  console::LineIn in;
  std::string typed, link, shown;
  auto feed = [&](const char * bytes, size_t n) {
    for (size_t i = 0; i < n; i++) {
      switch (in.feed(bytes[i])) {
        case console::LineIn::kKey: shown += bytes[i]; break;
        case console::LineIn::kErase: shown.pop_back(); break;
        case console::LineIn::kTyped: typed += std::string(in.line()) + "|"; shown.clear(); break;
        case console::LineIn::kLink: link += std::string(in.link()) + "|"; break;
        default: break;
      }
    }
  };
  const char a[] = "5\x02M 3\n\r\n";  // a reading between the key and Enter (CR LF)
  feed(a, sizeof a - 1);
  CHECK(typed == "5|" && link == "M 3|", "typed '%s' link '%s'", typed.c_str(), link.c_str());
  typed.clear(), link.clear();
  const char b[] = "1\x7f" "12\x1b[A\x1b[1;5C\x02M 4\n.5\r\n";  // backspace, arrow keys skipped, a reading inside
  feed(b, sizeof b - 1);
  CHECK(typed == "12.5|" && link == "M 4|", "typed '%s' link '%s'", typed.c_str(), link.c_str());
  CHECK(in.typing() == 0 && shown.empty(), "nothing left half-typed");
  typed.clear(), link.clear();
  feed("\r\n\n", 3);
  CHECK(typed.empty(), "empty lines: nothing");
  feed("p", 1);
  CHECK(in.typing() == 1 && std::string(in.keys(), in.typing()) == "p", "half-typed 'p'");
  feed("\x02M 0\n\x02M 1\n", 10);
  CHECK(in.typing() == 1 && link == "M 0|M 1|", "readings leave the half-typed line alone: '%s'", link.c_str());
  std::string longline(100, '9');
  feed(longline.c_str(), longline.size());
  feed("\n", 1);
  CHECK(typed == "p" + std::string(62, '9') + "|", "a long line: cut at %d", (int)console::LINE_MAX);
}

int main(int argc, char ** argv)
{
  verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;
#ifdef UGV_FULL_SPEED
  std::printf("FULL SPEED build\n");
#else
  std::printf("SAFE build\n");
#endif
  test_pid_alone();
  test_when_it_may_drive();
  test_target_changes();
  test_ends();
  test_limits();
  test_closed_loop();
  test_fuzz();
  test_console();
  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
