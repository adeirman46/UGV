// pid_teensy.cpp (the copy next to this test) on a PC: manual mode, PID mode against a simulated UGV, gear changes,
// mode changes, the stops, the USB input, then a random fuzz of the safety invariants. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/pid_teensy/test_pid_teensy.cpp -o /tmp/test_pid && /tmp/test_pid
//
// The simulated UGV is made up (no throttle -> speed data from the vehicle yet): steady speed GAIN km/h per % of
// throttle above a DEAD % deadband, first-order lag TAU s; the display shows it rounded, one reading every 1.1 s.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

#include "pid_teensy.cpp"

using namespace pidt;

static int fails = 0;
#define CHECK(cond, ...)                                    \
  do {                                                      \
    if (!(cond)) {                                          \
      fails++;                                              \
      std::printf("  FAIL line %d: %s: ", __LINE__, #cond); \
      std::printf(__VA_ARGS__);                             \
      std::printf("\n");                                    \
    }                                                       \
  } while (0)

static uint16_t thr_of(const uint8_t * f) { return (uint16_t)(f[8] << 8 | f[9]); }
static uint16_t steer_of(const uint8_t * f) { return (uint16_t)(f[6] << 8 | f[7]); }
static float pct(int32_t counts) { return counts / (float)kPerPct; }

struct Sim
{
  Drive d;
  uint32_t now = 1000;
  bool usb = true;
  uint8_t f[kFrameLen] = {};
  // The UGV
  float gain = 0.2f, dead = 5.0f, tau = 1.5f;
  float v = 0.0f;  // its true speed, km/h (a magnitude, as the display)
  bool readings = true;
  uint32_t read_period = 1100, next_read = 0;
  float max_v = 0.0f;

  void frame()
  {
    d.frame(d.step(usb, now), f);
    float thr = 0.0f;
    if (f[12] == kLinkOk && (f[10] == kGearD || f[10] == kGearR)) thr = pct(thr_of(f) - kCentre);
    const float steady = thr > dead ? gain * (thr - dead) : 0.0f;
    v += (steady - v) * 0.022f / tau;
    if (v > max_v) max_v = v;
    if (readings && (int32_t)(now - next_read) >= 0) {
      d.reading(std::round(v), now);
      next_read = now + read_period;
    }
    now += 22;
  }
  void run(uint32_t ms)
  {
    for (uint32_t t = 0; t < ms; t += 22) frame();
  }
  void key(char c) { d.key(c, now); }
  void keys(const char * s)
  {
    for (; *s; s++) key(*s);
  }
  bool speed(float kmh) { return d.set_speed(kmh, now); }  // PID mode: typed + Enter
};

static void test_power_up()
{
  std::printf("power-up: manual, gear N, W refused until F / B\n");
  Sim s;
  s.run(500);
  CHECK(s.d.mode == kManual && s.d.gear == kGearN && s.f[10] == kGearN && s.f[12] == kLinkOk, "mode %d gear %02X",
        s.d.mode, s.f[10]);
  CHECK(thr_of(s.f) == kCentre, "throttle %u", thr_of(s.f));
  s.key('w');
  CHECK(s.d.manual_pct == 0 && s.d.event == kNeedGear, "manual %d event %d", s.d.manual_pct, s.d.event);
  CHECK(!s.speed(5) && s.d.event == kNotPid, "a speed taken in manual mode");
}

static void test_manual()
{
  std::printf("manual: F, W x5 = 10 %%, ramps up, S, cap, SPACE; no speed reading needed\n");
  Sim s;
  s.readings = false;
  s.key('f');
  s.run(1000);
  CHECK(s.d.gear == kGearD, "gear %c", gear_letter(s.d.gear));
  s.keys("wwwww");
  CHECK(s.d.manual_pct == 10, "manual %d", s.d.manual_pct);
  s.run(100);
  CHECK(s.d.out > 0 && s.d.out < 10 * kPerPct, "out %d: no ramp?", s.d.out);
  s.run(1000);
  CHECK(s.d.out == 10 * kPerPct, "out %d", s.d.out);
  s.key('s');
  s.run(200);
  CHECK(s.d.manual_pct == 8 && s.d.out == 8 * kPerPct, "manual %d out %d", s.d.manual_pct, s.d.out);
  for (int i = 0; i < 40; i++) s.key('w');
  CHECK(s.d.manual_pct == MANUAL_MAX_PCT, "manual %d", s.d.manual_pct);
  s.run(3000);
  CHECK(s.d.out == MANUAL_MAX_PCT * kPerPct, "out %d", s.d.out);
  s.key(' ');
  s.run(600);
  CHECK(s.d.manual_pct == 0 && s.d.out == 0, "manual %d out %d", s.d.manual_pct, s.d.out);
  // B: backward, by hand
  s.key('b');
  s.run(1000);
  s.keys("www");
  s.run(1000);
  CHECK(s.f[10] == kGearR && thr_of(s.f) == kCentre + 6 * kPerPct, "gear %02X throttle %u", s.f[10], thr_of(s.f));
}

static void test_pid_needs_speed()
{
  std::printf("PID without a speed reading: refused\n");
  Sim s;
  s.readings = false;
  s.keys("fp");
  s.run(1000);
  CHECK(!s.speed(5) && s.d.event == kNoSpeed && s.d.target == 0, "target %g event %d", s.d.target, s.d.event);
  CHECK(s.speed(0), "0 refused");
}

static float settle(Sim & s, float target, uint32_t ms, int * reached_ms, float * worst_late)
{
  *reached_ms = -1;
  *worst_late = 0.0f;
  s.max_v = s.v;
  for (uint32_t t = 0; t < ms; t += 22) {
    s.frame();
    CHECK(thr_of(s.f) <= kCentre + (int32_t)(OUT_MAX_PCT * kPerPct), "throttle %u", thr_of(s.f));
    if (*reached_ms < 0 && std::fabs(s.v - target) < 0.5f) *reached_ms = t;
    if (t > ms - 30000) *worst_late = std::fmax(*worst_late, std::fabs(s.v - target));
  }
  return s.max_v;
}

static void test_cruise(float gain, float tau, int target)
{
  std::printf("PID to %d km/h, UGV %.2f km/h per %%, lag %.1f s\n", target, gain, tau);
  Sim s;
  s.gain = gain;
  s.tau = tau;
  s.keys("fp");
  s.run(1500);
  CHECK(s.speed((float)target), "refused: event %d", s.d.event);
  int reached;
  float late;
  const float peak = settle(s, (float)target, 90000, &reached, &late);
  std::printf("  reached in %.1f s, peak %.2f km/h, last 30 s within %.2f km/h, throttle %.0f%%\n", reached / 1000.0,
              peak, late, pct(s.d.out));
  CHECK(reached >= 0 && reached < 40000, "reached at %d ms", reached);
  CHECK(late < 1.0f, "settled within %.2f", late);
  CHECK(peak < target * 1.6f + 1.0f, "peak %.2f", peak);
}

static void test_5_10_0()
{
  std::printf("p, then 5, 10, 0 (as typed)\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  int reached;
  float late;
  CHECK(s.speed(5), "5 refused");
  settle(s, 5, 60000, &reached, &late);
  std::printf("  5: reached in %.1f s, then within %.2f\n", reached / 1000.0, late);
  CHECK(late < 1.0f, "5: within %.2f", late);
  CHECK(s.speed(10), "10 refused");
  settle(s, 10, 60000, &reached, &late);
  std::printf("  10: reached in %.1f s, then within %.2f\n", reached / 1000.0, late);
  CHECK(late < 1.0f, "10: within %.2f", late);
  CHECK(s.speed(0), "0 refused");
  CHECK(s.d.mode == kPid && s.d.target == 0, "mode %d target %g", s.d.mode, s.d.target);
  s.run(2000);
  CHECK(s.d.out == 0, "out %d after 0", s.d.out);
  s.run(15000);
  CHECK(s.v < 0.1f, "speed %.2f after 0", s.v);
  // W / S nudge it
  s.key('w');
  s.key('w');
  CHECK(s.d.target == 2, "target %g", s.d.target);
  s.key('s');
  CHECK(s.d.target == 1, "target %g", s.d.target);
}

static void test_mode_changes()
{
  std::printf("m <-> p while moving: the throttle carries on, no jerk\n");
  Sim s;
  s.key('f');
  s.run(1000);
  for (int i = 0; i < 10; i++) s.key('w');  // 20 %
  s.run(30000);
  const float v0 = s.v;
  s.key('p');
  CHECK(s.d.mode == kPid && !s.d.pid_set, "mode %d set %d", s.d.mode, s.d.pid_set);
  s.run(5000);
  CHECK(s.d.out == 20 * kPerPct, "out %d: not held at 20 %%", s.d.out);
  s.key('w');  // W before a speed is typed: refused
  CHECK(s.d.event == kNeedTarget && !s.d.pid_set, "event %d", s.d.event);
  CHECK(s.speed(std::round(v0)), "refused");
  int32_t lo = s.d.out, hi = s.d.out;
  for (int t = 0; t < 3000; t += 22) {
    s.frame();
    lo = std::min(lo, s.d.out);
    hi = std::max(hi, s.d.out);
  }
  std::printf("  p at %.1f km/h, 20 %%: first 3 s of PID: throttle %.1f..%.1f %%\n", v0, pct(lo), pct(hi));
  CHECK(lo >= 15 * kPerPct && hi <= 25 * kPerPct, "throttle %.1f..%.1f %%", pct(lo), pct(hi));
  s.run(20000);
  const int32_t at = s.d.out;
  s.key('m');
  CHECK(s.d.mode == kManual && s.d.manual_pct == (int)((at + kPerPct / 2) / kPerPct), "manual %d from %d",
        s.d.manual_pct, at);
  s.run(2000);
  CHECK(std::abs(s.d.out - at) <= kPerPct / 2, "out %d -> %d", at, s.d.out);
  // From a PID throttle above the manual cap: down to the cap.
  Sim h;
  h.gain = 0.05f;
  h.keys("fp");
  h.run(1500);
  h.speed(3);
  h.run(60000);
  CHECK(h.d.out > MANUAL_MAX_PCT * kPerPct, "out %.1f %%: test needs it above the cap", pct(h.d.out));
  h.key('m');
  h.run(2000);
  CHECK(h.d.manual_pct == MANUAL_MAX_PCT && h.d.out == MANUAL_MAX_PCT * kPerPct, "manual %d out %d", h.d.manual_pct,
        h.d.out);
}

static void test_stop_and_reverse()
{
  std::printf("PID: SPACE stops; B while moving: stop, wait for 0 km/h, then gear R\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  s.speed(4);
  s.run(40000);
  CHECK(s.v > 2.5f, "speed %.2f", s.v);
  s.key(' ');
  CHECK(s.d.target == 0 && s.d.mode == kPid, "target %g", s.d.target);
  const int32_t from = s.d.out;
  s.run((uint32_t)(from * 1000 / (FALL_PCT_PER_S * kPerPct)) + 100);
  CHECK(s.d.out == 0, "out %d (from %d)", s.d.out, from);

  s.speed(4);
  s.run(40000);
  CHECK(s.v > 2.5f, "speed %.2f", s.v);
  s.key('B');
  CHECK(s.d.target == 0 && s.d.dir == -1, "target %g dir %d", s.d.target, s.d.dir);
  uint8_t prev_gear = s.f[10];
  uint16_t prev_thr = thr_of(s.f);
  bool changed = false;
  for (int t = 0; t < 30000 && !changed; t += 22) {
    s.frame();
    if (s.f[10] != prev_gear) {
      changed = true;
      CHECK(s.f[10] == kGearR, "gear %02X", s.f[10]);
      CHECK(prev_thr == kCentre && thr_of(s.f) == kCentre, "throttle %u -> %u at the change", prev_thr, thr_of(s.f));
      CHECK(s.d.speed == 0.0f, "last reading %.1f at the change", s.d.speed);
      std::printf("  gear R after %.1f s, the UGV at %.2f km/h\n", t / 1000.0, s.v);
    }
    prev_gear = s.f[10];
    prev_thr = thr_of(s.f);
  }
  CHECK(changed, "gear never changed");
  CHECK(s.speed(2), "refused");
  s.run(20000);
  CHECK(s.f[10] == kGearR && thr_of(s.f) > kCentre && s.v > 1.0f, "gear %02X throttle %u speed %.2f", s.f[10],
        thr_of(s.f), s.v);
  s.key('f');
  CHECK(s.d.target == 0, "target %g", s.d.target);
  s.run(15000);
  CHECK(s.d.gear == kGearD, "gear %c", gear_letter(s.d.gear));
}

static void test_typed_while_waiting()
{
  std::printf("a speed typed while the gear waits: it goes once the gear is in\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  s.speed(3);
  s.run(30000);
  s.key('b');  // moving forward: the gear waits for the stop
  CHECK(s.speed(2) && s.d.gear == kGearD && s.d.target == 2, "gear %c target %g", gear_letter(s.d.gear), s.d.target);
  s.run(1000);
  CHECK(s.d.gear == kGearD && s.d.out < 20 * kPerPct, "gear %c out %d: no stop first?", gear_letter(s.d.gear), s.d.out);
  s.run(30000);
  CHECK(s.d.gear == kGearR && s.v > 1.0f, "gear %c speed %.2f", gear_letter(s.d.gear), s.v);
}

static void test_timeouts()
{
  std::printf("PID: readings stop: throttle held, target kept, resumes; forwarder quits: the same; 0 stops; manual: no effect\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  s.speed(3);
  s.run(30000);
  s.readings = false;
  const uint32_t last = s.d.read_ms;
  uint32_t paused_at = 0;
  int32_t lo = s.d.out, hi = s.d.out;
  for (int t = 0; t < 60000; t += 22) {  // a minute without readings
    s.frame();
    if (!paused_at && s.d.paused) {
      paused_at = s.now - 22;
      CHECK(s.d.event == kPaused, "event %d", s.d.event);
      s.d.event = kNone;
    }
    if (paused_at) {
      lo = std::min(lo, s.d.out);
      hi = std::max(hi, s.d.out);
    }
  }
  CHECK(paused_at && paused_at - last >= READING_TIMEOUT_MS && paused_at - last < READING_TIMEOUT_MS + 50,
        "paused %u ms after the last reading", paused_at - last);
  CHECK(s.d.target == 3 && s.d.pid_set && s.d.mode == kPid, "target %g after a minute without readings", s.d.target);
  CHECK(lo == hi && lo > 0, "throttle not held: %.1f..%.1f %%", pct(lo), pct(hi));
  std::printf("  a minute without readings: target %g, throttle held at %.1f %%\n", s.d.target, pct(lo));
  CHECK(!s.speed(5) && s.d.event == kNoSpeed && s.d.target == 3, "a new speed taken without readings: %g", s.d.target);
  s.d.event = kNone;
  s.readings = true;
  s.next_read = s.now;
  s.frame();
  CHECK(!s.d.paused && s.d.event == kResumed, "paused %d event %d", s.d.paused, s.d.event);
  int reached;
  float late;
  settle(s, 3, 60000, &reached, &late);
  CHECK(late < 1.0f, "after resuming: within %.2f", late);
  // Paused, then 0: stops.
  s.readings = false;
  s.run(5000);
  CHECK(s.d.paused, "not paused");
  CHECK(s.speed(0) && s.d.target == 0 && !s.d.pid_driving(), "0 refused while paused");
  s.run(2000);
  CHECK(s.d.out == 0 && !s.d.paused, "out %d paused %d after 0", s.d.out, s.d.paused);
  // Paused, then SPACE: stops.
  Sim sp;
  sp.keys("fp");
  sp.run(1500);
  sp.speed(3);
  sp.run(20000);
  sp.readings = false;
  sp.run(5000);
  sp.key(' ');
  sp.run(2000);
  CHECK(sp.d.out == 0 && sp.d.target == 0, "out %d target %g after SPACE", sp.d.out, sp.d.target);

  // A 3.3 s gap (seen in the logs): not even a pause.
  Sim g;
  g.keys("fp");
  g.run(1500);
  g.speed(3);
  g.run(20000);
  g.readings = false;
  g.run(3300);
  CHECK(!g.d.paused, "paused after a 3.3 s gap");
  g.readings = true;
  g.next_read = g.now;
  g.run(2000);
  CHECK(g.d.target == 3, "target %g after a 3.3 s gap", g.d.target);

  // The forwarder quits: paused at once, target kept; started again: resumes.
  Sim q;
  q.keys("fp");
  q.run(1500);
  q.speed(3);
  q.run(20000);
  const int32_t at = q.d.out;
  q.d.lost();
  CHECK(q.d.target == 3 && q.d.paused && q.d.event == kSpeedQuit, "target %g paused %d event %d", q.d.target,
        q.d.paused, q.d.event);
  q.readings = false;
  q.run(10000);
  CHECK(q.d.out == at, "throttle %d, was %d", q.d.out, at);
  q.readings = true;
  q.next_read = q.now;
  q.run(30000);
  CHECK(!q.d.paused && std::fabs(q.v - 3) < 1.0f, "paused %d speed %.2f", q.d.paused, q.v);

  // Manual mode does not care.
  Sim m;
  m.key('f');
  m.run(1000);
  m.keys("wwww");
  m.run(5000);
  m.readings = false;
  m.d.lost();
  m.run(10000);
  CHECK(m.d.out == 8 * kPerPct && !m.d.paused, "manual out %d without readings", m.d.out);
}

// The bug of 2026-12-07: two programs on the RS485 adapter, about one reading in three lost, gaps up to 5.6 s. The
// target must hold all the way, and the speed stay near it.
static void test_lossy_readings()
{
  std::printf("PID with two of three readings lost (two readers on the adapter): target holds\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  s.speed(5);
  std::mt19937 rng(7);
  int pauses = 0;
  bool was = false;
  float worst = 0.0f;
  for (int t = 0; t < 300000; t += 22) {
    s.readings = (rng() % 3) == 0;  // each 1.1 s reading: through one time in three
    s.frame();
    if (s.d.paused && !was) pauses++;
    was = s.d.paused;
    if (t > 60000) worst = std::fmax(worst, std::fabs(s.v - 5));
  }
  std::printf("  5 min: %d pauses, target %g, speed within %.2f km/h after the first minute\n", pauses, s.d.target,
              worst);
  CHECK(s.d.target == 5 && s.d.mode == kPid, "target %g", s.d.target);
  CHECK(worst < 1.5f, "speed off by %.2f", worst);
}

static void test_usb_lost()
{
  std::printf("monitor closed while moving: radio-lost frame at once; back: manual, gear N\n");
  Sim s;
  s.keys("fp");
  s.run(1500);
  s.speed(3);
  s.run(20000);
  s.usb = false;
  s.frame();
  CHECK(s.f[12] == kLinkLost && s.f[10] == 0x00 && thr_of(s.f) == kCentre && steer_of(s.f) == kCentre,
        "link %02X gear %02X throttle %u", s.f[12], s.f[10], thr_of(s.f));
  s.usb = true;
  s.frame();
  CHECK(s.d.mode == kManual && s.d.dir == 0 && s.d.gear == kGearN && s.d.target == 0 && s.d.out == 0 &&
            s.d.manual_pct == 0,
        "mode %d dir %d gear %c target %g out %d", s.d.mode, s.d.dir, gear_letter(s.d.gear), s.d.target, s.d.out);
}

static void test_steering()
{
  std::printf("A held: left; let go: straight (both modes)\n");
  for (char mode : {'m', 'p'}) {
    Sim s;
    s.key(mode);
    s.key('f');
    s.run(1000);
    s.key('a');
    s.run(600);
    CHECK(steer_of(s.f) == kCentre - STEER_PCT * kPerPct, "%c: steer %u", mode, steer_of(s.f));
    s.run(FIRST_HOLD_MS + STEER_MS);
    CHECK(steer_of(s.f) == kCentre, "%c: steer %u", mode, steer_of(s.f));
    s.key('D');
    s.run(600);
    CHECK(steer_of(s.f) == kCentre + STEER_PCT * kPerPct, "%c: steer %u", mode, steer_of(s.f));
    s.key(' ');
    s.run(STEER_MS + 50);
    CHECK(steer_of(s.f) == kCentre, "%c: steer %u", mode, steer_of(s.f));
  }
}

static void test_input()
{
  std::printf("USB input: keys, arrow keys skipped, readings kept apart, typed speeds\n");
  Input in;
  std::string keys, msgs;
  auto feed = [&](const char * s, size_t n) {
    for (size_t i = 0; i < n; i++) {
      const Input::Got g = in.feed(s[i]);
      if (g == Input::kKey) keys += in.key();
      if (g == Input::kMsg) msgs += std::string(in.msg()) + "|";
    }
  };
  const char a[] = "w\x1b[D\x1b[A" "a\x1bOF" "d\x1b" "s";  // arrows and End: nothing; a lone Esc: the next key counts
  feed(a, sizeof a - 1);
  CHECK(keys == "wads", "keys '%s'", keys.c_str());
  keys.clear();
  const char b[] = "1\x02M 12\n0\x02Q\n\r\n\x02M 3.5\n";
  feed(b, sizeof b - 1);
  CHECK(keys == "10\r\n", "keys '%s'", keys.c_str());
  CHECK(msgs == "M 12|Q|M 3.5|", "msgs '%s'", msgs.c_str());
  msgs.clear();
  std::string longmsg = "\x02M " + std::string(40, '1') + "\n";
  feed(longmsg.data(), longmsg.size());
  CHECK(msgs.empty(), "an over-long message went through: '%s'", msgs.c_str());

  float v = -1;
  CHECK(parse_reading("M 12", v) && v == 12.0f, "M 12 -> %g", v);
  CHECK(parse_reading("M 3.5 ", v) && v == 3.5f, "M 3.5 -> %g", v);
  CHECK(!parse_reading("M x", v), "M x");
  CHECK(!parse_reading("M 3 junk", v), "M 3 junk");
  CHECK(!parse_reading("M", v), "M");
  CHECK(!parse_reading("Q", v), "Q");
  Drive d;
  CHECK(!d.reading(-1.0f, 0) && !d.reading(NAN, 0) && !d.reading(600.0f, 0) && !d.seen, "bad readings accepted");

  // Typing a speed: "10" Enter (CR LF), "2.5" Enter, "1" backspace "5" Enter, "." Enter
  NumberIn n;
  std::string got;
  std::vector<float> speeds;
  int bad = 0;
  auto type = [&](const char * s) {
    for (; *s; s++) {
      switch (n.feed(*s)) {
        case NumberIn::kTyped: got += 't'; break;
        case NumberIn::kErased: got += 'e'; break;
        case NumberIn::kEnter: {
          got += 'E';
          float x;
          if (n.take(x)) speeds.push_back(x);
          else bad++;
          break;
        }
        case NumberIn::kNo: got += '-'; break;
      }
    }
  };
  type("10\r\n2.5\r1\b5\n.\n\b\n");
  CHECK(got == "ttE-tttEtetEtE--", "events '%s'", got.c_str());
  CHECK(speeds.size() == 3 && speeds[0] == 10.0f && speeds[1] == 2.5f && speeds[2] == 5.0f, "speeds %zu", speeds.size());
  CHECK(bad == 1, "'.' should not be a speed (bad %d)", bad);
  type("123456789\n");
  CHECK(speeds.back() == 1234567.0f, "a long number: %g (kept to 7 digits)", speeds.back());
  CHECK(!Drive().set_speed(1234567.0f, 0), "an absurd speed accepted");
}

static void test_presence()
{
  std::printf("DTR: the forwarder's short opens do not count as the monitor, nor its 15 ms dips as a close\n");
  UsbPresence p;
  uint32_t t = 0;
  bool any = false;
  for (int k = 0; k < 10; k++) {  // monitor closed, forwarder: 20 ms up, 1 s down, ten times
    for (int i = 0; i < 20; i++) any |= p.update(true, t++);
    for (int i = 0; i < 1000; i++) any |= p.update(false, t++);
  }
  CHECK(!any, "a 20 ms DTR blip counted as the monitor");
  bool on = false;
  for (uint32_t i = 0; i <= USB_SETTLE_MS; i++) on = p.update(true, t++);
  CHECK(on, "DTR up %u ms did not count", USB_SETTLE_MS);
  // Monitor open; (bool)Serial-style 15 ms dips once a second (one per forwarder open): still open throughout.
  bool all = true;
  for (int k = 0; k < 10; k++) {
    for (int i = 0; i < 15; i++) all &= p.update(false, t++);
    for (int i = 0; i < 1000; i++) all &= p.update(true, t++);
  }
  CHECK(all, "a 15 ms DTR dip counted as the monitor closing");
  // Monitor closed: gone after USB_DROP_MS.
  uint32_t off_after = 0;
  for (uint32_t i = 0; i < 1000 && !off_after; i++)
    if (!p.update(false, t++)) off_after = i;
  CHECK(off_after == USB_DROP_MS, "closed after %u ms, not %u", off_after, USB_DROP_MS);

  // The whole drive: PID at 3 km/h, a 15 ms dip each speed reading: never back to gear N.
  Sim s;
  UsbPresence q;
  for (int i = 0; i < 400; i++) q.update(true, i);
  s.keys("fp");
  s.run(1500);
  s.speed(3);
  int resets = 0;
  for (int t2 = 0; t2 < 30000; t2 += 22) {
    const bool dip = (s.now % 1100) < 15;
    s.usb = q.update(!dip, s.now);
    s.frame();
    if (s.d.gear == kGearN || s.f[12] == kLinkLost) resets++;
  }
  CHECK(resets == 0 && s.v > 2.0f, "%d frames reset / radio lost, speed %.2f", resets, s.v);
}

static void test_frame()
{
  std::printf("frame: layout and CRCs\n");
  uint8_t f[kFrameLen];
  build(12345, 23456, kGearD, kLinkOk, f);
  CHECK(f[0] == 0xDC && f[13] == 0xCD && f[11] == 0x00 && f[10] == kGearD && f[12] == kLinkOk, "bytes");
  CHECK((f[2] << 8 | f[3]) == kCentre && (f[4] << 8 | f[5]) == kCentre, "rotate / rotation speed not centred");
  CHECK(steer_of(f) == 12345 && thr_of(f) == 23456, "steer %u throttle %u", steer_of(f), thr_of(f));
  CHECK(f[1] == crc8(f + 2, 11) && f[14] == crc8(f, 14), "crc");
}

// Random keys and speeds, readings coming and going, the monitor opening and closing, UGVs of all sorts: the rules hold.
static void test_fuzz()
{
  std::printf("fuzz: the invariants, 200 runs of 3 min\n");
  std::mt19937 rng(12345);
  const char keyset[] = "mMpPfFbBwWsSaAdD ?xrR";
  int gear_changes = 0, bad = 0;
  for (int run = 0; run < 200 && bad < 5; run++) {
    Sim s;
    s.gain = std::uniform_real_distribution<float>(0.05f, 0.6f)(rng);
    s.tau = std::uniform_real_distribution<float>(0.3f, 4.0f)(rng);
    s.read_period = std::uniform_int_distribution<uint32_t>(900, 3500)(rng);
    uint8_t pg = 0x00, pl = kLinkLost;
    uint16_t pt = kCentre;
    int32_t pout = 0;
    for (int t = 0; t < 180000; t += 22) {
      if (rng() % 40 == 0) s.key(keyset[rng() % (sizeof keyset - 1)]);
      if (rng() % 300 == 0) s.speed((float)(rng() % 25));
      if (rng() % 3000 == 0) s.readings = !s.readings;
      if (rng() % 4000 == 0) s.usb = !s.usb;
      if (rng() % 5000 == 0) s.d.lost();
      const bool fresh = s.d.fresh(s.now);
      const float last_speed = s.d.speed;
      s.frame();
      const uint16_t thr = thr_of(s.f);
      const uint8_t g = s.f[10], l = s.f[12];
      const Drive & d = s.d;
      const bool asked = d.mode == kManual ? d.manual_pct > 0 : d.pid_set ? d.target > 0 : d.hold > 0;
      bool ok = true;
      ok &= thr >= kCentre && thr <= kCentre + (int32_t)(OUT_MAX_PCT * kPerPct);
      ok &= s.usb || (l == kLinkLost && thr == kCentre);
      ok &= thr == kCentre || ((g == kGearD || g == kGearR) && l == kLinkOk);
      ok &= d.out <= pout || asked;                                         // never rises unasked
      ok &= d.out <= pout || d.mode != kManual || d.out <= MANUAL_MAX_PCT * kPerPct;  // manual: up to its cap
      ok &= d.out - pout <= RISE_PCT_PER_S * kPerPct * 22 / 1000;           // soft start
      ok &= !s.usb || pout - d.out <= FALL_PCT_PER_S * kPerPct * 22 / 1000 + 1;  // soft stop (USB lost: at once)
      ok &= !d.paused || d.out <= pout || d.out <= (int32_t)(d.pid.t.out * kPerPct + 0.5f);  // paused: not past the last PID
      ok &= !d.paused || (d.mode == kPid && d.target > 0);
      if (l == kLinkOk && pl == kLinkOk && g != pg) {                       // a gear change: at stop, the UGV read 0
        gear_changes++;
        ok &= pt == kCentre && thr == kCentre;
        ok &= !fresh || last_speed == 0.0f;
      }
      if (!ok && bad++ < 5)
        std::printf("  FAIL run %d t %d: usb %d mode %d gear %02X->%02X link %02X thr %u->%u out %d->%d target %g\n",
                    run, t, s.usb, d.mode, pg, g, l, pt, thr, pout, d.out, d.target);
      pg = g;
      pl = l;
      pt = thr;
      pout = d.out;
    }
  }
  fails += bad;
  std::printf("  %d gear changes checked\n", gear_changes);
}

int main()
{
  test_power_up();
  test_manual();
  test_pid_needs_speed();
  test_cruise(0.2f, 1.5f, 5);
  test_cruise(0.4f, 1.0f, 10);
  test_cruise(0.1f, 3.0f, 3);
  test_5_10_0();
  test_mode_changes();
  test_stop_and_reverse();
  test_typed_while_waiting();
  test_timeouts();
  test_lossy_readings();
  test_usb_lost();
  test_steering();
  test_input();
  test_presence();
  test_frame();
  test_fuzz();
  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails ? 1 : 0;
}
