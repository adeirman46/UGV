// auto_teensy_safe.cpp (the copy next to this test) on a PC: the DGX's commands against a simulated UGV. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/auto_teensy_safe/test_auto_teensy_safe.cpp -o /tmp/test_safe && /tmp/test_auto
//
// The simulated UGV is test_pid_teensy.cpp's (made up: steady speed GAIN km/h per % of throttle above a DEAD %
// deadband, first-order lag TAU s); the dashboard shows it rounded, one reading every 1.1 s, as ugv_drive forwards it.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

#include "auto_teensy_safe.cpp"

using namespace autot;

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
  float gain = 0.2f, dead = 5.0f, tau = 1.5f;
  float v = 0.0f;  // true speed, km/h, magnitude
  bool readings = true;
  uint32_t read_period = 1100, next_read = 0;
  float max_v = 0.0f;
  // what the DGX keeps sending, every 40 ms ("" = nothing)
  std::string repeat;
  uint32_t next_cmd = 0;

  void line(const char * s) { apply(d, s, now); }
  void frame()
  {
    if (!repeat.empty() && (int32_t)(now - next_cmd) >= 0) {
      line(repeat.c_str());
      next_cmd = now + 40;
    }
    d.frame(d.step(usb, now), f);
    float thr = 0.0f;
    if (f[12] == kLinkOk && (f[10] == kGearD || f[10] == kGearR)) thr = pct(thr_of(f) - kCentre);
    const float steady = thr > dead ? gain * (thr - dead) : 0.0f;
    v += (steady - v) * 0.022f / tau;
    if (v > max_v) max_v = v;
    if (readings && (int32_t)(now - next_read) >= 0) {
      char m[32];
      std::snprintf(m, sizeof m, "M %d", (int)std::lround(v));
      line(m);
      next_read = now + read_period;
    }
    now += 22;
  }
  void run(uint32_t ms)
  {
    const uint32_t end = now + ms;
    while ((int32_t)(now - end) < 0) frame();
  }
  float thr_pct() const { return f[12] == kLinkOk ? pct(thr_of(f) - kCentre) : 0.0f; }
  float steer_pct() const { return pct(steer_of(f) - kCentre); }
  char gear() const { return f[10] == kGearD ? 'D' : f[10] == kGearR ? 'R' : f[10] == kGearN ? 'N' : '-'; }
};

static void test_power_up()
{
  Sim s;
  s.usb = false;
  s.run(200);
  CHECK(s.f[12] == kLinkLost, "no DGX: the radio-lost frame");
  s.usb = true;
  s.run(500);
  CHECK(s.f[12] == kLinkOk && s.gear() == 'N' && s.thr_pct() == 0.0f, "connected, nothing asked: N, stop");
}

static void test_cruise()
{
  Sim s;
  s.repeat = "C 3 0";
  s.run(30000);
  CHECK(s.gear() == 'D', "C 3: gear D (got %c)", s.gear());
  CHECK(std::fabs(s.v - 3.0f) < 0.8f, "C 3: holds about 3 km/h (got %.2f)", s.v);
  CHECK(s.thr_pct() <= OUT_MAX_PCT + 0.01f, "throttle under the ceiling (%.1f)", s.thr_pct());
  CHECK(s.max_v < 4.5f, "no big overshoot (max %.2f)", s.max_v);
  char st[320];
  s.d.status(st, sizeof st, s.now);
  CHECK(std::strstr(st, "ST st=ARMED host=1 ") == st && std::strstr(st, " fw=auto ") && std::strstr(st, " mode=PID ") &&
            std::strstr(st, " gear=D "),
        "status line: %s", st);
}

static void test_watchdog()
{
  Sim s;
  s.repeat = "C 3 50";
  s.run(15000);
  CHECK(s.thr_pct() > 0 && s.steer_pct() > 40, "driving and steering (thr %.1f steer %.1f)", s.thr_pct(), s.steer_pct());
  s.repeat.clear();  // the DGX goes quiet
  s.run(400);
  CHECK(s.thr_pct() > 0, "still driving inside the timeout");
  s.run(1500);
  CHECK(s.thr_pct() == 0.0f && s.steer_pct() == 0.0f, "quiet 0.5 s: stopped, straight (thr %.1f steer %.1f)",
        s.thr_pct(), s.steer_pct());
  char st[320];
  s.d.status(st, sizeof st, s.now);
  CHECK(std::strstr(st, " why=host_silent "), "status says why: %s", st);
  s.repeat = "C 2 0";  // back: carries on
  s.run(15000);
  CHECK(s.v > 1.0f, "commands again: drives again (%.2f)", s.v);
}

static void test_reverse()
{
  Sim s;
  s.repeat = "C 3 0";
  s.run(20000);
  s.repeat = "C -2 0";
  s.run(600);
  CHECK(s.gear() == 'D', "still D while moving (%c)", s.gear());
  CHECK(s.thr_pct() < 5.0f, "throttle going to stop first (%.1f)", s.thr_pct());
  s.run(25000);
  CHECK(s.gear() == 'R', "R once stopped (%c)", s.gear());
  CHECK(std::fabs(s.v - 2.0f) < 0.8f, "C -2: about 2 km/h backwards (%.2f)", s.v);
}

static void test_estop()
{
  Sim s;
  s.repeat = "C 3 30";
  s.run(15000);
  s.repeat.clear();
  s.line("X");
  s.frame();
  CHECK(s.thr_pct() == 0.0f, "X: throttle 0 in the next frame (%.1f)", s.thr_pct());
  char st[320];
  s.d.status(st, sizeof st, s.now);
  CHECK(std::strstr(st, "st=STOPPED") && std::strstr(st, "why=estop"), "status: %s", st);
  s.line("C 3 0");
  s.run(300);
  CHECK(s.thr_pct() == 0.0f, "commands ignored while X holds");
  s.run(5000);
  CHECK(s.gear() == 'N', "gear N after X (%c)", s.gear());
  s.repeat = "C 2 0";
  s.run(15000);
  CHECK(s.v > 1.0f && s.gear() == 'D', "after the hold: drives again (%.2f %c)", s.v, s.gear());
}

static void test_open_loop()
{
  Sim s;
  s.readings = false;  // open loop needs no speed
  s.repeat = "T 20 10";
  s.run(3000);
  CHECK(s.gear() == 'D' && std::fabs(s.thr_pct() - 20.0f) < 0.6f, "T 20: D, 20 %% (%c %.1f)", s.gear(), s.thr_pct());
  CHECK(std::fabs(s.steer_pct() - 10.0f) < 0.6f, "steering 10 %% (%.1f)", s.steer_pct());
  s.repeat = "T 90 0";
  s.run(3000);
  CHECK(s.thr_pct() <= MANUAL_MAX_PCT + 0.01f, "T capped at %d %% (%.1f)", MANUAL_MAX_PCT, s.thr_pct());
  s.repeat = "T -10 0";
  s.run(4000);
  CHECK(s.gear() == 'R' && std::fabs(s.thr_pct() - 10.0f) < 0.6f, "T -10: R, 10 %% (%c %.1f)", s.gear(), s.thr_pct());
}

static void test_no_speed()
{
  Sim s;
  s.readings = false;
  s.repeat = "C 3 0";
  s.run(5000);
  CHECK(s.thr_pct() == 0.0f, "PID with no reading at all: no throttle (%.1f)", s.thr_pct());
  // driving, then the readings stop: held, then stopped
  Sim t;
  t.repeat = "C 3 0";
  t.run(20000);
  const float held = t.thr_pct();
  t.readings = false;
  t.run(3000);
  CHECK(std::fabs(t.thr_pct() - held) < 3.0f, "readings gone: throttle held (%.1f vs %.1f)", t.thr_pct(), held);
  t.run(8000);
  CHECK(t.thr_pct() == 0.0f, "no reading for NO_SPEED_STOP_MS: stopped (%.1f)", t.thr_pct());
}

static void test_steering()
{
  Sim s;
  s.repeat = "C 1 100";
  s.run(200);
  CHECK(s.steer_pct() > 0 && s.steer_pct() < STEER_MAX_PCT, "steering slews (%.1f)", s.steer_pct());
  s.run(2000);
  CHECK(std::fabs(s.steer_pct() - STEER_MAX_PCT) < 0.6f, "capped at %d %% (%.1f)", STEER_MAX_PCT, s.steer_pct());
  s.repeat = "C 1 -30";
  s.run(2000);
  CHECK(std::fabs(s.steer_pct() + 30.0f) < 0.6f, "left 30 %% (%.1f)", s.steer_pct());
}

static void test_usb_lost()
{
  Sim s;
  s.repeat = "C 3 20";
  s.run(15000);
  s.usb = false;
  s.frame();
  CHECK(s.f[12] == kLinkLost, "port closed: radio-lost frame at once");
  s.usb = true;
  s.repeat.clear();
  s.run(1000);
  CHECK(s.gear() == 'N' && s.thr_pct() == 0.0f, "back: power-up state (%c %.1f)", s.gear(), s.thr_pct());
}

static void test_gear()
{
  Sim s;
  s.repeat = "T 0 0";        // the console: sticks at rest
  s.line("G D");
  s.run(1500);
  CHECK(s.gear() == 'D' && s.thr_pct() == 0.0f, "G D at rest: gear D, no throttle (%c %.1f)", s.gear(), s.thr_pct());
  s.line("G R");
  s.run(1500);
  CHECK(s.gear() == 'R', "G R: gear R (%c)", s.gear());
  s.line("G N");
  s.run(1500);
  CHECK(s.gear() == 'N', "G N: gear N (%c)", s.gear());
  s.line("G D");
  s.repeat = "T 20 0";
  s.run(3000);
  CHECK(s.gear() == 'D' && s.thr_pct() > 15.0f, "then the throttle drives in D (%c %.1f)", s.gear(), s.thr_pct());
  s.line("G R");             // while moving: stop first, then R
  s.repeat = "T 0 0";
  s.run(600);
  CHECK(s.gear() == 'D', "G R while moving: not yet (%c)", s.gear());
  s.run(20000);
  CHECK(s.gear() == 'R', "G R once stopped (%c)", s.gear());
  CHECK(parse("G D").cmd == kGear && parse("G X").cmd == kNone && parse("G").cmd == kNone && parse("G DD").cmd == kNone,
        "G parsing");
}

static uint16_t rot_of(const uint8_t * f) { return (uint16_t)(f[2] << 8 | f[3]); }
static uint16_t rspd_of(const uint8_t * f) { return (uint16_t)(f[4] << 8 | f[5]); }

static void test_pivot()
{
  Sim s;
  s.repeat = "P 10 50";
  s.run(3000);
  CHECK(s.gear() == 'N' && s.thr_pct() == 0.0f, "pivot: N, no throttle (%c %.1f)", s.gear(), s.thr_pct());
  CHECK(std::fabs(pct(rspd_of(s.f) - kCentre) - 10.0f) < 0.6f, "rotation speed 10 %% (%.1f)", pct(rspd_of(s.f) - kCentre));
  CHECK(std::fabs(pct(rot_of(s.f) - kCentre) - 50.0f) < 0.6f, "rotate right 50 %% (%.1f)", pct(rot_of(s.f) - kCentre));
  s.repeat = "P 90 -100";
  s.run(3000);
  CHECK(pct(rspd_of(s.f) - kCentre) <= ROT_SPEED_MAX_PCT + 0.01f, "rotation speed capped (%.1f)", pct(rspd_of(s.f) - kCentre));
  s.repeat.clear();
  s.run(1500);
  CHECK(rspd_of(s.f) == kCentre && rot_of(s.f) == kCentre, "quiet: pivot stopped, rotate centred");
  // driving, then pivot: the drive stops and goes to N first; never both
  Sim d;
  d.repeat = "T 20 0";
  d.run(4000);
  d.repeat = "P 15 50";
  bool both = false;
  for (int i = 0; i < 400; i++) {
    d.frame();
    if (d.thr_pct() > 0 && rspd_of(d.f) != kCentre) both = true;
  }
  CHECK(!both, "never throttle and rotation speed together");
  CHECK(d.gear() == 'N' && pct(rspd_of(d.f) - kCentre) > 14.0f, "then pivots in N (%c %.1f)", d.gear(),
        pct(rspd_of(d.f) - kCentre));
  d.line("X");
  d.frame();
  CHECK(rspd_of(d.f) == kCentre, "X: pivot stopped at once");
  CHECK(parse("P 20 -30").cmd == kPivotCmd && parse("P 20").cmd == kNone, "P parsing");
}


// ── SAFE: what auto_teensy_safe.cpp adds ────────────────────────────────────────────────────────────

// The sticks, full forward: the throttle creeps up (RISE_PCT_PER_S) to MANUAL_MAX_PCT, never more.
static void test_safe_throttle_rise()
{
  Sim s;
  s.repeat = "T 100 0";
  while (s.thr_pct() == 0.0f && s.now < 5000) s.frame();   // the gear first; t0 = the throttle's first step
  const uint32_t t0 = s.now - 22;
  float at1 = -1, top = 0;
  uint32_t full_ms = 0;
  while (s.now - t0 < 6000) {
    s.frame();
    const float th = s.thr_pct();
    if (th > top) top = th;
    if (at1 < 0 && s.now - t0 >= 1000) at1 = th;
    if (!full_ms && th >= MANUAL_MAX_PCT - 0.01f) full_ms = s.now - t0;
  }
  CHECK(at1 <= RISE_PCT_PER_S + 0.6f, "after 1 s at most %d %% (%.1f)", RISE_PCT_PER_S, at1);
  CHECK(top <= MANUAL_MAX_PCT + 0.01f, "never over %d %% (%.1f)", MANUAL_MAX_PCT, top);
  CHECK(full_ms >= 1000u * MANUAL_MAX_PCT / RISE_PCT_PER_S - 300, "full throttle only after %d ms (%u)",
        1000 * MANUAL_MAX_PCT / RISE_PCT_PER_S, full_ms);
  // letting go stops fast, as before
  s.repeat = "T 0 0";
  s.run(600);
  CHECK(s.thr_pct() == 0.0f, "let go: throttle at stop within 0.6 s (%.1f)", s.thr_pct());
}

// Backward: less throttle; C: slower.
static void test_safe_reverse()
{
  Sim s;
  s.repeat = "T -100 0";
  s.run(8000);
  CHECK(s.gear() == 'R' && s.thr_pct() <= MANUAL_REVERSE_MAX_PCT + 0.01f, "T backward: R, at most %d %% (%c %.1f)",
        MANUAL_REVERSE_MAX_PCT, s.gear(), s.thr_pct());
  Sim c;
  c.repeat = "C -9 0";
  c.run(3000);
  CHECK(c.d.target <= REVERSE_MAX_KMH + 0.001f, "C backward: at most %.1f km/h (%.2f)", REVERSE_MAX_KMH, c.d.target);
  c.repeat = "C 9 0";
  c.run(8000);
  CHECK(c.d.target <= MAX_KMH + 0.001f, "C forward: at most %.1f km/h (%.2f)", MAX_KMH, c.d.target);
}

// C: the target the PID gets rises at ACCEL_KMH_PER_S; a lower one at once.
static void test_safe_accel()
{
  Sim s;
  s.gain = 0.4f;
  s.repeat = "C 5 0";
  s.run(GEAR_WAIT_MS + 1500);             // the gear, a reading
  float last = s.d.ramp;
  bool fast = false;
  for (int i = 0; i < 300; i++) {          // 6.6 s
    s.frame();
    if (s.d.ramp - last > ACCEL_KMH_PER_S * 0.022f + 0.001f) fast = true;
    last = s.d.ramp;
  }
  CHECK(!fast, "target never rises faster than %.1f km/h/s", ACCEL_KMH_PER_S);
  CHECK(std::fabs(s.d.ramp - 5.0f) < 0.01f, "reaches 5 km/h (%.2f)", s.d.ramp);
  s.repeat = "C 1 0";
  s.run(60);
  CHECK(s.d.ramp <= 1.0f + 0.001f, "slower: at once (%.2f)", s.d.ramp);
}

// The sticks' governor: a UGV that would go 7.5 km/h at full stick stays near MANUAL_MAX_KMH (GNSS readings, 10 Hz).
static void test_safe_governor()
{
  Sim s;
  s.gain = 0.5f;                          // 20 % throttle -> 7.5 km/h
  s.tau = 1.0f;
  s.read_period = 100;
  s.repeat = "T 100 0";
  s.run(25000);
  CHECK(s.max_v < MANUAL_MAX_KMH + 1.0f, "held near %.1f km/h (max %.2f)", MANUAL_MAX_KMH, s.max_v);
  CHECK(s.v > MANUAL_MAX_KMH - 1.5f, "but still drives (%.2f km/h)", s.v);
  // no reading at all: only the throttle ceiling
  Sim n;
  n.readings = false;
  n.repeat = "T 100 0";
  n.run(8000);
  CHECK(std::fabs(n.thr_pct() - MANUAL_MAX_PCT) < 0.6f, "no speed reading: the ceiling, %d %% (%.1f)", MANUAL_MAX_PCT,
        n.thr_pct());
}

// Steering: STEER_MAX_PCT, slow, and narrower with speed.
static void test_safe_steering()
{
  Sim s;
  s.readings = false;
  s.run(100);                             // running already: no first-frame catch-up step
  s.repeat = "T 0 100";
  s.run(300);
  CHECK(s.steer_pct() <= 100.0f * 300 / STEER_MS + 1.0f, "slow: %d ms to full travel (%.1f after 300 ms)", STEER_MS,
        s.steer_pct());
  s.run(2000);
  CHECK(std::fabs(s.steer_pct() - STEER_MAX_PCT) < 0.6f, "at most %d %% (%.1f)", STEER_MAX_PCT, s.steer_pct());
  Sim f;
  f.gain = 0.5f;
  f.read_period = 100;
  f.repeat = "C 5 100";
  f.run(20000);
  CHECK(f.d.speed >= 4.0f, "at speed (%.1f km/h)", f.d.speed);
  CHECK(f.steer_pct() <= STEER_AT_SPEED_PCT + 0.15f * (STEER_MAX_PCT - STEER_AT_SPEED_PCT) + 0.6f,
        "narrower at speed (%.1f %%, %.1f km/h)", f.steer_pct(), f.d.speed);
}

// Pivot: at most ROT_SPEED_MAX_PCT, rising PIVOT_RISE_PCT_PER_S.
static void test_safe_pivot()
{
  Sim s;
  s.repeat = "P 100 100";
  s.run(1000);
  CHECK(pct(rspd_of(s.f) - kCentre) <= PIVOT_RISE_PCT_PER_S + 0.6f, "after 1 s at most %d %% (%.1f)",
        PIVOT_RISE_PCT_PER_S, pct(rspd_of(s.f) - kCentre));
  s.run(5000);
  CHECK(std::fabs(pct(rspd_of(s.f) - kCentre) - ROT_SPEED_MAX_PCT) < 0.6f, "then %d %% (%.1f)", ROT_SPEED_MAX_PCT,
        pct(rspd_of(s.f) - kCentre));
  s.repeat.clear();
  s.run(CMD_TIMEOUT_MS + 400);
  CHECK(rspd_of(s.f) == kCentre, "quiet: stopped");
}

static void test_parse()
{
  Parsed p = parse("C 3.5 -20");
  CHECK(p.cmd == kSpeed && p.a == 3.5f && p.b == -20, "C");
  p = parse("T -15 7");
  CHECK(p.cmd == kOpenLoop && p.a == -15.0f && p.b == 7, "T");
  p = parse("M 2");
  CHECK(p.cmd == kMeasured && p.a == 2.0f, "M");
  CHECK(parse("X").cmd == kStopNow && parse("?").cmd == kStatus, "X ?");
  const char * bad[] = {"C", "C 3", "C x 1", "C 3 1 junk", "M", "M 2 3", "P 2", "H 0", "D N 0 0 0 0", "", "Cx 1 2"};
  for (const char * b : bad) CHECK(parse(b).cmd == kNone, "'%s' ignored", b);
  LineIn in;
  const char * stream = "\x02M 4\n\rC 1 2\r\n";
  int lines = 0;
  for (const char * c = stream; *c; c++)
    if (in.feed(*c) == kLine) lines++;
  CHECK(lines == 2, "two lines, STX dropped (%d)", lines);
  std::string longline(200, 'C');
  longline += '\n';
  int got = 0;
  for (char c : longline)
    if (in.feed(c) == kLine) got++;
  CHECK(got == 0, "an overlong line is dropped");
}

static void test_fuzz()
{
  std::mt19937 rng(7);
  const char * cmds[] = {"C 3 0", "C -2 40", "C 0 0", "C 8 -100", "T 25 10", "T -20 0", "T 0 0", "X", "M 0", "M 3",
                         "C 50 0", "T 100 100", "?", "junk", "G D", "G R", "G N", "P 20 50", "P 0 0", "P 50 -100"};
  Sim s;
  s.readings = true;
  uint8_t prev_gear = kGearN;
  int32_t prev_out = 0;
  for (int i = 0; i < 200000; i++) {
    if (rng() % 7 == 0) s.line(cmds[rng() % (sizeof cmds / sizeof *cmds)]);
    if (rng() % 5000 == 0) s.usb = !s.usb;
    const bool x = s.d.estop;
    s.frame();
    const float thr = s.thr_pct();
    if (thr > std::max(OUT_MAX_PCT, (float)MANUAL_MAX_PCT) + 0.01f) {
      CHECK(false, "throttle over every cap: %.1f", thr);
      break;
    }
    if (std::fabs(s.steer_pct()) > STEER_MAX_PCT + 0.01f) {
      CHECK(false, "steering over its cap: %.1f", s.steer_pct());
      break;
    }
    if (s.f[12] == kLinkOk && s.f[10] != prev_gear && prev_out != 0) {
      CHECK(false, "gear changed with throttle %ld", (long)prev_out);
      break;
    }
    if (s.f[12] == kLinkOk && s.f[10] == kGearN && thr != 0.0f) {
      CHECK(false, "throttle in N: %.1f", thr);
      break;
    }
    if (thr != 0.0f && rspd_of(s.f) != kCentre && s.f[12] == kLinkOk) {
      CHECK(false, "throttle and pivot together");
      break;
    }
    if (pct(rspd_of(s.f) - kCentre) > ROT_SPEED_MAX_PCT + 0.01f) {
      CHECK(false, "rotation speed over its cap");
      break;
    }
    if (x && s.d.estopped(s.now) && thr != 0.0f) {
      CHECK(false, "throttle during X: %.1f", thr);
      break;
    }
    prev_gear = s.f[12] == kLinkOk ? s.f[10] : prev_gear;
    prev_out = s.f[12] == kLinkOk ? s.d.out : 0;
  }
}

int main()
{
  test_power_up();
  test_cruise();
  test_watchdog();
  test_reverse();
  test_estop();
  test_open_loop();
  test_no_speed();
  test_steering();
  test_gear();
  test_pivot();
  test_usb_lost();
  test_safe_throttle_rise();
  test_safe_reverse();
  test_safe_accel();
  test_safe_governor();
  test_safe_steering();
  test_safe_pivot();
  test_parse();
  test_fuzz();
  std::printf(fails ? "%d FAILED\n" : "all auto_teensy tests passed\n", fails);
  return fails ? 1 : 0;
}
