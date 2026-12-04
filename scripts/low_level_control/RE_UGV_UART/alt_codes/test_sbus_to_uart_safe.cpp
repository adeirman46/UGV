// sbus_to_uart_safe.cpp on a PC: the guards, with a simulated clock (one frame every 22 ms), through the
// situations that matter on the vehicle, then a random fuzz of the safety invariants. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/test_sbus_to_uart_safe.cpp -o /tmp/test_safe && /tmp/test_safe
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

#include "sbus_to_uart_safe.cpp"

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

// Sticks: gear 'R' / 'N' / 'D'; throttle and rotation speed in % of the stick (-100..100, 0 = stop).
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
  raw[ugv::kChGear - 1] = s.gear == 'R' ? 191 : s.gear == 'D' ? 1792 : 1004;
}

static bool is_failsafe(const ugv::Fields & f)
{
  const ugv::Fields x = ugv::failsafe();
  return std::memcmp(&f, &x, sizeof f) == 0;
}

static uint32_t now = 0;
static ugv::Fields step(safe::Guard & g, const Sticks & s, bool valid = true)
{
  uint16_t raw[16];
  to_raw(s, raw);
  now += 22;
  return g.update(raw, valid, now);
}

// Run for `ms` with the same sticks; returns the last fields.
static ugv::Fields hold(safe::Guard & g, const Sticks & s, uint32_t ms, bool valid = true)
{
  ugv::Fields f{};
  for (uint32_t t = 0; t < ms; t += 22) f = step(g, s, valid);
  return f;
}

static void arm(safe::Guard & g)
{
  Sticks n;
  hold(g, n, safe::ARM_HOLD_MS + 100);
}

int main()
{
  const uint16_t cap = ugv::kCentre + safe::SPEED_LIMIT_PCT * safe::COUNTS_PER_PCT;  // 22000 at 10 %
  const int rot_cap = safe::ROTATE_LIMIT_PCT * (int)safe::COUNTS_PER_PCT;               // +-2000 at 10 %

  {  // 1. Power-on with the throttle full in D: nothing moves, ever, until armed
    safe::Guard g;
    Sticks s;
    s.gear = 'D';
    s.throttle = 100;
    const ugv::Fields f = hold(g, s, 5000);
    CHECK(is_failsafe(f) && !g.armed(), "power-on with throttle up sent throttle %u", f.throttle);
  }
  {  // 2. Arming: gear N and stop, held 2 s
    safe::Guard g;
    Sticks n;
    ugv::Fields f = hold(g, n, safe::ARM_HOLD_MS - 100);
    CHECK(is_failsafe(f) && !g.armed(), "armed too early");
    f = hold(g, n, 200);
    CHECK(g.armed() && f.link == ugv::kLinkOk && f.gear == ugv::kGearN, "did not arm");
  }
  {  // 3. Speed limit and soft start in D
    safe::Guard g;
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 100;
    ugv::Fields f = hold(g, s, 500);
    const int after_half_s = f.throttle - ugv::kCentre;
    CHECK(after_half_s <= (int)(safe::COUNTS_PER_PCT * safe::RAMP_PCT_PER_S / 2 + 50),
          "soft start too fast: %d counts after 0.5 s", after_half_s);
    f = hold(g, s, 5000);
    CHECK(f.throttle == cap, "full stick gave %u, want %u", f.throttle, cap);
    s.throttle = 50;
    f = hold(g, s, 3000);
    const int half = ugv::kCentre + 50 * safe::SPEED_LIMIT_PCT * safe::COUNTS_PER_PCT / 100;
    CHECK(std::abs((int)f.throttle - half) <= 10, "half stick gave %u, want %d", f.throttle, half);  // S.Bus rounding
    s.throttle = 0;
    f = step(g, s);
    CHECK(f.throttle == ugv::kCentre, "release did not stop at once: %u", f.throttle);
    std::printf("D, full stick for 5 s: throttle %u (= %d %% of full speed)\n", cap, safe::SPEED_LIMIT_PCT);
  }
  {  // 4. Stop band and the unused lower half
    safe::Guard g;
    arm(g);
    Sticks s;
    s.gear = 'D';
    s.throttle = 2;  // +2 %: the stick resting off centre
    ugv::Fields f = hold(g, s, 2000);
    CHECK(f.throttle == ugv::kCentre, "+2 %% stick crept: %u", f.throttle);
    s.throttle = -100;  // below stop
    f = hold(g, s, 2000);
    CHECK(f.throttle == ugv::kCentre, "below stop sent %u", f.throttle);
  }
  {  // 5. Gear change D -> R while moving: speed cut until the stick is back at stop
    safe::Guard g;
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 60;
    hold(g, s, 5000);
    s.gear = 'R';
    ugv::Fields f = hold(g, s, 2000);
    CHECK(f.gear == ugv::kGearR && f.throttle == ugv::kCentre && g.state() == safe::Guard::kGearCut,
          "reverse at speed: throttle %u", f.throttle);
    s.throttle = 0;
    hold(g, s, 200);
    s.throttle = 60;
    f = hold(g, s, 5000);
    CHECK(f.throttle > ugv::kCentre && g.state() == safe::Guard::kArmed, "R after the stick came back: %u",
          f.throttle);
  }
  {  // 6. Radio lost while driving, and back with the throttle still up: stays stopped until re-armed
    safe::Guard g;
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 100;
    hold(g, s, 3000);
    ugv::Fields f = step(g, s, false);
    CHECK(is_failsafe(f) && g.state() == safe::Guard::kLost, "radio lost: not the failsafe frame");
    f = hold(g, s, 10000);  // radio back, throttle still full
    CHECK(is_failsafe(f) && !g.armed(), "lurched off when the radio came back: throttle %u", f.throttle);
    s.gear = 'N';
    s.throttle = 0;
    hold(g, s, safe::ARM_HOLD_MS + 100);
    CHECK(g.armed(), "could not re-arm after the radio came back");
  }
  {  // 7. Host stop, "S"
    safe::Guard g;
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 100;
    hold(g, s, 3000);
    g.stop();
    ugv::Fields f = hold(g, s, 5000);
    CHECK(is_failsafe(f) && g.state() == safe::Guard::kStopped, "S did not stop");
  }
  {  // 8. Rotating in place: speed limited the same way, direction passes
    safe::Guard g;
    arm(g);
    Sticks s;
    s.rotate = -100;
    s.speed = 100;
    ugv::Fields f = hold(g, s, 5000);
    CHECK(f.rotate == ugv::kCentre - rot_cap && f.rotate_speed == cap, "rotate %u speed %u", f.rotate,
          f.rotate_speed);
    s.rotate = 100;
    f = hold(g, s, 1000);
    CHECK(f.rotate == ugv::kCentre + rot_cap, "rotate right %u", f.rotate);
    std::printf("N, rotate full left / right at full speed stick: rotate %d / %d, speed %u\n",
                ugv::kCentre - rot_cap, ugv::kCentre + rot_cap, f.rotate_speed);
  }
  {  // 9. Limit changes
    safe::Guard g;
    CHECK(!g.set_limit(0) && !g.set_limit(safe::SPEED_LIMIT_MAX_PCT + 1) && g.set_limit(30), "set_limit bounds");
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 100;
    const ugv::Fields f = hold(g, s, 6000);
    CHECK(f.throttle == ugv::kCentre + 30 * safe::COUNTS_PER_PCT, "30 %% limit gave %u", f.throttle);
  }
  {  // 10. Damaged S.Bus frames are recognised
    uint16_t raw[16];
    Sticks s;
    to_raw(s, raw);
    CHECK(safe::plausible(raw), "a good frame rejected");
    raw[ugv::kChThrottle - 1] = 2047;
    CHECK(!safe::plausible(raw), "a bad frame passed");
  }
  {  // 11. Fuzz: any sticks, any radio drop-outs, any host stops: the invariants hold
    std::mt19937 rng(11);
    safe::Guard g;
    Sticks s;
    uint32_t prev_thr = ugv::kCentre, prev_spd = ugv::kCentre;
    const uint32_t rise = safe::COUNTS_PER_PCT * safe::RAMP_PCT_PER_S * 22 / 1000;
    long armed_steps = 0;
    // An operator: hands-off rests (gear N, all at stop: these arm it) between driving spells with random
    // sticks and gear changes; now and then a radio drop-out of a few frames, or a host stop.
    int left = 0, lost = 0;
    bool driving = false;
    for (int i = 0; i < 200000; i++) {
      if (left-- <= 0) {
        driving = rng() % 3 != 0;
        left = 50 + (int)(rng() % 400);
        if (!driving) s = Sticks();
      }
      if (driving) {
        if (rng() % 60 == 0) s.gear = "RND"[rng() % 3];
        if (rng() % 20 == 0) s.throttle = (int)(rng() % 201) - 100;
        if (rng() % 20 == 0) s.speed = (int)(rng() % 201) - 100;
        if (rng() % 10 == 0) s.steer = (int)(rng() % 201) - 100;
        if (rng() % 30 == 0) s.rotate = (int)(rng() % 201) - 100;
      }
      if (rng() % 3000 == 0) lost = 1 + (int)(rng() % 30);
      if (rng() % 8000 == 0) g.stop();
      const bool valid = lost-- <= 0;
      const ugv::Fields f = step(g, s, valid);
      armed_steps += g.armed();
      if (f.throttle > cap || f.throttle < ugv::kCentre || f.rotate_speed > cap || f.rotate_speed < ugv::kCentre ||
          std::abs((int)f.rotate - (int)ugv::kCentre) > rot_cap) {
        CHECK(false, "step %d: speed out of the limit: throttle %u speed %u", i, f.throttle, f.rotate_speed);
        break;
      }
      if (!g.armed() && !is_failsafe(f)) {
        CHECK(false, "step %d: disarmed but not the failsafe frame", i);
        break;
      }
      if (!valid && !is_failsafe(f)) {
        CHECK(false, "step %d: radio lost but not the failsafe frame", i);
        break;
      }
      if ((f.throttle > prev_thr && f.throttle - prev_thr > rise + 1) ||
          (f.rotate_speed > prev_spd && f.rotate_speed - prev_spd > rise + 1)) {
        CHECK(false, "step %d: speed rose faster than the ramp", i);
        break;
      }
      prev_thr = f.throttle;
      prev_spd = f.rotate_speed;
    }
    CHECK(armed_steps > 60000, "the fuzz was armed in only %ld frames: it tests too little", armed_steps);
    std::printf("fuzz: 200000 frames, armed in %ld of them; speed never above %u, rotate never beyond +-%d,"
                " never faster than the ramp\n", armed_steps, cap, rot_cap);
  }

  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails != 0;
}
