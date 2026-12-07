// From RE_UGV_UART/:
//   g++ -std=c++17 -Wall -Wextra alt_codes/combined_teensy/test_autonomous.cpp -o /tmp/test_auto && /tmp/test_auto
//   the DEFAULT build:  add -DFIRMWARE='"autonomous_default.cpp"'
//   the copy in combined/ (or in src/) must be the same file as autonomous_safe.cpp here: cmp them.
//
// autonomous_safe.cpp (the copy next to this test) on a PC, with a simulated clock (one frame every 22 ms). Part 1
// is the guards, the same tests as sbus_to_uart_safe's (the Guard is the same code). Part 2 is the host gate: who
// drives, the remote or the DGX, and that the remote always wins.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

#ifndef FIRMWARE
#define FIRMWARE "autonomous_safe.cpp"
#endif
#include FIRMWARE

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
  raw[ugv::kChGear - 1] = s.gear == 'D' ? 191 : s.gear == 'R' ? 1792 : 1004;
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
    CHECK(after_half_s <= (int)(safe::COUNTS_PER_PCT * safe::RAMP_PCT_PER_S * (500 + 22) / 1000),  // + one frame
          "soft start too fast: %d counts after 0.5 s", after_half_s);
    f = hold(g, s, 5000);
    CHECK(f.throttle == cap, "full stick gave %u, want %u", f.throttle, cap);
    s.throttle = 50;
    f = hold(g, s, 3000);
    const int half = ugv::kCentre + 50 * safe::SPEED_LIMIT_PCT * safe::COUNTS_PER_PCT / 100;
    CHECK(std::abs((int)f.throttle - half) <= 30, "half stick gave %u, want %d", f.throttle, half);  // S.Bus rounding
    s.throttle = 0;  // released: down to stop, no faster than the fall ramp, and soon
    const int before = f.throttle;
    f = step(g, s);
    const int fell = before - (int)f.throttle;
    const int max_fall = (int)(safe::COUNTS_PER_PCT * safe::FALL_PCT_PER_S * 22 / 1000);
    CHECK(fell > 0 && fell <= max_fall, "release: fell %d counts in one frame, want 1..%d", fell, max_fall);
    const uint32_t stop_ms = 1000 * (uint32_t)(before - ugv::kCentre) / (safe::COUNTS_PER_PCT * safe::FALL_PCT_PER_S) + 50;
    f = hold(g, s, stop_ms);
    CHECK(f.throttle == ugv::kCentre, "release: not at stop after %u ms: %u", stop_ms, f.throttle);
    std::printf("D, full stick for 5 s: throttle %u (= %d %% of full speed); released from half: stop in %u ms\n",
                cap, safe::SPEED_LIMIT_PCT, stop_ms - 50);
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
    ugv::Fields f = step(g, s);
    CHECK(f.gear == ugv::kGearR && f.throttle == ugv::kCentre, "gear change did not cut the speed at once: %u",
          f.throttle);
    f = hold(g, s, 2000);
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
    f = hold(g, s, 2 * safe::SMOOTH_MS + 100);  // full left to full right: twice centre-to-full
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
  {  // 9b. Rotate limit ("T"): ROTATE_LIMIT_PCT at power-up; 100 % passes the full stick, the speed stays limited
    safe::Guard g;
    CHECK(g.rotate_limit() == safe::ROTATE_LIMIT_PCT, "rotate limit at power-up %d", g.rotate_limit());
    CHECK(!g.set_rotate_limit(0) && !g.set_rotate_limit(safe::ROTATE_LIMIT_MAX_PCT + 1) && g.set_rotate_limit(100),
          "set_rotate_limit bounds");
    arm(g);
    Sticks s;
    s.rotate = -100;
    s.speed = 100;
    ugv::Fields f = hold(g, s, 5000);
    CHECK(f.rotate == 0 && f.rotate_speed == cap, "T 100, full left: rotate %u speed %u", f.rotate, f.rotate_speed);
    CHECK(g.set_rotate_limit(50), "T 50");
    s.rotate = 100;
    f = hold(g, s, 2 * safe::SMOOTH_MS + 100);
    CHECK(f.rotate == ugv::kCentre + 50 * safe::COUNTS_PER_PCT, "T 50, full right: rotate %u", f.rotate);
    std::printf("N, T 100 then T 50: rotate full left 0, full right %u; speed still %u\n", f.rotate, f.rotate_speed);
  }
  {  // 9c. Smoothing ("F"): steering slammed over moves at most centre-to-full in SMOOTH_MS; radio lost: at once
    safe::Guard g;
    CHECK(g.smooth() == safe::SMOOTH_MS && !g.set_smooth(-1) && !g.set_smooth(safe::SMOOTH_MAX_MS + 1),
          "set_smooth bounds");
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.steer = -100;  // slammed full left
    ugv::Fields f = step(g, s);
    const int max_step = (int)(ugv::kCentre * 22 / safe::SMOOTH_MS);
    CHECK(f.steering < ugv::kCentre && ugv::kCentre - f.steering <= max_step, "first frame after the slam: %u",
          f.steering);
    f = hold(g, s, safe::SMOOTH_MS - 100);
    CHECK(f.steering > 0, "full lock too soon: %u", f.steering);
    f = hold(g, s, 200);
    CHECK(f.steering == 0, "not at full lock after %d ms: %u", safe::SMOOTH_MS + 100, f.steering);
    f = step(g, s, false);
    CHECK(is_failsafe(f), "radio lost with the steering over: not centred at once");
    CHECK(g.set_smooth(0), "F 0");
    s.gear = 'N';
    f = hold(g, s, safe::ARM_HOLD_MS + 100);  // re-armed with the steering still full left
    CHECK(g.armed() && f.steering == 0, "F 0: steering did not pass at once: %u", f.steering);
    std::printf("steering slammed full left: at most %d counts per frame, full lock after %d ms (F 0: at once)\n",
                max_step, safe::SMOOTH_MS);
  }
  {  // 9d. Fall rate ("B"): bounds, and 0 = at once
    safe::Guard g;
    CHECK(g.fall() == safe::FALL_PCT_PER_S && !g.set_fall(-1) && !g.set_fall(safe::FALL_MAX_PCT_PER_S + 1),
          "set_fall bounds");
    CHECK(g.set_fall(0), "B 0");
    arm(g);
    Sticks s;
    s.speed = 100;  // pivot speed up, then slammed back
    hold(g, s, 3000);
    s.speed = 0;
    const ugv::Fields f = step(g, s);
    CHECK(f.rotate_speed == ugv::kCentre, "B 0: release did not stop at once: %u", f.rotate_speed);
  }
  {  // 9e. Rise rate ("A"): bounds; a slower rise is slower, 0 = at once
    safe::Guard g;
    CHECK(g.rise() == safe::RAMP_PCT_PER_S && !g.set_rise(-1) && !g.set_rise(safe::RAMP_MAX_PCT_PER_S + 1),
          "set_rise bounds");
    CHECK(g.set_rise(0), "A 0");
    arm(g);
    Sticks s;
    s.gear = 'D';
    hold(g, s, 200);
    s.throttle = 100;
    ugv::Fields f = step(g, s);
    CHECK(f.throttle == cap, "A 0: full stick not at once: %u", f.throttle);
    s.throttle = 0;
    hold(g, s, 3000);
    CHECK(g.set_rise(5), "A 5");
    s.throttle = 100;
    f = hold(g, s, 1000);
    const int want = (int)(safe::COUNTS_PER_PCT * 5);  // 5 % of full speed after 1 s
    CHECK(std::abs((int)f.throttle - (int)ugv::kCentre - want) <= (int)safe::COUNTS_PER_PCT,
          "A 5: %d counts after 1 s, want about %d", (int)f.throttle - (int)ugv::kCentre, want);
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
    uint32_t prev_thr = ugv::kCentre, prev_spd = ugv::kCentre, prev_steer = ugv::kCentre, prev_rot = ugv::kCentre;
    uint8_t prev_gear = 0;
    const uint32_t rise = safe::COUNTS_PER_PCT * safe::RAMP_PCT_PER_S * 22 / 1000;
    const uint32_t fall = safe::COUNTS_PER_PCT * safe::FALL_PCT_PER_S * 22 / 1000;
    const int sstep = (int)(ugv::kCentre * 22 / safe::SMOOTH_MS) + 1;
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
      // Falls faster than the fall ramp only to the failsafe frame or on a gear change.
      const bool cut = is_failsafe(f) || f.gear != prev_gear;
      if (!cut && ((f.throttle < prev_thr && prev_thr - f.throttle > fall + 1) ||
                   (f.rotate_speed < prev_spd && prev_spd - f.rotate_speed > fall + 1))) {
        CHECK(false, "step %d: speed fell faster than the fall ramp", i);
        break;
      }
      if (!is_failsafe(f) && (std::abs((int)f.steering - (int)prev_steer) > sstep ||
                              std::abs((int)f.rotate - (int)prev_rot) > sstep)) {
        CHECK(false, "step %d: steering %u -> %u or rotate %u -> %u faster than the smoothing", i, prev_steer,
              f.steering, prev_rot, f.rotate);
        break;
      }
      prev_thr = f.throttle;
      prev_spd = f.rotate_speed;
      prev_steer = f.steering;
      prev_rot = f.rotate;
      prev_gear = f.gear;
    }
    CHECK(armed_steps > 60000, "the fuzz was armed in only %ld frames: it tests too little", armed_steps);
    std::printf("fuzz: 200000 frames, armed in %ld of them; speed never above %u, rotate never beyond +-%d,"
                " speed never faster than the ramps, steering and rotate never faster than the smoothing\n",
                armed_steps, cap, rot_cap);
  }

  // ── Part 2: the host gate ──────────────────────────────────────────────────────────────────────────────
  {  // 12. "H 1" is refused unless the remote is alive and hands-off; the reason says which
    safe::HostGate h;
    uint16_t raw[16];
    Sticks s;
    to_raw(s, raw);
    safe::HostGate::Why why;
    CHECK(!h.engage(false, raw, 0, why) && why == safe::HostGate::kRcLost, "engaged with the radio lost: %s",
          safe::HostGate::name(why));
    s.gear = 'D';
    to_raw(s, raw);
    CHECK(!h.engage(true, raw, 0, why) && why == safe::HostGate::kRcGear, "engaged with the gear switch in D");
    s = Sticks();
    s.steer = 40;
    to_raw(s, raw);
    CHECK(!h.engage(true, raw, 0, why) && why == safe::HostGate::kRcStick, "engaged with the steering held over");
    s = Sticks();
    s.throttle = 2;  // the throttle stick resting a little off centre: still hands-off
    s.steer = -5;
    to_raw(s, raw);
    CHECK(h.engage(true, raw, 0, why) && h.engaged(), "refused with the remote at rest: %s",
          safe::HostGate::name(why));
    std::printf("host gate: H 1 refused for radio lost / gear D / steering held, accepted at rest\n");
  }
  {  // 13. Driving through the gate; a stick on the remote takes over at once and the DGX cannot take it back
    safe::Guard g;
    safe::HostGate h;
    Sticks rc;                      // the remote, resting hands-off
    uint16_t rc_raw[16], eff[16];
    bool on[16] = {};
    uint16_t host_raw[16];
    for (int i = 0; i < 16; i++) host_raw[i] = ugv::calib_for(i + 1).mid;
    to_raw(rc, rc_raw);
    safe::HostGate::Why why;
    CHECK(h.engage(true, rc_raw, now, why), "engage");
    auto frame = [&](const safe::DriveCmd & d, bool rx) {
      now += 22;
      h.heard(now);
      to_raw(rc, rc_raw);
      const bool host = h.update(rx, rc_raw, now);
      if (host) safe::drive_to_raw(d, host_raw, on);
      for (int i = 0; i < 16; i++) eff[i] = (rx ? rc_raw[i] : ugv::calib_for(i + 1).mid);
      if (host)
        for (int i = 0; i < 16; i++)
          if (on[i]) eff[i] = host_raw[i];
      return g.update(eff, rx || host, now, host);
    };
    safe::DriveCmd n = {'N', 0, 0, 0, 0}, fwd = {'D', 0, 0, 0, 0};
    ugv::Fields f{};
    for (uint32_t t = 0; t < safe::ARM_HOLD_MS + 100; t += 22) f = frame(n, true);
    CHECK(g.armed(), "the DGX could not arm with D N 0 0 0 0");
    for (int i = 0; i < 10; i++) f = frame(fwd, true);  // gear D at stop first, as ugv_drive does
    fwd.thr = 100;
    fwd.steer = 30;
    for (uint32_t t = 0; t < 4000; t += 22) f = frame(fwd, true);
    const uint16_t cap = ugv::kCentre + g.host_limit() * safe::COUNTS_PER_PCT;
    CHECK(f.gear == ugv::kGearD && f.throttle == cap && f.steering > ugv::kCentre,
          "the DGX's D 100 30: gear %c throttle %u steer %u", ugv::gear_letter(f.gear), f.throttle, f.steering);
    rc.rotate = 50;                 // the pilot touches the left stick
    f = frame(fwd, true);
    CHECK(!h.engaged() && h.why() == safe::HostGate::kRcStick, "stick did not take over: %s",
          safe::HostGate::name(h.why()));
    CHECK(f.gear == ugv::kGearN && f.throttle == ugv::kCentre, "takeover did not stop at once: gear %c thr %u",
          ugv::gear_letter(f.gear), f.throttle);
    rc = Sticks();                  // the pilot lets go; the DGX keeps sending: nothing happens
    for (int i = 0; i < 100; i++) f = frame(fwd, true);
    CHECK(!h.engaged() && f.throttle == ugv::kCentre, "the DGX took the drive back by itself");
    std::printf("host gate: DGX drove D at %u; a stick on the remote stopped it in one frame, and it stayed with "
                "the remote\n", cap);
  }
  {  // 14. Host silence and radio loss each end the DGX's drive; "H 0" too
    safe::HostGate h;
    uint16_t raw[16];
    Sticks s;
    to_raw(s, raw);
    safe::HostGate::Why why;
    uint32_t t = 1000;
    CHECK(h.engage(true, raw, t, why), "engage");
    t += safe::HOST_SILENT_MS - 30;
    CHECK(h.update(true, raw, t), "dropped before the silence limit");
    t += 40;
    CHECK(!h.update(true, raw, t) && h.why() == safe::HostGate::kHostSilent, "silence did not end it: %s",
          safe::HostGate::name(h.why()));
    h.heard(t);
    CHECK(!h.update(true, raw, t + 22), "came back by itself after the silence");
    CHECK(h.engage(true, raw, t, why), "re-engage");
    CHECK(!h.update(false, raw, t + 22) == safe::HOST_NEEDS_RC, "radio lost: engaged=%d", h.engaged());
    CHECK(h.engage(true, raw, t, why), "re-engage 2");
    h.release(safe::HostGate::kRelease);
    CHECK(!h.engaged() && h.why() == safe::HostGate::kRelease, "H 0");
  }
  {  // 15. The D command: bounds, and the raw values are what the remote would send
    safe::DriveCmd ok = {'D', 100, -100, 0, 100}, bad1 = {'X', 0, 0, 0, 0}, bad2 = {'D', 101, 0, 0, 0},
                   bad3 = {'R', -1, 0, 0, 0}, bad4 = {'N', 0, 0, 0, -101};
    CHECK(safe::drive_valid(ok) && !safe::drive_valid(bad1) && !safe::drive_valid(bad2) && !safe::drive_valid(bad3) &&
              !safe::drive_valid(bad4),
          "drive_valid bounds");
    uint16_t raw[16];
    bool on[16] = {};
    for (int i = 0; i < 16; i++) raw[i] = ugv::calib_for(i + 1).mid;
    safe::DriveCmd r = {'R', 50, 20, 0, -100};
    safe::drive_to_raw(r, raw, on);
    const ugv::Fields f = ugv::from_sbus(raw);
    CHECK(f.gear == ugv::kGearR, "gear R -> %c", ugv::gear_letter(f.gear));
    CHECK(std::abs((int)f.throttle - 30000) <= 30 && std::abs((int)f.steering - 24000) <= 30 && f.rotate == 0,
          "R 50 20 0 -100 -> thr %u steer %u rot %u", f.throttle, f.steering, f.rotate);
    safe::DriveCmd d = {'D', 0, 0, 0, 0};
    safe::drive_to_raw(d, raw, on);
    CHECK(ugv::from_sbus(raw).gear == ugv::kGearD, "gear D");
    CHECK(on[ugv::kChGear - 1] && on[ugv::kChThrottle - 1] && !on[4], "which channels D sets");
  }
  {  // 16. Fuzz: a remote doing anything, a DGX streaming anything. Whenever the remote is not hands-off (or is
     //     lost), the DGX does not drive that frame; once it has lost the drive it only gets it back via engage.
    std::mt19937 rng(16);
    safe::Guard g;
    safe::HostGate h;
    Sticks rc;
    uint16_t rc_raw[16], host_raw[16], eff[16];
    bool on[16] = {};
    for (int i = 0; i < 16; i++) host_raw[i] = ugv::calib_for(i + 1).mid;
    long host_frames = 0, takeovers = 0;
    bool was = false;
    int lost = 0, rc_left = 0;
    for (int i = 0; i < 300000; i++) {
      now += 22;
      if (rc_left-- <= 0) {  // the pilot: mostly hands-off, sometimes grabbing a stick or the gear switch
        rc = Sticks();
        if (rng() % 4 == 0) {
          switch (rng() % 5) {
            case 0: rc.gear = "RD"[rng() % 2]; break;
            case 1: rc.throttle = (int)(rng() % 101); break;
            case 2: rc.steer = (int)(rng() % 201) - 100; break;
            case 3: rc.rotate = (int)(rng() % 201) - 100; break;
            default: rc.speed = (int)(rng() % 101); break;
          }
        }
        rc_left = 20 + (int)(rng() % 300);
      }
      if (rng() % 4000 == 0) lost = 1 + (int)(rng() % 20);
      const bool rx = lost-- <= 0;
      to_raw(rc, rc_raw);
      if (rng() % 50 != 0) h.heard(now);  // the DGX streams, with an occasional gap
      if (rng() % 3000 == 0) now += safe::HOST_SILENT_MS;  // and now and then a long one
      if (!h.engaged() && rng() % 40 == 0) {
        safe::HostGate::Why why;
        h.engage(rx, rc_raw, now, why);
      }
      const bool host = h.update(rx, rc_raw, now);
      const safe::HostGate::Why block = safe::HostGate::rc_blocks(rx, rc_raw);
      if (host && block != safe::HostGate::kNone) {
        CHECK(false, "step %d: the DGX drove while the remote said %s", i, safe::HostGate::name(block));
        break;
      }
      if (was && !host) takeovers++;
      was = host;
      safe::DriveCmd d = {"RND"[rng() % 3], (int)(rng() % 101), (int)(rng() % 201) - 100, (int)(rng() % 101),
                          (int)(rng() % 201) - 100};
      if (host) safe::drive_to_raw(d, host_raw, on);
      for (int k = 0; k < 16; k++) eff[k] = rx ? rc_raw[k] : ugv::calib_for(k + 1).mid;
      if (host)
        for (int k = 0; k < 16; k++)
          if (on[k]) eff[k] = host_raw[k];
      if (rng() % 5000 == 0) g.set_limit(1 + (int)(rng() % safe::SPEED_LIMIT_MAX_PCT));  // "L" now and then
      const ugv::Fields f = g.update(eff, rx || host, now, host);
      host_frames += host;
      const uint16_t cap = ugv::kCentre + (host ? g.host_limit() : g.limit()) * safe::COUNTS_PER_PCT;
      const int steer_cap = (host ? safe::Guard::host_steer_limit() : safe::STEER_LIMIT_PCT) * (int)safe::COUNTS_PER_PCT;
      const int rot_cap = (host ? g.host_rotate_limit() : g.rotate_limit()) * (int)safe::COUNTS_PER_PCT;
      if (host && (f.throttle > cap || f.rotate_speed > cap || std::abs((int)f.steering - (int)ugv::kCentre) > steer_cap ||
                   std::abs((int)f.rotate - (int)ugv::kCentre) > rot_cap)) {
        CHECK(false, "step %d: the DGX beyond its caps: thr %u spd %u steer %u rot %u", i, f.throttle, f.rotate_speed,
              f.steering, f.rotate);
        break;
      }
      if (g.host_limit() > safe::HOST_SPEED_MAX_PCT) {
        CHECK(false, "step %d: host limit %d above HOST_SPEED_MAX_PCT", i, g.host_limit());
        break;
      }
      if (safe::HOST_NEEDS_RC && !rx && !is_failsafe(f)) {
        CHECK(false, "step %d: radio lost but not the failsafe frame", i);
        break;
      }
    }
    CHECK(host_frames > 30000 && takeovers > 100, "the fuzz drove too little: %ld frames, %ld takeovers",
          host_frames, takeovers);
    std::printf("host-gate fuzz: 300000 frames, the DGX drove %ld of them and lost the drive %ld times; never "
                "while the remote was touched or lost\n", host_frames, takeovers);
  }

  {  // 17. The DGX's own caps (SAFE: speed 10 % even after "L 30", steering travel 50 %, rotate 30 %, steering
     //     centre to full in >= 1 s). The remote on the same Guard keeps its own limits.
    safe::Guard g;
    CHECK(g.set_limit(safe::SPEED_LIMIT_MAX_PCT), "L max");
    arm(g);
    Sticks s;
    s.gear = 'D';
    uint16_t raw[16];
    to_raw(s, raw);
    for (int i = 0; i < 20; i++) g.update(raw, true, now += 22, true);
    s.throttle = 100;
    s.steer = 100;
    to_raw(s, raw);
    ugv::Fields f{};
    const uint32_t full_ms = safe::HOST_SMOOTH_MIN_MS > safe::SMOOTH_MS ? safe::HOST_SMOOTH_MIN_MS : safe::SMOOTH_MS;
    const int max_step = (int)(ugv::kCentre * 22 / full_ms);
    f = g.update(raw, true, now += 22, true);
    CHECK((int)f.steering - (int)ugv::kCentre <= max_step + 1, "DGX steering first step %d > %d",
          (int)f.steering - (int)ugv::kCentre, max_step);
    for (int i = 0; i < 400; i++) f = g.update(raw, true, now += 22, true);  // 8.8 s
    const int host_cap = safe::HOST_SPEED_MAX_PCT < safe::SPEED_LIMIT_MAX_PCT ? safe::HOST_SPEED_MAX_PCT
                                                                           : safe::SPEED_LIMIT_MAX_PCT;
    CHECK(f.throttle == ugv::kCentre + host_cap * safe::COUNTS_PER_PCT, "DGX full stick after L %d: %u, want %u",
          safe::SPEED_LIMIT_MAX_PCT, f.throttle, ugv::kCentre + host_cap * safe::COUNTS_PER_PCT);
    const int steer_cap = (safe::HOST_STEER_MAX_PCT < safe::STEER_LIMIT_PCT ? safe::HOST_STEER_MAX_PCT
                                                                            : safe::STEER_LIMIT_PCT);
    CHECK(f.steering == ugv::kCentre + steer_cap * safe::COUNTS_PER_PCT, "DGX full right steering: %u, want %u",
          f.steering, ugv::kCentre + steer_cap * safe::COUNTS_PER_PCT);
    for (int i = 0; i < 400; i++) f = g.update(raw, true, now += 22, false);  // the same sticks from the remote
    CHECK(f.throttle == ugv::kCentre + safe::SPEED_LIMIT_MAX_PCT * safe::COUNTS_PER_PCT &&
              f.steering == ugv::kCentre + safe::STEER_LIMIT_PCT * safe::COUNTS_PER_PCT,
          "the remote's limits under L max: thr %u steer %u", f.throttle, f.steering);
    std::printf("DGX caps: speed %d %% (L %d), steering %d %% of travel, centre to full >= %u ms; the remote: %d %%, "
                "%d %%\n", host_cap, safe::SPEED_LIMIT_MAX_PCT, steer_cap, full_ms, safe::SPEED_LIMIT_MAX_PCT,
                safe::STEER_LIMIT_PCT);
  }

  {
    // The remote's own sticks for the status line: what the operator holds, before any guard.
    Sticks s;
    s.gear = 'D';
    s.throttle = 50;
    s.steer = -100;
    s.speed = 0;
    s.rotate = 30;
    uint16_t raw[16];
    to_raw(s, raw);
    const ugv::RcSticks rc = ugv::rc_sticks(raw);
    const auto near = [](int a, int b) { return a - b <= 1 && b - a <= 1; };
    CHECK(rc.gear == 'D' && near(rc.thr, 50) && near(rc.steer, -100) && near(rc.speed, 0) && near(rc.rotate, 30),
          "rc_sticks: %c %d %d %d %d", rc.gear, rc.thr, rc.steer, rc.speed, rc.rotate);
    s.gear = 'R';
    s.throttle = -100;  // below stop: reported as it is (the UGV ignores it)
    to_raw(s, raw);
    const ugv::RcSticks r2 = ugv::rc_sticks(raw);
    CHECK(r2.gear == 'R' && near(r2.thr, -100), "rc_sticks below stop: %c %d", r2.gear, r2.thr);
    s.gear = 'N';
    to_raw(s, raw);
    CHECK(ugv::rc_sticks(raw).gear == 'N', "rc_sticks gear N");
    std::printf("remote sticks for the status line: D thr %d steer %d rotate %d\n", rc.thr, rc.steer, rc.rotate);
  }

  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails != 0;
}
