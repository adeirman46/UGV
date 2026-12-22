// auto_rf_teensy_safe.cpp (the copy next to this test) on a PC, with the rear Teensy's own code in front of it
// (sbus_to_ethernet_safe.cpp: sbus_to_uart's guard and the packet), from the remote's sticks to the UGV's frame, and
// the DGX's lines as ugv_drive sends them. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/auto_rf_teensy_safe/test_auto_rf_teensy_safe.cpp -o /tmp/t && /tmp/t
//
// test_auto_rf_teensy.cpp runs the same on auto_rf_teensy.cpp with sbus_to_ethernet.cpp (FULL SPEED). The DGX's side
// is auto_teensy*.cpp's code, unchanged: its own tests (alt_codes/auto_teensy*) are about it; the remote's guard is
// sbus_to_uart's (alt_codes/safe_teensy, default_teensy).
#include <cstdio>
#include <cstring>
#include <random>
#include <string>

#ifndef FIRMWARE
#define FIRMWARE "auto_rf_teensy_safe.cpp"
#define REAR "../sbus_to_ethernet_safe/sbus_to_ethernet_safe.cpp"
#define NAME "auto_rf_teensy_safe"
#endif
#include FIRMWARE
#include REAR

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

// The remote's sticks (as test_sbus_to_uart_safe.cpp): gear 'R' / 'N' / 'D'; throttle and rotation speed in % of the
// stick (-100..100, 0 = stop), steering and rotate likewise.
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

static uint16_t ch_of(const uint8_t * f, int at) { return (uint16_t)(f[at] << 8 | f[at + 1]); }
static int thr_of(const uint8_t * f) { return f[12] == autot::kLinkOk ? (ch_of(f, 8) - 20000) / 200 : 0; }
static int rspd_of(const uint8_t * f) { return f[12] == autot::kLinkOk ? (ch_of(f, 4) - 20000) / 200 : 0; }
static bool moving(const uint8_t * f)
{
  return f[12] == autot::kLinkOk && (ch_of(f, 8) > 20000 || ch_of(f, 4) > 20000);
}
static char gear_of(const uint8_t * f) { return front::frame_gear(f); }
static bool has(const std::string & s, const char * part) { return s.find(part) != std::string::npos; }

struct Sim
{
  front::Front fr;
  safe::Guard rg;    // the rear Teensy's guard
  uint32_t now = 1000;
  bool usb = false;  // the DGX: ugv_drive has the port open
  bool radio = true;  // the remote on, its radio up
  bool cable = true;  // the rear Teensy and the Ethernet cable
  Sticks sticks;
  uint32_t seq = 0;
  uint8_t f[autot::kFrameLen] = {};  // what goes to the UGV
  uint8_t rf[ugv::kFrameLen] = {};   // what the rear Teensy made this frame
  std::string repeat;                // what the DGX keeps sending, every 40 ms ("" = nothing)
  uint32_t next_cmd = 0;

  void line(const char * s) { fr.line(s, now); }
  void frame()
  {
    // the rear Teensy: its guard every 22 ms (sbus_to_uart's send_frame()), and the packet
    uint16_t raw[16];
    if (radio) to_raw(sticks, raw);
    else
      for (int i = 0; i < 16; i++) raw[i] = ugv::calib_for(i + 1).mid;
    const ugv::Fields out = rg.update(raw, radio, now);
    ugv::build(out, rf);
    if (cable) {
      uint8_t p[rear::kPacketLen];
      rear::pack(rf, raw, (uint8_t)(radio ? rear::kFlagRadio : 0), rear::wire_state(rg.state()), (uint8_t)rg.limit(),
                 (uint8_t)rg.rotate_limit(), seq++, p);
      fr.rf.packet(p, rear::kPacketLen, now);
    }
    // the DGX
    if (usb && !repeat.empty() && (int32_t)(now - next_cmd) >= 0) {
      line(repeat.c_str());
      next_cmd = now + 40;
    }
    fr.step(usb, now, f);
    now += 22;
  }
  void run(uint32_t ms)
  {
    const uint32_t end = now + ms;
    while ((int32_t)(now - end) < 0) frame();
  }
  std::string status() const
  {
    char b[512];
    fr.status(b, sizeof b, now, true);
    return b;
  }
};

// At rest this long: the rear's guard arms (ARM_HOLD_MS) and the hand-over opens (its own 2 s), counting together.
static const uint32_t ARM = front::ARM_HOLD_MS + 200;

static void drive_off(Sim & s, int throttle)  // gear D, then the throttle, for 3 s
{
  s.sticks.gear = 'D';
  s.run(300);
  s.sticks.throttle = throttle;
  s.run(3000);
}

static void test_dgx_off_the_remote_drives()
{
  Sim s;  // no DGX
  s.run(1000);
  CHECK(s.f[12] == autot::kLinkLost, "power-up: the radio-lost frame");
  s.run(ARM);
  CHECK(s.f[12] == autot::kLinkOk && gear_of(s.f) == 'N' && thr_of(s.f) == 0, "at rest 2 s: the remote, N, stop (%c %d)",
        gear_of(s.f), thr_of(s.f));
  s.sticks.gear = 'D';
  s.run(300);
  s.sticks.throttle = 100;
  s.run(8000);
  CHECK(gear_of(s.f) == 'D' && thr_of(s.f) > 0, "D, full stick: it drives (%c %d)", gear_of(s.f), thr_of(s.f));
  CHECK(thr_of(s.f) <= safe::SPEED_LIMIT_PCT, "at most the rear's limit, %d %% (%d)", safe::SPEED_LIMIT_PCT, thr_of(s.f));
  CHECK(std::memcmp(s.f, s.rf, autot::kFrameLen) == 0, "the rear Teensy's frame, byte for byte");
  s.sticks.throttle = 0;
  s.run(3000);
  CHECK(thr_of(s.f) == 0 && s.f[12] == autot::kLinkOk, "let go: stop, still armed (%d)", thr_of(s.f));
  const std::string st = s.status();
  CHECK(has(st, " host=0 ") && has(st, " rx=1 ") && has(st, " src=RF ") && has(st, " st=ARMED ") &&
            has(st, " fw=auto_rf ") && has(st, " rgear=D "),
        "status: %s", st.c_str());
}

static void test_sticks_up_at_power_up()
{
  Sim s;
  s.sticks.gear = 'D';
  s.sticks.throttle = 60;
  bool passed = false;
  for (int i = 0; i < 300; i++) {
    s.frame();
    passed |= s.f[12] == autot::kLinkOk;
  }
  CHECK(!passed, "the throttle up from power-up: 6.6 s of nothing but the radio-lost frame");
  s.sticks = Sticks();
  s.run(ARM);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f), "back at rest 2 s: armed, still");
}

static void test_the_dgx_connects()
{
  Sim s;
  s.run(ARM);
  drive_off(s, 80);
  CHECK(moving(s.f), "the remote drives");
  s.usb = true;  // ugv_drive opens the port
  s.frame();
  CHECK(s.fr.src == front::kDgx && s.f[12] == autot::kLinkOk && gear_of(s.f) == 'N' && thr_of(s.f) == 0,
        "the DGX connects: its frame at once, gear N, stop (%c %d)", gear_of(s.f), thr_of(s.f));
  s.repeat = "T 20 0";
  s.run(4000);
  CHECK(gear_of(s.f) == 'D' && thr_of(s.f) > 0, "T 20: the DGX drives (%c %d)", gear_of(s.f), thr_of(s.f));
  const std::string st = s.status();
  CHECK(has(st, " host=1 ") && has(st, " rx=1 ") && has(st, " rgear=D ") && has(st, " src=DGX ") && has(st, " st=ARMED "),
        "status: the DGX drives, the remote's sticks shown: %s", st.c_str());
  CHECK(has(st, " rthr=79 ") || has(st, " rthr=80 "), "the remote's throttle, %% of travel: %s", st.c_str());
}

// The console's sticks, full forward ("T 100"): the throttle rises to the firmware's ceiling and stays there.
// auto_rf_teensy.cpp (STICKS_FULL): that ceiling is full throttle, as the remote's (2026-12-22: it was 30 %, ~5 km/h).
static void test_console_full_stick()
{
  Sim s;
  s.run(ARM);
  s.usb = true;
  s.frame();
  s.repeat = "T 100 0";
  s.run((uint32_t)(autot::MANUAL_MAX_PCT * 1000 / autot::RISE_PCT_PER_S) + autot::GEAR_WAIT_MS + 1500);
  CHECK(gear_of(s.f) == 'D' && thr_of(s.f) == autot::MANUAL_MAX_PCT, "T 100: throttle at the ceiling, %d %% (%c %d)",
        autot::MANUAL_MAX_PCT, gear_of(s.f), thr_of(s.f));
#ifdef STICKS_FULL
  CHECK(autot::MANUAL_MAX_PCT == 100 && thr_of(s.f) == 100, "the console's sticks at full throttle (%d)", thr_of(s.f));
#endif
}

// The console's pivot, full ("G N", "P 100 100"): the rotation speed (the pivot's power) rises to the firmware's
// ceiling and stays there, the rotate channel at full right. auto_rf_teensy.cpp (STICKS_FULL): full power, as the
// remote (2026-12-22: it was 30 %, and pivoting stalled).
static void test_console_full_pivot()
{
  Sim s;
  s.run(ARM);
  s.usb = true;
  s.frame();
  s.line("G N");
  s.repeat = "P 100 100";
  s.run((uint32_t)(autot::ROT_SPEED_MAX_PCT * 1000 / autot::PIVOT_RISE_PCT_PER_S) + autot::GEAR_WAIT_MS + 1500);
  CHECK(gear_of(s.f) == 'N' && rspd_of(s.f) == autot::ROT_SPEED_MAX_PCT && thr_of(s.f) == 0,
        "P 100: rotation speed at the ceiling, %d %% (%c rspd %d thr %d)", autot::ROT_SPEED_MAX_PCT, gear_of(s.f),
        rspd_of(s.f), thr_of(s.f));
  CHECK(ch_of(s.f, 2) == 40000, "rotate at full right (%u)", ch_of(s.f, 2));
#ifdef STICKS_FULL
  CHECK(autot::ROT_SPEED_MAX_PCT == 100 && rspd_of(s.f) == 100, "the console's pivot at full power (%d)", rspd_of(s.f));
#endif
}

#ifdef STICKS_FULL
// Run ms, the DGX sending "M <kmh>" every 100 ms (ugv_drive sends each reading as it comes).
static void run_at(Sim & s, float kmh, uint32_t ms)
{
  char m[24];
  std::snprintf(m, sizeof m, "M %.2f", kmh);
  for (uint32_t t = 0; t < ms; t += 100) {
    s.line(m);
    s.run(100);
  }
}

// auto_rf_teensy.cpp: the sticks at most MANUAL_MAX_KMH (30 km/h, measured), the console's T: the throttle's ceiling
// comes down while over it, back up under it, whole at a standstill; no reading, no km/h limit.
static void test_console_speed_limit()
{
  Sim s;
  s.run(ARM);
  s.usb = true;
  s.frame();
  s.repeat = "T 100 0";
  run_at(s, 0.0f, 1000);   // into gear D at a standstill (a new direction waits for 0 km/h)
  run_at(s, 20.0f, 6000);
  CHECK(gear_of(s.f) == 'D' && thr_of(s.f) == 100, "20 km/h: full throttle (%c %d)", gear_of(s.f), thr_of(s.f));
  std::string st = s.status();
  CHECK(has(st, " vmax=30 ") && has(st, " gcap=100"), "status: the limit and its ceiling: %s", st.c_str());
  run_at(s, 33.0f, 2000);
  const int cut = thr_of(s.f);
  CHECK(cut < 100 && cut >= 50, "33 km/h for 2 s: the throttle comes down, not to stop (%d)", cut);
  run_at(s, 33.0f, 1000);
  CHECK(thr_of(s.f) < cut, "still over: further down (%d < %d)", thr_of(s.f), cut);
  run_at(s, 29.5f, 2000);
  const int held = thr_of(s.f);
  CHECK(held == (int)(s.fr.drive.gov.cap) || held == (int)(s.fr.drive.gov.cap + 0.5f), "in the band: held (%d)", held);
  run_at(s, 25.0f, 2000);
  CHECK(thr_of(s.f) > held, "25 km/h: back up (%d > %d)", thr_of(s.f), held);
  st = s.status();
  CHECK(has(st, " gcap=") && !has(st, " gcap=100 "), "status: the ceiling under 100: %s", st.c_str());
  s.repeat = "T 0 0";
  run_at(s, 0.0f, 1500);
  CHECK(s.fr.drive.gov.cap == 100.0f, "at a standstill: the ceiling whole again (%.1f)", s.fr.drive.gov.cap);
  // A wrong speed must not hold the UGV back: at 5 km/h, full stick, the reading jumps to 60 for a second
  Sim j;
  j.run(ARM);
  j.usb = true;
  j.frame();
  j.repeat = "T 100 0";
  run_at(j, 0.0f, 1000);
  run_at(j, 5.0f, 6000);
  int least = 100;
  for (int i = 0; i < 10; i++) {
    run_at(j, 60.0f, 100);
    if (thr_of(j.f) < least) least = thr_of(j.f);
  }
  run_at(j, 5.0f, 1000);
  CHECK(least == 100 && thr_of(j.f) == 100, "a jump to 60 km/h for 1 s: full throttle throughout (%d, %d)", least, thr_of(j.f));
  // ... and stuck there it never takes the throttle under GOV_MIN_PCT, and lets go in seconds once it reads right
  run_at(j, 60.0f, 15000);
  CHECK(thr_of(j.f) == (int)autot::GOV_MIN_PCT, "stuck at 60 km/h: %d %% left (%d)", (int)autot::GOV_MIN_PCT, thr_of(j.f));
  run_at(j, 5.0f, 8000);
  CHECK(thr_of(j.f) == 100, "right again for 8 s: full throttle (%d)", thr_of(j.f));
  // no reading at all: no km/h limit (the throttle's own ceiling only)
  Sim n;
  n.run(ARM);
  n.usb = true;
  n.frame();
  n.repeat = "T 100 0";
  n.run(7000);
  CHECK(thr_of(n.f) == 100, "no speed reading: full throttle (%d)", thr_of(n.f));
}

// auto_rf_teensy.cpp: the remote too (H 0, the DGX still sending its speed): its throttle trimmed over 30 km/h,
// passed as it is under it; its frame still valid.
static void test_remote_speed_limit()
{
  Sim s;
  s.usb = true;
  s.repeat = "C 0 0";
  s.run(ARM);
  s.repeat.clear();
  s.line("H 0");
  s.sticks = Sticks();
  s.run(ARM + 500);
  CHECK(s.f[12] == autot::kLinkOk && s.fr.src == front::kRf, "the remote drives");
  s.sticks.gear = 'D';
  s.run(300);
  s.sticks.throttle = 100;
  run_at(s, 20.0f, 3000);
  const int full = thr_of(s.f);
  CHECK(full >= 95 && front::frame_ok(s.f), "20 km/h: the remote's throttle as it is (%d)", full);
  run_at(s, 34.0f, 2500);
  const int cut = thr_of(s.f);
  CHECK(cut < full && cut > 0 && front::frame_ok(s.f) && gear_of(s.f) == 'D',
        "34 km/h: the remote's throttle trimmed (%d < %d), the frame valid", cut, full);
  std::string st = s.status();
  CHECK(has(st, " src=RF ") && has(st, " vmax=30 ") && !has(st, " gcap=100 "), "status: %s", st.c_str());
  run_at(s, 22.0f, 6000);
  CHECK(thr_of(s.f) > cut && front::frame_ok(s.f), "22 km/h: back up (%d > %d)", thr_of(s.f), cut);
  s.sticks.throttle = 0;
  run_at(s, 0.0f, 2000);
  CHECK(s.fr.rgov.cap == 100.0f && !moving(s.f), "stopped: the ceiling whole again (%.1f)", s.fr.rgov.cap);
}
#endif

static void test_remote_button()
{
  Sim s;
  s.usb = true;
  s.repeat = "C 0 0";  // HOLD, as ugv_drive sends it
  s.run(ARM);          // the rear's guard arms meanwhile, the DGX holds
  CHECK(s.fr.src == front::kDgx && s.f[12] == autot::kLinkOk && !moving(s.f), "DGX on: it holds");
  drive_off(s, 70);    // the operator pushes the remote's throttle up before pressing Remote
  CHECK(!moving(s.f), "the remote is not passed on while the DGX drives");
  s.repeat.clear();
  s.line("H 0");       // the console's Remote button
  bool moved = false;
  for (int i = 0; i < 400; i++) {
    s.frame();
    moved |= moving(s.f);
  }
  CHECK(!moved && s.f[12] == autot::kLinkLost, "Remote with its throttle up: 8.8 s of nothing, the radio-lost frame");
  std::string st = s.status();
  CHECK(has(st, " host=0 ") && has(st, " why=released ") && has(st, " st=DISARMED ") && has(st, " src=RF ") &&
            has(st, " rfst=ARMED "),
        "status: the remote's turn, waiting for it: %s", st.c_str());
  s.line("T 30 0");
  s.line("G D");
  s.line("C 3 0");
  s.line("P 10 100");
  s.frame();
  CHECK(!moving(s.f) && s.fr.drive.mode == autot::kStop && s.fr.drive.dir == 0, "the DGX's C T G P: ignored");
  s.line("M 2.5");
  CHECK(s.fr.drive.seen && s.fr.drive.speed == 2.5f, "M still taken (%.2f)", s.fr.drive.speed);
  s.sticks = Sticks();  // the remote at rest
  s.run(1000);
  st = s.status();
  CHECK(s.f[12] == autot::kLinkLost && has(st, " st=ARMING "), "at rest 1 s: still waiting: %s", st.c_str());
  s.run(1300);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f) && gear_of(s.f) == 'N', "at rest 2 s: the remote's frame passes");
  drive_off(s, 70);
  CHECK(moving(s.f) && gear_of(s.f) == 'D', "then the remote drives");
  st = s.status();
  CHECK(has(st, " st=ARMED ") && has(st, " host=0 ") && has(st, " gear=D "), "status: %s", st.c_str());
}

static void test_the_dgx_takes_it_back()
{
  Sim s;
  s.usb = true;
  s.line("H 0");
  s.run(ARM);
  drive_off(s, 70);
  CHECK(moving(s.f), "the remote drives");
  s.line("H 1");  // TELEOPERATION
  s.frame();
  CHECK(s.fr.src == front::kDgx && !moving(s.f) && gear_of(s.f) == 'N', "H 1: the DGX's frame at once, N, stop");
  s.repeat = "T 20 0";
  s.run(4000);
  CHECK(thr_of(s.f) > 0 && gear_of(s.f) == 'D', "the DGX drives (%c %d)", gear_of(s.f), thr_of(s.f));
  s.repeat.clear();
  s.line("H 0");
  s.frame();
  CHECK(s.f[12] == autot::kLinkLost, "H 0 again, the remote's throttle up: the radio-lost frame");
  s.sticks = Sticks();
  s.run(ARM);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f), "at rest 2 s: the remote again");
}

static void test_rear_teensy_lost()
{
  Sim s;
  s.run(ARM);
  drive_off(s, 60);
  CHECK(moving(s.f), "the remote drives");
  s.cable = false;
  s.run(88);  // 4 frames, inside RF_TIMEOUT_MS
  CHECK(moving(s.f), "under RF_TIMEOUT_MS without a packet: the last frame still");
  s.run(44);
  CHECK(s.f[12] == autot::kLinkLost, "no packet for RF_TIMEOUT_MS: the radio-lost frame");
  std::string st = s.status();
  CHECK(has(st, " st=LOST ") && has(st, " rx=0 ") && has(st, " rgear=- ") && has(st, " rfst=- "), "status: %s",
        st.c_str());
  s.cable = true;  // back, the throttle still up (the rear's guard is still armed)
  bool moved = false;
  for (int i = 0; i < 300; i++) {
    s.frame();
    moved |= moving(s.f);
  }
  CHECK(!moved, "back with the throttle up: nothing moves");
  s.sticks = Sticks();
  s.run(ARM);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f), "at rest 2 s: the remote again");
}

static void test_radio_lost()
{
  Sim s;
  s.run(ARM);
  drive_off(s, 60);
  s.radio = false;  // the remote switched off
  s.frame();
  CHECK(s.f[12] == autot::kLinkLost, "radio lost: the rear Teensy's radio-lost frame, passed on at once");
  const std::string st = s.status();
  CHECK(has(st, " rx=0 ") && has(st, " st=LOST ") && has(st, " rfst=LOST "), "status: %s", st.c_str());
  s.radio = true;  // back, the sticks as they were: the rear's guard is disarmed
  s.run(3000);
  CHECK(!moving(s.f), "radio back, the throttle up: nothing (the rear's guard disarmed)");
  s.sticks = Sticks();
  s.run(ARM);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f), "armed again at rest: the remote again");
}

static void test_usb_glitch()
{
  Sim s;
  s.usb = true;
  s.line("H 0");
  s.run(ARM);
  drive_off(s, 60);
  CHECK(moving(s.f), "the remote drives, the DGX on");
  bool stopped = false;
  s.usb = false;
  for (int i = 0; i < 10; i++) {
    s.frame();
    stopped |= !moving(s.f);
  }
  s.usb = true;
  for (int i = 0; i < 10; i++) {
    s.frame();
    stopped |= !moving(s.f);
  }
  CHECK(!stopped && s.fr.src == front::kRf && s.fr.handovers == 0, "a USB glitch: the remote drives on");
}

static void test_x_stops_the_remote()
{
  Sim s;
  s.usb = true;
  s.line("H 0");
  s.run(ARM);
  drive_off(s, 60);
  s.repeat = "X";  // the console's E-STOP, as ugv_drive repeats it
  s.frame();
  CHECK(s.f[12] == autot::kLinkLost, "X: the remote stopped at once");
  s.run(500);
  std::string st = s.status();
  CHECK(has(st, " st=STOPPED ") && has(st, " why=estop "), "status: %s", st.c_str());
  s.repeat.clear();
  s.sticks = Sticks();
  s.run(autot::ESTOP_HOLD_MS - 100);
  CHECK(s.f[12] == autot::kLinkLost, "within ESTOP_HOLD_MS of the last X: still stopped");
  s.run(ARM + 200);
  CHECK(s.f[12] == autot::kLinkOk && !moving(s.f), "then at rest 2 s: the remote again");
}

static void test_the_dgx_drives_as_before()
{
  Sim s;
  s.usb = true;
  s.repeat = "C 3 0";
  for (int i = 0; i < 300; i++) {
    if (i % 45 == 0) s.line("M 0");  // a reading about once a second: standing still
    s.frame();
  }
  CHECK(gear_of(s.f) == 'D' && thr_of(s.f) > 0, "C 3: gear D, the PID pushes (%c %d)", gear_of(s.f), thr_of(s.f));
  s.repeat.clear();  // quiet: CMD_TIMEOUT_MS, then the throttle falls at FALL_PCT_PER_S (from at most OUT_MAX_PCT)
  s.run(autot::CMD_TIMEOUT_MS + (uint32_t)(autot::OUT_MAX_PCT * 1000.0f / autot::FALL_PCT_PER_S) + 200);
  CHECK(thr_of(s.f) == 0, "the DGX quiet: stopped (%d)", thr_of(s.f));
  const std::string st = s.status();
  CHECK(has(st, " why=host_silent ") && has(st, " host=1 "), "status: %s", st.c_str());
}

static void test_packets()
{
  front::RfIn in;
  uint8_t f15[15];
  autot::build(21000, 22000, autot::kGearD, autot::kLinkOk, f15);
  uint16_t raw[16];
  to_raw(Sticks(), raw);
  uint8_t p[rear::kPacketLen];
  CHECK(rear::kPacketLen == front::kPacketLen && rear::kVersion == front::kVersion && rear::RF_PORT == front::RF_PORT &&
            std::memcmp(rear::REAR_IP, front::REAR_IP, 4) == 0 && rear::BROADCAST_IP[3] == 255 &&
            std::memcmp(rear::BROADCAST_IP, front::FRONT_IP, 3) == 0,
        "the two Teensies agree on the packet and the addresses");
  rear::pack(f15, raw, rear::kFlagRadio, rear::wire_state(safe::Guard::kArmed), 10, 30, 7, p);
  CHECK(in.packet(p, rear::kPacketLen, 1000) && in.packets == 1, "a packet is taken");
  CHECK(std::memcmp(in.frame, f15, 15) == 0 && in.raw[1] == raw[1] && in.limit == 10 && in.rlimit == 30 &&
            in.seq == 7 && std::string(in.state_name()) == "ARMED" && in.radio(1000),
        "its contents");
  CHECK(!in.packet(p, rear::kPacketLen, 1010) && in.bad == 0, "the same again: dropped (not bad)");
  rear::pack(f15, raw, rear::kFlagRadio, 4, 10, 30, 6, p);
  CHECK(!in.packet(p, rear::kPacketLen, 1010) && in.bad == 0, "an older one: dropped");
  rear::pack(f15, raw, rear::kFlagRadio, 4, 10, 30, 8, p);
  p[20] ^= 1;
  CHECK(!in.packet(p, rear::kPacketLen, 1010) && in.bad == 1, "a byte wrong: bad");
  uint8_t badf[15];
  std::memcpy(badf, f15, 15);
  badf[9] ^= 0x10;  // the throttle changed, the frame's CRC not: the packet's own CRC is right
  rear::pack(badf, raw, rear::kFlagRadio, 4, 10, 30, 8, p);
  CHECK(!in.packet(p, rear::kPacketLen, 1010) && in.bad == 2, "a damaged UGV frame inside: bad");
  rear::pack(f15, raw, rear::kFlagRadio, 4, 10, 30, 8, p);
  CHECK(!in.packet(p, rear::kPacketLen - 1, 1010) && in.bad == 3, "short: bad");
  uint8_t q[rear::kPacketLen];
  std::memcpy(q, p, sizeof q);
  q[4] = 2;
  rear::wr16(q + rear::kPacketLen - 2, rear::crc16(q, rear::kPacketLen - 2));
  CHECK(!in.packet(q, rear::kPacketLen, 1010) && in.bad == 4, "another version: bad");
  std::memcpy(q, p, sizeof q);
  q[0] = 'X';
  rear::wr16(q + rear::kPacketLen - 2, rear::crc16(q, rear::kPacketLen - 2));
  CHECK(!in.packet(q, rear::kPacketLen, 1010) && in.bad == 5, "not ours: bad");
  CHECK(in.packet(p, rear::kPacketLen, 1010) && in.seq == 8, "the next one: taken");
  rear::pack(f15, raw, rear::kFlagRadio, 4, 10, 30, 0, p);  // the rear Teensy restarted: it counts from 0
  CHECK(!in.packet(p, rear::kPacketLen, 1050), "a restarted rear Teensy, while the last packet is fresh: dropped");
  CHECK(in.packet(p, rear::kPacketLen, 1010 + front::RF_TIMEOUT_MS), "... and taken RF_TIMEOUT_MS later");
  rear::pack(f15, raw, rear::kFlagRadio | rear::kFlagFailsafe, 4, 10, 30, 1, p);
  CHECK(in.packet(p, rear::kPacketLen, 1200) && !in.radio(1200), "the receiver's failsafe bit: the radio is down");
  CHECK(in.fresh(1299) && !in.fresh(1300), "fresh for RF_TIMEOUT_MS");
}

static void test_status_line()
{
  Sim s;
  s.usb = true;
  s.line("H 0");
  s.run(ARM);
  drive_off(s, 50);
  const std::string st = s.status();
  CHECK(st.rfind("ST ", 0) == 0, "starts with ST: %s", st.c_str());
  // every token key=value, and the keys ugv_drive reads
  size_t i = 3;
  int tokens = 0;
  bool good = true;
  while (i < st.size()) {
    size_t j = st.find(' ', i);
    if (j == std::string::npos) j = st.size();
    const std::string tok = st.substr(i, j - i);
    const size_t eq = tok.find('=');
    good &= eq != std::string::npos && eq > 0 && eq + 1 < tok.size();
    tokens++;
    i = j + 1;
  }
  CHECK(good && tokens >= 34, "%d tokens, all key=value: %s", tokens, st.c_str());
  const char * keys[] = {"st=", "host=", "why=", "ready=", "rx=", "gear=", "thr=", "spd=", "steer=", "rot=", "lim=",
                         "rlim=", "hlim=", "hsteer=", "hrlim=", "rgear=", "rthr=", "rsteer=", "rspd=", "rrot=", "fw=",
                         "mode=", "want=", "tgt=", "kmh=", "cmd=", "paused=", "src=", "eth=", "rfage=", "rfpk=",
                         "rfbad=", "rfst=", "rfhost="};
  for (const char * k : keys) CHECK(has(st, (std::string(" ") + k).c_str()), "key %s: %s", k, st.c_str());
  char want[64];
  std::snprintf(want, sizeof want, " lim=%d rlim=%d ", safe::SPEED_LIMIT_PCT, safe::ROTATE_LIMIT_PCT);
  CHECK(has(st, want), "the remote's limits, as the rear Teensy says (%s): %s", want, st.c_str());
  CHECK(has(st, " mode=RF ") && has(st, " gear=D ") && has(st, " rgear=D "), "%s", st.c_str());
  CHECK(st.size() < 448, "fits the firmware's buffer (%zu)", st.size());
}

static void test_fuzz()
{
  std::mt19937 rng(20261216);
  const char * dgx_lines[] = {"T 20 30", "T -15 0", "C 3 -20", "C -1.5 10", "C 0 0", "G D", "G R", "G N",
                              "P 10 100", "P 15 -100", "M 0", "M 2", "M 4.5", "?"};
  long remote_moving = 0, dgx_moving = 0;
  for (int run = 0; run < 30; run++) {
    Sim s;
    front::Source prev = s.fr.src;
    bool prev_fresh = false;
    uint32_t block_until = 0;  // no moving frame from the remote before this
    for (int i = 0; i < 20000; i++) {
      const int r = (int)(rng() % 10000);
      if (r < 15) s.usb = !s.usb;
      else if (r < 40) s.line(rng() % 2 ? "H 0" : "H 1");
      else if (r < 55) s.cable = !s.cable;
      else if (r < 70) s.radio = !s.radio;
      else if (r < 170) {
        s.sticks.gear = "DNR"[rng() % 3];
        s.sticks.throttle = (int)(rng() % 201) - 100;
        s.sticks.speed = (int)(rng() % 201) - 100;
        s.sticks.steer = (int)(rng() % 201) - 100;
        s.sticks.rotate = (int)(rng() % 201) - 100;
      } else if (r < 260) {
        s.sticks = Sticks();
      } else if (r < 268) {
        s.line("X");
        block_until = std::max(block_until, s.now + autot::ESTOP_HOLD_MS + front::ARM_HOLD_MS);
      } else if (r < 400 && s.usb) {
        s.line(dgx_lines[rng() % (sizeof dgx_lines / sizeof dgx_lines[0])]);
      }
      const uint32_t t = s.now;
      s.frame();
      if (s.fr.src == front::kRf && prev != front::kRf) block_until = std::max(block_until, t + front::ARM_HOLD_MS);
      const bool fresh = s.fr.rf.fresh(t);
      if (fresh && !prev_fresh) block_until = std::max(block_until, t + front::ARM_HOLD_MS);
      prev = s.fr.src;
      prev_fresh = fresh;

      if (!front::frame_ok(s.f)) {
        CHECK(false, "a frame with a wrong CRC (run %d, frame %d)", run, i);
        return;
      }
      if (moving(s.f) && s.fr.drive.estopped(t)) {
        CHECK(false, "moving during X (run %d, frame %d)", run, i);
        return;
      }
      if (s.fr.src == front::kRf) {
        if (moving(s.f)) {
          remote_moving++;
          if ((int32_t)(t - block_until) < 0) {
            CHECK(false, "the remote moved the UGV %d ms after a hand-over / loss / X (run %d, frame %d)",
                  (int)(t - (block_until - front::ARM_HOLD_MS)), run, i);
            return;
          }
          if (thr_of(s.f) > safe::SPEED_LIMIT_PCT || rspd_of(s.f) > safe::SPEED_LIMIT_PCT) {
            CHECK(false, "over the rear's limit: %d %d (run %d, frame %d)", thr_of(s.f), rspd_of(s.f), run, i);
            return;
          }
          if (s.cable && std::memcmp(s.f, s.rf, autot::kFrameLen) != 0) {
            CHECK(false, "a moving frame that is not the rear Teensy's (run %d, frame %d)", run, i);
            return;
          }
        }
      } else {
        // the DGX drives: exactly the Drive's frame, nothing of the remote's in it
        uint8_t want[autot::kFrameLen];
        const autot::Drive & d = s.fr.drive;
        autot::build((uint16_t)d.steer, (uint16_t)(autot::kCentre + d.out), d.gear, autot::kLinkOk, want, (uint16_t)d.rot,
                     (uint16_t)(autot::kCentre + d.piv));
        if (std::memcmp(s.f, want, autot::kFrameLen) != 0) {
          CHECK(false, "the DGX's turn, a frame not the Drive's (run %d, frame %d)", run, i);
          return;
        }
        if (moving(s.f)) dgx_moving++;
      }
    }
  }
  CHECK(remote_moving > 1000 && dgx_moving > 1000, "the fuzz drove both ways (remote %ld, DGX %ld frames)",
        remote_moving, dgx_moving);
}

int main()
{
  test_dgx_off_the_remote_drives();
  test_sticks_up_at_power_up();
  test_the_dgx_connects();
  test_console_full_stick();
  test_console_full_pivot();
#ifdef STICKS_FULL
  test_console_speed_limit();
  test_remote_speed_limit();
#endif
  test_remote_button();
  test_the_dgx_takes_it_back();
  test_rear_teensy_lost();
  test_radio_lost();
  test_usb_glitch();
  test_x_stops_the_remote();
  test_the_dgx_drives_as_before();
  test_packets();
  test_status_line();
  test_fuzz();
  std::printf(fails ? "%d FAILED\n" : "all " NAME " tests passed\n", fails);
  return fails ? 1 : 0;
}
