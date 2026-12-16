"""ugv_drive's pure logic: the Teensy protocol, the stick mapping, the gear sequencer.

    python3 -m pytest ugv/src/high_level/control/ugv_drive/test -q
    python3 ugv/src/high_level/control/ugv_drive/test/test_drive.py
"""

import os

import pytest
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_drive.mixer import (STOP, Calibration, GearSequencer, Intent, TwistMapper, interp,  # noqa: E402
                             inverse, speed_steer, stick_from_output)
from ugv_drive.protocol import NativeCmd, hand_line, has_rf_remote, parse_status, why_text  # noqa: E402

CAL = Calibration.from_dict({
    "calibrated": True,
    "forward": [[0, 0], [3, 0], [5, 0.2], [10, 0.6], [30, 2.0]],
    "reverse": [[0, 0], [3, 0], [5, 0.15], [10, 0.5], [30, 1.6]],
    "pivot": [[0, 0], [5, 0.1], [10, 0.4], [30, 1.2]],
    "curvature": [[0, 0], [25, 0.1], [50, 0.25], [100, 0.5]],
})


# ── auto_teensy.cpp: speed and steering ─────────────────────────────────────

def test_speed_steer_for_auto_teensy():
    assert speed_steer(0.0, 0.0, 5, 2.0) == (0.0, 0)
    kmh, steer = speed_steer(1.0, 0.0, 5, 2.0)
    assert abs(kmh - 3.6) < 1e-9 and steer == 0
    kmh, steer = speed_steer(1.0, 0.25, 5, 2.0)            # left, radius 4 m: half the travel, to the left
    assert steer == -50
    assert speed_steer(1.0, -0.5, 5, 2.0)[1] == 100       # right at the minimum radius: full travel
    assert speed_steer(1.0, -5.0, 5, 2.0)[1] == 100       # tighter than possible: clamped
    assert speed_steer(10.0, 0.0, 5, 2.0)[0] == 5         # capped
    kmh, steer = speed_steer(-0.5, 0.125, 5, 2.0)          # backing while turning left (CCW): wheel to the right
    assert kmh < 0 and steer == 50
    assert speed_steer(-0.5, 0.125, 5, 2.0, reverse_steer_sign=-1)[1] == -50
    assert speed_steer(0.0, 0.5, 5, 2.0, creep_kmh=1.0) == (1.0, -100)   # turn on the spot: creep on full lock
    assert speed_steer(0.0, -0.5, 5, 2.0, steer_sign=-1)[1] == -100
    assert speed_steer(float("nan"), 0.1, 5, 2.0) == (0.0, 0)


def test_auto_teensy_status_parses():
    st = parse_status("ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=12 spd=0 steer=21000 rot=20000 lim=50 "
                      "rlim=0 hlim=50 hsteer=80 hrlim=0 rgear=- fw=auto mode=PID want=D tgt=3.0 kmh=2.0 cmd=40 paused=0")
    assert st and st.host and st.armed and st.gear == "D" and st.thr == 12 and st.remote is None
    assert st.extra["fw"] == "auto" and st.extra["kmh"] == "2.0" and st.extra["tgt"] == "3.0"


# auto_rf_teensy_safe.cpp's own lines (its PC test, 2026-12-16): the RF remote driving after "H 0", then the DGX.
AUTO_RF_REMOTE = ("ST st=ARMED host=0 why=released ready=- rx=1 gear=D thr=5 spd=0 steer=20000 rot=20000 lim=10 "
                  "rlim=30 hlim=35 hsteer=60 hrlim=0 rgear=D rthr=50 rsteer=0 rspd=0 rrot=0 fw=auto_rf mode=RF want=N "
                  "tgt=0.0 kmh=- cmd=99999 paused=0 safe=1 ramp=0.0 glim=20 slim=60 max=5/2 src=RF eth=1 rfage=22 "
                  "rfpk=251 rfbad=0 rfst=ARMED rfhost=0")
AUTO_RF_DGX = ("ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=20 spd=0 steer=20000 rot=20000 lim=10 rlim=30 "
               "hlim=35 hsteer=60 hrlim=0 rgear=N rthr=0 rsteer=0 rspd=0 rrot=0 fw=auto_rf mode=OPEN want=D tgt=0.0 "
               "kmh=- cmd=44 paused=0 safe=1 ramp=0.0 glim=20 slim=60 max=5/2 src=DGX eth=1 rfage=22 rfpk=100 "
               "rfbad=0 rfst=ARMED rfhost=0")
AUTO_TEENSY = ("ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=12 spd=0 steer=21000 rot=20000 lim=50 rlim=0 hlim=50 "
               "hsteer=80 hrlim=0 rgear=- fw=auto mode=PID want=D tgt=3.0 kmh=2.0 cmd=40 paused=0")


def test_auto_rf_status_parses():
    st = parse_status(AUTO_RF_REMOTE)
    assert st and not st.host and st.rx and st.armed and st.why == "released" and st.gear == "D" and st.thr == 5
    assert st.remote == {"gear": "D", "thr": 50, "steer": 0, "speed": 0, "rotate": 0}   # the console's live sticks
    assert (st.lim, st.rlim, st.hlim) == (10, 30, 35)
    assert st.extra["fw"] == "auto_rf" and st.extra["src"] == "RF" and st.extra["rfst"] == "ARMED"
    assert has_rf_remote(st) and has_rf_remote(parse_status(AUTO_RF_DGX))
    assert not has_rf_remote(parse_status(AUTO_TEENSY)) and not has_rf_remote(None)


def test_remote_button_hands_over():
    remote, dgx = parse_status(AUTO_RF_REMOTE), parse_status(AUTO_RF_DGX)
    assert hand_line("RC", dgx) == "H 0"          # the Remote button: to the remote
    assert hand_line("RC", remote) is None         # there already
    for mode in ("MANUAL", "AUTO", "HOLD"):
        assert hand_line(mode, remote) == "H 1"    # back to the DGX
        assert hand_line(mode, dgx) is None
    auto = parse_status(AUTO_TEENSY)               # auto_teensy.cpp: no remote, never an H
    assert all(hand_line(m, auto) is None for m in ("RC", "MANUAL", "AUTO", "HOLD"))
    assert hand_line("RC", None) is None and hand_line("MANUAL", None) is None


# ── protocol ────────────────────────────────────────────────────────────────

def test_status_line_parses():
    st = parse_status("ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=5 spd=0 steer=21000 rot=20000 "
                      "lim=10 rlim=30 hlim=10 hsteer=50 hrlim=30 rise=10 fall=40 sbus=1234 bad=0")
    assert st and st.host and st.rx and st.armed and st.gear == "D"
    assert (st.thr, st.steer, st.lim, st.hlim, st.hsteer, st.hrlim) == (5, 21000, 10, 10, 50, 30)
    assert st.moving_output and st.extra["sbus"] == "1234"
    st = parse_status("ST st=DISARMED host=0 why=rc_stick ready=rc_gear rx=1 gear=- thr=0 spd=0")
    assert st and not st.host and not st.armed and not st.moving_output and st.why == "rc_stick"
    for junk in ("OK H 1", "ERR D not driving", "ST", "ST host=1", "ST st=ARMED host=1 thr=x", ""):
        assert parse_status(junk) is None, junk
    assert "stick" in why_text("rc_stick") and why_text("weird") == "weird"
    # the remote's own sticks, whoever drives
    st = parse_status("ST st=ARMED host=0 why=rc_stick ready=rc_gear rx=1 gear=D thr=3 spd=0 "
                      "rgear=D rthr=30 rsteer=-12 rspd=31 rrot=0")
    assert st.remote == {"gear": "D", "thr": 30, "steer": -12, "speed": 31, "rotate": 0}
    assert parse_status("ST st=LOST host=0 rx=0 rgear=- rthr=0").remote is None     # radio down
    assert parse_status("ST st=ARMED host=1").remote is None                        # a firmware without them


def test_drive_line_is_clamped():
    assert NativeCmd("D", 50, -20, 0, 0).line() == "D D 50 -20 0 0"
    assert NativeCmd("X", 150, -300, -5, 101).line() == "D N 100 -100 0 100"
    assert NativeCmd("R", 12.6, 0.4, 0, 0).line() == "D R 13 0 0 0"


# ── the console's remote (MANUAL) ───────────────────────────────────────────

def test_console_sticks_are_the_remotes_channels():
    c = NativeCmd.from_sticks({"gear": "d", "thr": 40.4, "steer": -20, "speed": 0, "rotate": 0})
    assert c == NativeCmd("D", 40, -20, 0, 0) and c.line() == "D D 40 -20 0 0"
    c = NativeCmd.from_sticks({"gear": "N", "thr": -50, "steer": 300, "speed": 150, "rotate": -101})
    assert c.line() == "D N 0 100 100 -100"                      # clamped to what "D" takes
    assert NativeCmd.from_sticks({}) == NativeCmd()               # nothing = stop in N
    for bad in ({"gear": "P"}, {"thr": "x"}, {"steer": float("nan")}, None, [], "D"):
        assert NativeCmd.from_sticks(bad) is None, bad


# ── calibration ─────────────────────────────────────────────────────────────

def test_tables():
    t = [(0, 0), (3, 0), (5, 0.2), (10, 0.6)]
    assert interp(t, 4) == 0.1 and interp(t, 100) == 0.6 and interp(t, -1) == 0
    assert inverse(t, 0) == 0 and inverse(t, -1) == 0
    assert abs(inverse(t, 0.1) - 4.0) < 1e-9                     # skips the dead band
    assert inverse(t, 5.0) == 10                                  # saturates
    assert stick_from_output(5, 10) == 50 and stick_from_output(30, 10) == 100 and stick_from_output(5, 0) == 0


def test_uncalibrated_refuses():
    assert Calibration.from_dict({}).problems()
    assert not CAL.problems()
    bad = Calibration.from_dict({"calibrated": True, "forward": [[0, 0], [10, 0.5], [20, 0.3]],
                                 "pivot": [[0, 0], [10, 1]], "curvature": [[0, 0], [100, 1]]})
    assert any("falls" in p for p in bad.problems())


def test_twist_forward_and_curvature():
    m = TwistMapper(CAL)
    i = m.intent(0.6, 0.0, limit_pct=10)
    assert i.mode == "D" and abs(i.thr - 100) < 1e-6              # 0.6 m/s = 10 % output = full stick at L 10
    i = m.intent(0.2, 0.0, limit_pct=20)
    assert i.mode == "D" and abs(i.thr - 25) < 1e-6               # 5 % output, at L 20: a quarter stick
    i = m.intent(0.6, 0.15, limit_pct=10)                         # kappa 0.25 left -> steering output 50 % left
    assert i.mode == "D" and abs(i.steer + 50) < 1e-6
    i = m.intent(0.6, 0.15, limit_pct=10, steer_limit_pct=50)     # the SAFE firmware halves the DGX's travel
    assert abs(i.steer + 100) < 1e-6
    i = m.intent(-0.5, 0.0, limit_pct=10)
    assert i.mode == "R" and abs(i.thr - 100) < 1e-6
    i = m.intent(-0.5, -0.125, limit_pct=10)                      # reverse, kappa = w / v = +0.25: left curve
    assert i.mode == "R" and abs(i.steer + 50) < 1e-6
    assert m.intent(0.01, 0.0, limit_pct=10) == STOP


def test_twist_pivot_hysteresis():
    m = TwistMapper(CAL)
    i = m.intent(0.0, 0.4, limit_pct=10)
    assert i.mode == "PIVOT" and abs(i.speed - 100) < 1e-6 and i.rotate == -100   # + w = left
    assert m.intent(0.10, 0.4, limit_pct=10).mode == "PIVOT"     # still slow: keep pivoting
    assert m.intent(0.30, 0.4, limit_pct=10).mode == "D"         # fast enough: drive (steering saturates)
    assert m.intent(0.10, 0.04, limit_pct=10).mode == "D"        # slow, a curve the steering can do: drive
    assert m.intent(0.10, 0.4, limit_pct=10).mode == "PIVOT"     # slow and a 0.25 m radius: only a pivot does that
    assert m.intent(0.0, 0.0, limit_pct=10) == STOP
    i = m.intent(0.0, -0.4, limit_pct=10)
    assert i.mode == "PIVOT" and i.rotate == 100


def test_closed_loop_pushes_harder_when_slow():
    m = TwistMapper(CAL, closed_loop=True)
    open_loop = TwistMapper(CAL).intent(0.4, 0.0, limit_pct=30).thr
    for _ in range(20):
        i = m.intent(0.4, 0.0, limit_pct=30, dt=0.04, v_meas=0.2, w_meas=0.0)
    assert i.thr > open_loop


# ── the gear sequencer ──────────────────────────────────────────────────────

def test_never_shifts_with_speed_up():
    seq = GearSequencer(settle_s=0.3, shift_s=0.3)
    t = 0.0
    cmd = seq.update(Intent("D", thr=40), t)
    assert cmd.gear == "N" and cmd.is_stop()                      # from N: stop (already), shift, then go
    for _ in range(20):
        t += 0.04
        cmd = seq.update(Intent("D", thr=40), t)
    assert cmd == NativeCmd("D", thr=40)
    # Now reverse: the speed stick must drop to zero first and the gear wait for the output to reach zero.
    sent = []
    moving = True
    for k in range(100):
        t += 0.04
        if k == 30:
            moving = False                                        # the Teensy's fall ramp reached zero
        cmd = seq.update(Intent("R", thr=30), t, output_zero=not moving)
        sent.append(cmd)
    for a, b in zip(sent, sent[1:]):
        if a.gear != b.gear:
            assert a.is_stop() and b.is_stop(), (a, b)
    assert all(c.gear == "D" and c.is_stop() for c in sent[:30])
    assert sent[-1] == NativeCmd("R", thr=30)


def test_changing_its_mind_and_waiting_for_the_vehicle():
    seq = GearSequencer()
    t = 0.0
    for _ in range(30):
        t += 0.04
        seq.update(Intent("D", thr=20), t)
    seq.update(Intent("PIVOT", speed=50, rotate=-100), t + 0.04)
    assert seq.phase == "stopping"
    cmd = seq.update(Intent("D", thr=20), t + 0.08)               # back to D before the shift: no shift at all
    assert seq.phase == "run" and cmd == NativeCmd("D", thr=20)
    # With odometry: no shift while the vehicle still moves, even at zero output.
    for k in range(10):
        cmd = seq.update(Intent("PIVOT", speed=50, rotate=-100), t + 0.12 + k * 0.04, output_zero=True, v_meas=0.4)
    assert cmd.gear == "D" and seq.phase == "stopping"
    t2 = t + 0.6
    for k in range(30):
        cmd = seq.update(Intent("PIVOT", speed=50, rotate=-100), t2 + k * 0.04, output_zero=True, v_meas=0.0)
    assert cmd == NativeCmd("N", speed=50, rotate=-100)


def test_stop_keeps_the_gear():
    seq = GearSequencer()
    t = 0.0
    for _ in range(30):
        t += 0.04
        seq.update(Intent("R", thr=20), t)
    assert seq.update(STOP, t + 0.04) == NativeCmd("R")


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok    {name}")
            except AssertionError as exc:
                failed += 1
                print(f"  FAIL  {name}: {exc}")
    sys.exit(1 if failed else 0)



def test_a_slow_move_still_moves():
    """Nav2 asking 0.1 m/s gave the PID a 0.36 km/h target it never broke away at: at least min_kmh."""
    kmh, _ = speed_steer(0.1, 0.0, 5.0, 2.0, min_kmh=0.8)
    assert kmh == pytest.approx(0.8)
    kmh, _ = speed_steer(-0.1, 0.0, 5.0, 2.0, min_kmh=0.8)
    assert kmh == pytest.approx(-0.8)
    assert speed_steer(0.0, 0.0, 5.0, 2.0, min_kmh=0.8)[0] == 0.0          # zero stays zero
    assert speed_steer(0.5, 0.0, 5.0, 2.0, min_kmh=0.8)[0] == pytest.approx(1.8)   # faster: as asked


def test_standing_still_reads_zero_so_the_gear_can_change():
    from ugv_drive.mixer import still
    assert still(0.04, 0.15) == 0.0        # the EKF at rest (2026-12-13): the Teensy shifts only at exactly 0
    assert still(0.0, 0.15) == 0.0
    assert still(0.8, 0.15) == 0.8         # a real (slow) move stays what it is
