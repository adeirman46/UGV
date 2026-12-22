"""Dead reckoning (no FAST-LIO2): standing still stays still, driving adds up along the heading."""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_localization.dead_reckoning import DeadReckoning, yaw_of  # noqa: E402


def _run(dr, t0, t1, dt=0.02, v=None, thr=None, dash=None):
    t = t0
    while t < t1 - 1e-9:
        t += dt
        if v is not None:
            dr.speed(v(t) if callable(v) else v, t)
        if thr is not None:
            dr.throttle(thr, t)
        if dash is not None and int(t * 10) % 10 == 0:
            dr.dashboard(dash, t)
        dr.step(t)
    return t


def test_parked_with_gnss_noise_does_not_move():
    """2026-12-13 under the carport: the V6X said 0.2-0.66 km/h forward while parked."""
    dr = DeadReckoning()
    dr.heading(0.3)
    _run(dr, 0.0, 60.0, v=lambda t: 0.18 * math.sin(t), thr=0.0, dash=0.0)
    assert dr.x == 0.0 and dr.y == 0.0 and dr.v == 0.0


def test_driving_adds_up_along_the_heading():
    dr = DeadReckoning()
    dr.heading(math.pi / 2)                               # north
    _run(dr, 0.0, 10.0, v=1.0, thr=20.0)
    assert abs(dr.x) < 1e-6
    assert 9.4 < dr.y < 10.0                              # 10 m less the low-pass's start
    dr.heading(0.0)                                       # east
    _run(dr, 10.0, 15.0, v=1.0, thr=20.0)
    assert 4.7 < dr.x < 5.1


def test_it_coasts_briefly_then_stops():
    dr = DeadReckoning(hold_s=1.5)
    dr.heading(0.0)
    _run(dr, 0.0, 5.0, v=1.0, thr=20.0)
    x = dr.x
    _run(dr, 5.0, 6.0, v=0.5)                             # throttle off: still rolling, the V6X says so
    assert dr.x > x
    x = dr.x
    _run(dr, 6.0, 20.0, v=0.3)                            # 1.5 s on: stopped, whatever the GNSS says
    assert dr.x - x < 0.5 and dr.v == 0.0


def test_the_dashboard_alone_says_it_moves():
    dr = DeadReckoning()
    dr.heading(0.0)
    _run(dr, 0.0, 5.0, v=1.0, dash=3.0)
    assert dr.x > 4.0


def test_nonsense_speeds_are_ignored():
    dr = DeadReckoning()
    dr.heading(0.0)
    _run(dr, 0.0, 2.0, v=500.0, thr=20.0)
    assert dr.x == 0.0


def test_driving_fast_is_followed():
    """2026-12-22: the console's sticks may go to 30 km/h. Above 14.4 km/h the speed froze (max_speed 4 m/s): the
    vehicle fell behind on the map and the drive Teensy's 30 km/h limit never saw it."""
    for dash in (28.0, 22.0, None):                       # the dashboard agrees; lags a little; is silent
        dr = DeadReckoning()
        dr.heading(0.0)
        t = _run(dr, 0.0, 3.0, v=1.5, thr=30.0, dash=None if dash is None else 5.0)
        x = dr.x
        _run(dr, t, t + 10.0, v=8.0, thr=100.0, dash=dash)
        assert abs(dr.v * 3.6 - 28.8) < 0.1, (dash, dr.v * 3.6)
        assert 70.0 < dr.x - x < 80.5, (dash, dr.x - x)


def test_a_gnss_jump_is_not_driving_fast():
    """At 5 km/h by a building the V6X jumps to 35 km/h: the dashboard says 5, the speed stays where it was."""
    dr = DeadReckoning()
    dr.heading(0.0)
    t = _run(dr, 0.0, 5.0, v=1.5, thr=30.0, dash=5.0)
    x = dr.x
    t = _run(dr, t, t + 3.0, v=9.7, thr=30.0, dash=5.0)
    assert abs(dr.v - 1.5) < 0.05 and dr.x - x < 5.0, (dr.v, dr.x - x)
    _run(dr, t, t + 1.0, v=1.4, thr=30.0, dash=5.0)       # over: the readings count again
    assert abs(dr.v - 1.4) < 0.05


def test_yaw_from_a_quaternion():
    a = 0.7
    assert abs(yaw_of(0.0, 0.0, math.sin(a / 2), math.cos(a / 2)) - a) < 1e-9



def test_climbing_a_slope_adds_height_not_distance():
    dr = DeadReckoning()
    dr.heading(0.0, pitch=-math.radians(10))               # nose up 10 deg
    _run(dr, 0.0, 10.0, v=1.0, thr=20.0)
    assert 1.5 < dr.z < 1.8 and 9.2 < dr.x < 9.9           # ~sin(10) and ~cos(10) of the ~9.7 m driven
