"""The port of the Raspberry Pi's listener.py must behave exactly like it.

    python3 -m pytest ugv/src/high_level/control/ugv_gcs_bridge/test -q
    python3 ugv/src/high_level/control/ugv_gcs_bridge/test/test_channels.py

`_legacy` below is listener.py's channel arithmetic, copied verbatim (globals
turned into a returned tuple, nothing else). Every test feeds both the same
packets and demands identical Teensy packets and MANUAL_CONTROL values.
"""

import itertools
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_gcs_bridge.channels import DriveCommand, from_twist, map_channels, parse_packet  # noqa: E402


def _legacy(pwm_values, current_gear, pan_angle=90.0, tilt_angle=90.0, is_firing=False, current_cam_index=0):
    """listener.py, lines 'if len(pwm_values) >= 9:' to 'broadcast_state_to_teensy()'."""
    ch1_steer_dn = pwm_values[0]
    ch2_throttle = pwm_values[1]
    ch4_steer_p = pwm_values[3]
    ch5_tilt = pwm_values[4]
    ch6_pan = pwm_values[5]
    ch7_gear = pwm_values[6]
    ch8_fire = pwm_values[7]
    ch9_cam = pwm_values[8]
    if ch7_gear < 1250:
        new_gear = "R"
    elif ch7_gear > 1750:
        new_gear = "D"
    else:
        new_gear = "N"
    if ch4_steer_p != 1500 or (ch1_steer_dn == 1500 and current_gear == "P" and ch7_gear == 1500):
        new_gear = "P"
    if new_gear != current_gear:
        current_gear = new_gear
    throttle = (ch2_throttle - 1500) // 5
    if current_gear == "P":
        steering = (ch4_steer_p - 1500) // 5
    else:
        steering = (ch1_steer_dn - 1500) // 5
    if current_gear in ("P", "N"):
        actual_throttle = 0
    elif current_gear == "R":
        actual_throttle = -abs(throttle) if throttle != 0 else 0
    elif current_gear == "D":
        actual_throttle = throttle
    else:
        actual_throttle = 0
    new_cam_index = 1 if ch9_cam > 1500 else 0
    if new_cam_index != current_cam_index:
        current_cam_index = new_cam_index
    pan_angle = max(0.0, min(180.0, (ch6_pan - 1000) * 180.0 / 1000.0))
    tilt_angle = max(0.0, min(180.0, (ch5_tilt - 1000) * 180.0 / 1000.0))
    is_firing = (ch8_fire > 1500)
    payload = f"G:{current_gear}|T:{actual_throttle}|S:{steering}|P:{pan_angle:.1f}|Ti:{tilt_angle:.1f}|F:{int(is_firing)}|C:{current_cam_index}"
    mav_throttle = max(-1000, min(1000, int(actual_throttle * 10)))
    mav_steering = max(-1000, min(1000, int(steering * 10)))
    return current_gear, payload, (mav_throttle, mav_steering, mav_throttle, mav_steering)


def _check(pwm, prev_gear):
    gear, payload, mc = _legacy(pwm, prev_gear)
    cmd = map_channels(pwm, DriveCommand(gear=prev_gear))
    assert cmd.gear == gear, (pwm, prev_gear, cmd.gear, gear)
    assert cmd.teensy_packet().decode() == payload, (pwm, cmd.teensy_packet(), payload)
    assert cmd.manual_control() == mc, (pwm, cmd.manual_control(), mc)


EDGES = [900, 1000, 1001, 1249, 1250, 1251, 1495, 1499, 1500, 1501, 1505, 1749, 1750, 1751, 2000, 2100]


def test_identical_on_every_edge_of_the_gear_and_sticks():
    for ch1, ch2, ch4, ch7 in itertools.product(EDGES, EDGES, (1499, 1500, 1501, 2000), EDGES):
        for prev in ("N", "D", "R", "P"):
            _check([ch1, ch2, 1500, ch4, 1500, 1500, ch7, 1000, 1000], prev)


def test_identical_on_random_packets():
    rng = random.Random(7)
    gear = "N"
    for _ in range(20000):
        pwm = [rng.choice((rng.randint(900, 2100), 1500)) for _ in range(12)]
        _check(pwm, gear)
        gear = map_channels(pwm, DriveCommand(gear=gear)).gear


def test_turret_fire_camera():
    cmd = map_channels([1500, 1500, 1500, 1500, 2000, 1000, 1500, 1600, 1600], DriveCommand())
    assert cmd.tilt_deg == 180.0 and cmd.pan_deg == 0.0 and cmd.fire and cmd.camera == 1


def test_short_packets_are_not_commands():
    assert map_channels([1500] * 8, DriveCommand()) is None


def test_parse_packet():
    assert parse_packet("V|1500,1600,1400\n") == ("V", [1500, 1600, 1400])
    assert parse_packet("R|1,2") == ("R", [1, 2])
    for junk in ("", "V", "X|1,2", "V|1,a", "hello"):
        assert parse_packet(junk) is None, junk


def test_stopped_holds_the_turret_and_releases_the_trigger():
    cmd = DriveCommand(gear="D", throttle=60, steering=-20, pan_deg=33.0, tilt_deg=120.0, fire=True, camera=1)
    s = cmd.stopped()
    assert (s.gear, s.throttle, s.steering, s.fire) == ("N", 0, 0, False)
    assert (s.pan_deg, s.tilt_deg, s.camera) == (33.0, 120.0, 1)
    assert s.manual_control() == (0, 0, 0, 0)


def test_twist_mapping():
    prev = DriveCommand(pan_deg=45.0, fire=True)
    fwd = from_twist(1.0, 0.0, prev, full_speed_m_s=2.0, full_yaw_rate_rad_s=1.0)
    assert (fwd.gear, fwd.throttle, fwd.steering, fwd.fire, fwd.pan_deg) == ("D", 50, 0, False, 45.0)
    back = from_twist(-0.5, 0.0, prev, 2.0, 1.0)
    assert (back.gear, back.throttle) == ("R", -25)
    left = from_twist(0.0, 0.5, prev, 2.0, 1.0)            # +w = left -> steering negative
    assert (left.gear, left.throttle, left.steering) == ("P", 0, -50)
    stop = from_twist(0.0, 0.0, prev, 2.0, 1.0)
    assert (stop.gear, stop.throttle, stop.steering) == ("N", 0, 0)
    fast = from_twist(9.0, -9.0, prev, 2.0, 1.0)
    assert (fast.throttle, fast.steering) == (100, 100)


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok    {name}")
            except AssertionError as exc:
                failed += 1
                print(f"  FAIL  {name} {exc}")
    sys.exit(1 if failed else 0)
