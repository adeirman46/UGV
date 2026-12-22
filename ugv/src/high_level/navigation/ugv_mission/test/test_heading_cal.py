"""ugv_mission/heading_cal.py: the operator's heading calibration, required before the vehicle drives itself.

    python3 -m pytest ugv/src/high_level/navigation/ugv_mission/test/test_heading_cal.py -q
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_mission.heading_cal import HeadingCal, angle_diff  # noqa: E402


def test_angle_diff_wraps():
    assert angle_diff(10, 350) == 20
    assert angle_diff(350, 10) == -20
    assert angle_diff(180, 0) == -180 or angle_diff(180, 0) == 180
    assert angle_diff(90, 90) == 0


def test_refused_until_calibrated():
    c = HeadingCal()
    assert not c.ok(0.0)
    assert "calibrate the heading first" in c.refusal(0.0)
    assert c.status(0.0, True)["state"] == "none" and c.status(0.0, True)["required"] is True


def test_ok_once_the_heading_holds_at_the_set_value():
    c = HeadingCal(tol_deg=10, hold_s=1.5, timeout_s=30)
    c.request(108.0, 0.0)
    c.update(157.0, 0.5)                      # PX4 not there yet
    assert c.state == "checking" and "still being checked" in c.refusal(0.5)
    c.update(110.0, 1.0)                      # within 10 deg
    c.update(109.0, 2.0)
    assert c.state == "checking"              # not 1.5 s yet
    c.update(108.5, 2.6)
    assert c.state == "ok" and c.ok(2.6) and c.refusal(2.6) == ""
    s = c.status(12.6, True)
    assert s["state"] == "ok" and s["yaw"] == 108.0 and s["age_s"] == 10 and abs(s["err"] - 0.5) < 1e-6


def test_across_north():
    c = HeadingCal(hold_s=1.0)
    c.request(-5.0, 0.0)                      # = 355
    assert c.yaw == 355.0
    c.update(2.0, 0.0)
    c.update(359.0, 1.2)
    assert c.ok(1.2)


def test_a_jump_out_of_tolerance_restarts_the_hold():
    c = HeadingCal(tol_deg=5, hold_s=1.0)
    c.request(90.0, 0.0)
    c.update(91.0, 0.0)
    c.update(120.0, 0.6)                      # a swing (the vehicle moved?)
    c.update(90.0, 0.8)
    assert c.state == "checking"
    c.update(90.0, 1.9)
    assert c.ok(1.9)


def test_fails_when_the_compass_does_not_follow():
    c = HeadingCal(tol_deg=10, timeout_s=30)
    c.request(108.0, 0.0)
    for t in range(0, 32):
        c.update(157.0, float(t))
    assert c.state == "failed" and "157" in c.why and "108" in c.why
    assert "failed" in c.refusal(32.0)


def test_fails_without_a_heading():
    c = HeadingCal(timeout_s=10)
    c.request(10.0, 0.0)
    c.update(None, 11.0)
    assert c.state == "failed" and "V6X" in c.why


def test_the_v6x_refusing_fails_at_once():
    c = HeadingCal()
    c.request(10.0, 0.0)
    c.fcu_said("accepted", "the V6X calibrates")
    assert c.state == "checking" and c.fcu == "the V6X calibrates"
    c.fcu_said("refused", "the V6X is ARMED: not now")
    assert c.state == "failed" and "ARMED" in c.why


def test_an_answer_with_no_request_is_ignored():
    c = HeadingCal()
    c.fcu_said("failed", "GPS required for mag quick cal")
    assert c.state == "none" and c.fcu == ""


def test_a_new_request_starts_over():
    c = HeadingCal(hold_s=0.0)
    c.request(10.0, 0.0)
    c.update(10.0, 0.0)
    assert c.ok(0.0)
    c.request(200.0, 5.0)
    assert c.state == "checking" and not c.ok(5.0)


def test_valid_s_expires_it():
    c = HeadingCal(hold_s=0.0, valid_s=60.0)
    c.request(10.0, 0.0)
    c.update(10.0, 0.0)
    assert c.ok(59.0) and not c.ok(61.0)
    assert c.status(61.0, True)["state"] == "expired" and "too old" in c.refusal(61.0)


def test_until_restart_by_default():
    c = HeadingCal(hold_s=0.0)
    c.request(10.0, 0.0)
    c.update(10.0, 0.0)
    assert c.ok(10 * 3600.0)


if __name__ == "__main__":
    import pytest
    raise SystemExit(pytest.main([__file__, "-q"]))
