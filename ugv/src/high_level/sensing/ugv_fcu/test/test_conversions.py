"""The frame conversions, pinned to cases you can check standing by the vehicle.

    python3 -m pytest ugv/src/high_level/sensing/ugv_fcu/test -q
    python3 ugv/src/high_level/sensing/ugv_fcu/test/test_conversions.py   # no pytest

A frame error does not crash anything: robot_localization fuses a mirrored yaw
as happily as a right one, and the vehicle drives the wrong way with full
confidence. These are the tests that notice.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_fcu import conversions as cv  # noqa: E402


def _close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


def _rotate(q, v):
    """Rotate vector v by quaternion q (w, x, y, z)."""
    p = (0.0,) + tuple(v)
    qc = (q[0], -q[1], -q[2], -q[3])
    r = cv.quat_mul(cv.quat_mul(q, p), qc)
    return r[1:]


def test_body_velocity_forward_and_reverse():
    # Facing north (MAVLink identity), driving north at 1.5 m/s: forward +1.5.
    q = cv.attitude_ned_frd_to_enu_flu((1.0, 0.0, 0.0, 0.0))
    assert _close(cv.body_velocity_from_ned(1.5, 0.0, 0.0, q), (1.5, 0.0, 0.0), 1e-9)
    # Same heading, moving south: reversing reads negative.
    assert _close(cv.body_velocity_from_ned(-0.8, 0.0, 0.0, q), (-0.8, 0.0, 0.0), 1e-9)
    # Facing east (yaw 90 deg in NED), moving east at 2 m/s: forward; drifting north = to the left.
    q_e = cv.attitude_ned_frd_to_enu_flu(cv.quat_from_euler(0.0, 0.0, math.pi / 2))
    assert _close(cv.body_velocity_from_ned(0.3, 2.0, -0.1, q_e), (2.0, 0.3, 0.1), 1e-9)


def test_facing_north_level_is_yaw_90_in_enu():
    q = cv.attitude_ned_frd_to_enu_flu((1.0, 0.0, 0.0, 0.0))
    roll, pitch, yaw = cv.euler_from_quat(q)
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9
    assert abs(yaw - math.pi / 2) < 1e-9
    # and the vehicle's nose (FLU +x) points north (ENU +y)
    assert _close(_rotate(q, (1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))


def test_facing_east_is_yaw_0_in_enu():
    q_ned = cv.quat_from_euler(0.0, 0.0, math.pi / 2)        # NED yaw 90 = east
    q = cv.attitude_ned_frd_to_enu_flu(q_ned)
    assert abs(cv.euler_from_quat(q)[2]) < 1e-9
    assert _close(_rotate(q, (1.0, 0.0, 0.0)), (1.0, 0.0, 0.0))


def test_yaw_is_mirrored_and_offset():
    # NED heading psi (clockwise from north) -> ENU yaw pi/2 - psi
    for psi_deg in (-170, -45, 0, 30, 135, 179):
        psi = math.radians(psi_deg)
        q = cv.attitude_ned_frd_to_enu_flu(cv.quat_from_euler(0.0, 0.0, psi))
        yaw = cv.euler_from_quat(q)[2]
        expected = math.atan2(math.sin(math.pi / 2 - psi), math.cos(math.pi / 2 - psi))
        assert abs(math.atan2(math.sin(yaw - expected), math.cos(yaw - expected))) < 1e-9


def test_nose_up_pitch_keeps_its_sign():
    # Nose up is +pitch in FRD, and -pitch about FLU's +y (left) axis. Sign
    # conventions are exactly what goes wrong, so check it physically instead:
    # after the conversion the nose must point UP in ENU.
    q = cv.attitude_ned_frd_to_enu_flu(cv.quat_from_euler(0.0, math.radians(10), 0.0))
    nose = _rotate(q, (1.0, 0.0, 0.0))
    assert nose[2] > 0.17                                     # sin(10 deg) = 0.174


def test_right_side_down_roll():
    # Roll right (right side down) is +roll in FRD. The vehicle's LEFT side
    # (FLU +y) must then point UP.
    q = cv.attitude_ned_frd_to_enu_flu(cv.quat_from_euler(math.radians(15), 0.0, 0.0))
    left = _rotate(q, (0.0, 1.0, 0.0))
    assert left[2] > 0.25                                     # sin(15 deg) = 0.259


def test_at_rest_accel_is_plus_g_on_z():
    acc, gyr = cv.imu_from_highres(0.0, 0.0, -9.81, 0.0, 0.0, 0.0)
    assert _close(acc, (0.0, 0.0, 9.81))


def test_turning_left_is_positive_yaw_rate():
    # Turning left is a negative z rate in FRD (z down), positive in FLU.
    _, gyr = cv.imu_from_highres(0.0, 0.0, -9.81, 0.0, 0.0, -0.5)
    assert gyr[2] == 0.5


def test_scaled_imu_units():
    acc, gyr = cv.imu_from_scaled(0, 0, -1000, 0, 0, -500)
    assert abs(acc[2] - cv.GRAVITY) < 1e-9
    assert abs(gyr[2] - 0.5) < 1e-12


def test_gps_prefers_receiver_accuracy():
    fix = cv.gnss_from_gps_raw(3, -69351788, 1076502993, 700000, 120, 200, 17,
                               alt_ellipsoid_mm=705000, h_acc_mm=1500, v_acc_mm=3000)
    assert abs(fix.latitude - (-6.9351788)) < 1e-12
    assert abs(fix.longitude - 107.6502993) < 1e-12
    assert fix.altitude == 705.0                              # ellipsoid, not MSL
    assert fix.status == cv.STATUS_FIX
    assert fix.position_covariance_type == cv.COVARIANCE_TYPE_DIAGONAL_KNOWN
    assert abs(fix.position_covariance[0] - 2.25) < 1e-12     # 1.5 m squared
    assert abs(fix.position_covariance[8] - 9.0) < 1e-12


def test_gps_falls_back_to_hdop():
    fix = cv.gnss_from_gps_raw(3, 0, 0, 0, 150, 65535, 9, uere_m=3.0)
    assert fix.position_covariance_type == cv.COVARIANCE_TYPE_APPROXIMATED
    assert abs(fix.position_covariance[0] - (1.5 * 3.0) ** 2) < 1e-9
    assert fix.altitude == 0.0                                # MSL when no ellipsoid


def test_gps_no_fix_and_unknown_accuracy():
    fix = cv.gnss_from_gps_raw(1, 0, 0, 0, 65535, 65535, 255)
    assert fix.status == cv.STATUS_NO_FIX
    assert fix.position_covariance_type == cv.COVARIANCE_TYPE_UNKNOWN
    assert fix.satellites == 0                                # 255 = unknown


def test_rtk_is_gbas():
    assert cv.gnss_status_from_fix_type(6) == cv.STATUS_GBAS_FIX
    assert cv.gnss_status_from_fix_type(5) == cv.STATUS_GBAS_FIX
    assert cv.gnss_status_from_fix_type(4) == cv.STATUS_SBAS_FIX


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
