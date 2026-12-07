"""MAVLink conventions -> ROS conventions. Pure functions, no ROS, no pymavlink.

PX4 and ArduPilot both speak in

    world  NED  (x north, y east, z down)
    body   FRD  (x forward, y right, z down)

and ROS (REP 103/105) speaks in

    world  ENU  (x east, y north, z up)
    body   FLU  (x forward, y left, z up)

Getting this wrong does not crash anything. A yaw that is mirrored or a quarter
turn out still fuses in robot_localization; the vehicle simply drives in the
wrong direction with full confidence. So every conversion here is a named
function with a test (test/test_conversions.py) that pins down a case you can
check by standing next to the vehicle: facing north, level, at rest.

Kept free of ROS and pymavlink so the tests and the probe tool run anywhere.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

Quat = Tuple[float, float, float, float]  # (w, x, y, z)
Vec3 = Tuple[float, float, float]

GRAVITY = 9.80665
_S = math.sqrt(0.5)

# Rotation taking NED-expressed vectors to ENU-expressed vectors: swap x/y,
# negate z. A half turn about the (1, 1, 0)/sqrt(2) axis.
Q_ENU_FROM_NED: Quat = (0.0, _S, _S, 0.0)
# Rotation taking FLU-expressed vectors to FRD-expressed vectors: a half turn
# about x. Its own inverse.
Q_FRD_FROM_FLU: Quat = (0.0, 1.0, 0.0, 0.0)


# ── quaternions ──────────────────────────────────────────────────────────────

def quat_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_normalize(q: Quat) -> Quat:
    n = math.sqrt(sum(c * c for c in q))
    if n < 1e-12:
        raise ValueError("zero quaternion")
    w, x, y, z = (c / n for c in q)
    # One canonical sign, so two equal rotations compare equal.
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    return (w, x, y, z)


def quat_from_euler(roll: float, pitch: float, yaw: float) -> Quat:
    """Z-Y-X (yaw, then pitch, then roll) — the aerospace order MAVLink uses."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def euler_from_quat(q: Quat) -> Vec3:
    """(roll, pitch, yaw), Z-Y-X. For tests and for humans reading a probe."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def attitude_ned_frd_to_enu_flu(q_ned_frd: Quat) -> Quat:
    """Body attitude as MAVLink reports it -> as ROS expects it.

    q_ned_frd rotates FRD body vectors into NED. The result rotates FLU body
    vectors into ENU:

        q_enu_flu = q_enu_ned * q_ned_frd * q_frd_flu

    Facing north and level, MAVLink says identity; ROS says yaw = +90 deg.
    """
    q = quat_mul(Q_ENU_FROM_NED, quat_mul(q_ned_frd, Q_FRD_FROM_FLU))
    return quat_normalize(q)


def body_velocity_from_ned(vn: float, ve: float, vd: float, q_enu_flu: Quat) -> Vec3:
    """The FCU's world velocity (NED, m/s) -> the vehicle's own: (forward, left, up), FLU.

    PX4's EKF2 velocity is the IMU integrated and held to the GNSS's Doppler
    velocity — the "speed from the V6X". Rotated by the vehicle's heading (yaw
    only: a tracked vehicle does not move sideways or up on its own, so the
    roll/pitch of a slope should not move speed between the axes), forward is
    the track speed with its SIGN: reversing reads negative, which the GNSS's
    own ground speed (unsigned) cannot tell."""
    e, n, u = ve, vn, -vd
    yaw = euler_from_quat(q_enu_flu)[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * e + s * n, -s * e + c * n, u)


def frd_to_flu(v: Vec3) -> Vec3:
    """A body-frame vector (rate, acceleration) from FRD to FLU."""
    x, y, z = v
    return (x, -y, -z)


def ned_to_enu(v: Vec3) -> Vec3:
    """A world-frame vector (velocity) from NED to ENU."""
    n, e, d = v
    return (e, n, -d)


# ── GNSS ─────────────────────────────────────────────────────────────────────

# sensor_msgs/NavSatStatus
STATUS_NO_FIX = -1
STATUS_FIX = 0
STATUS_SBAS_FIX = 1
STATUS_GBAS_FIX = 2
SERVICE_GPS = 1

# sensor_msgs/NavSatFix covariance types
COVARIANCE_TYPE_UNKNOWN = 0
COVARIANCE_TYPE_APPROXIMATED = 1
COVARIANCE_TYPE_DIAGONAL_KNOWN = 2

# GPS_FIX_TYPE
_FIX_TYPE_NAMES = {
    0: "no gps", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS",
    5: "RTK float", 6: "RTK fixed", 7: "static", 8: "PPP",
}

UINT16_MAX = 65535


def fix_type_name(fix_type: int) -> str:
    return _FIX_TYPE_NAMES.get(int(fix_type), f"type {fix_type}")


@dataclass
class GnssFix:
    """Everything a NavSatFix needs, already in its units."""

    latitude: float
    longitude: float
    altitude: float
    status: int
    service: int
    position_covariance: List[float] = field(default_factory=lambda: [0.0] * 9)
    position_covariance_type: int = COVARIANCE_TYPE_UNKNOWN
    # Not in NavSatFix, but worth carrying to diagnostics.
    fix_type: int = 0
    satellites: int = 0
    hdop: Optional[float] = None
    sigma_h: Optional[float] = None
    sigma_v: Optional[float] = None


def gnss_status_from_fix_type(fix_type: int) -> int:
    if fix_type < 2:
        return STATUS_NO_FIX
    if fix_type == 4:
        return STATUS_SBAS_FIX           # differential
    if fix_type in (5, 6, 8):
        return STATUS_GBAS_FIX           # RTK float/fixed, PPP
    return STATUS_FIX                    # 2D, 3D, static


def gnss_from_gps_raw(
    fix_type: int,
    lat_e7: int,
    lon_e7: int,
    alt_msl_mm: int,
    eph: int,
    epv: int,
    satellites: int,
    alt_ellipsoid_mm: int = 0,
    h_acc_mm: int = 0,
    v_acc_mm: int = 0,
    uere_m: float = 3.0,
) -> GnssFix:
    """GPS_RAW_INT -> NavSatFix fields.

    The receiver's own accuracy estimate (h_acc / v_acc, MAVLink 2 extension
    fields) is preferred when present: it knows about RTK, multipath and
    satellite geometry. HDOP x UERE is the fallback, and is marked APPROXIMATED
    so a consumer can tell the two apart.

    Altitude: NavSatFix wants height above the WGS84 ellipsoid. alt_ellipsoid
    is that; `alt` is above mean sea level, which differs by tens of metres
    (about +5 m around Bandung, -100 m in parts of the Indian Ocean). MSL is
    used only when the ellipsoid height is not sent.
    """
    status = gnss_status_from_fix_type(fix_type)
    alt_mm = alt_ellipsoid_mm if alt_ellipsoid_mm else alt_msl_mm
    hdop = eph / 100.0 if 0 < eph < UINT16_MAX else None
    vdop = epv / 100.0 if 0 < epv < UINT16_MAX else None

    cov = [0.0] * 9
    cov_type = COVARIANCE_TYPE_UNKNOWN
    sigma_h = sigma_v = None
    if h_acc_mm > 0:
        sigma_h = h_acc_mm / 1000.0
        sigma_v = v_acc_mm / 1000.0 if v_acc_mm > 0 else 2.0 * sigma_h
        cov_type = COVARIANCE_TYPE_DIAGONAL_KNOWN
    elif hdop is not None:
        sigma_h = hdop * uere_m
        sigma_v = (vdop if vdop is not None else 2.0 * hdop) * uere_m
        cov_type = COVARIANCE_TYPE_APPROXIMATED
    if sigma_h is not None:
        cov[0] = cov[4] = sigma_h * sigma_h
        cov[8] = sigma_v * sigma_v

    return GnssFix(
        latitude=lat_e7 * 1e-7,
        longitude=lon_e7 * 1e-7,
        altitude=alt_mm / 1000.0,
        status=status,
        service=SERVICE_GPS,
        position_covariance=cov,
        position_covariance_type=cov_type,
        fix_type=int(fix_type),
        satellites=int(satellites) if satellites != 255 else 0,
        hdop=hdop,
        sigma_h=sigma_h,
        sigma_v=sigma_v,
    )


# ── IMU ──────────────────────────────────────────────────────────────────────

def imu_from_highres(xacc: float, yacc: float, zacc: float,
                     xgyro: float, ygyro: float, zgyro: float) -> Tuple[Vec3, Vec3]:
    """HIGHRES_IMU (m/s^2, rad/s, FRD) -> (accel, gyro) in FLU.

    At rest and level, PX4 reports zacc = -9.81 (specific force points up,
    z points down). ROS expects +9.81 on z at rest, and that is what FLU gives.
    """
    return frd_to_flu((xacc, yacc, zacc)), frd_to_flu((xgyro, ygyro, zgyro))


def imu_from_scaled(xacc_mg: float, yacc_mg: float, zacc_mg: float,
                    xgyro_mrad: float, ygyro_mrad: float,
                    zgyro_mrad: float) -> Tuple[Vec3, Vec3]:
    """SCALED_IMU / RAW_IMU as ArduPilot sends them (mG, mrad/s, FRD)."""
    k_acc = GRAVITY / 1000.0
    k_gyr = 1.0 / 1000.0
    return imu_from_highres(xacc_mg * k_acc, yacc_mg * k_acc, zacc_mg * k_acc,
                            xgyro_mrad * k_gyr, ygyro_mrad * k_gyr, zgyro_mrad * k_gyr)


def diagonal_covariance(sigmas: Vec3) -> List[float]:
    sx, sy, sz = sigmas
    return [sx * sx, 0.0, 0.0, 0.0, sy * sy, 0.0, 0.0, 0.0, sz * sz]
