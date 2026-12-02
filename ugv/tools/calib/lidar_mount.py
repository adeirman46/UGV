#!/usr/bin/env python3
"""How high is the LiDAR, and how is it tilted? Measured from the ground it sees.

    ./scripts/run/module/lidar.sh --mount-check          (starts the driver, then this)
    python3 ugv/tools/calib/lidar_mount.py --topic /livox/lidar --seconds 3

With the vehicle on LEVEL, open ground, the ground is a plane below the sensor.
Its distance is the sensor's height; its orientation is the sensor's tilt. Both
are compared with the URDF (ugv.urdf.xacro), and the values to put there are
printed: lidar_z, lidar_trim_roll_deg and lidar_trim_pitch_deg. Yaw — which way
the sensor faces about the vertical — cannot be seen in a flat floor, and is not
reported.

Works with the MID-360 either way up: the URDF says which way is down, so the
fit only accepts a plane on that side of the sensor. Needs the driver in
PointCloud2 mode (lidar.sh's default, not --for-lio). Points nearer than
FAST-LIO2's blind distance are the vehicle itself and are ignored.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "mapping", "ugv_terrain"))

from ugv_terrain.urdf_geometry import VehicleGeometry, inverse  # noqa: E402


def fit_plane(pts: np.ndarray, down: np.ndarray, tol: float = 0.03, iters: int = 400,
              max_tilt_deg: float = 25.0, seed: int = 0):
    """RANSAC: the plane with the most points within `tol`, whose normal is
    within max_tilt_deg of `down`. Returns (unit normal pointing DOWN from the
    sensor, distance from the sensor to the plane, inlier mask)."""
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    cos_max = math.cos(math.radians(max_tilt_deg))
    for _ in range(iters):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        if n @ down < 0:
            n = -n
        if n @ down < cos_max:
            continue
        d = n @ a
        inl = np.abs(pts @ n - d) < tol
        if inl.sum() > best_n:
            best, best_n = inl, inl.sum()
    if best is None:
        raise ValueError("no plane below the sensor: is it on open, level ground?")
    # Least squares on the inliers: the normal is the direction of least spread.
    q = pts[best]
    centre = q.mean(axis=0)
    n = np.linalg.svd(q - centre)[2][-1]
    if n @ down < 0:
        n = -n
    return n, float(n @ centre), best


def measure_mount(pts_lidar: np.ndarray, g: VehicleGeometry, lidar_frame: str = "livox_frame") -> dict:
    """Ground plane from a LiDAR scan in its own frame -> the mount's height and
    trims, against what the URDF says. The vehicle must be standing level."""
    T_base_lidar = g.T(lidar_frame)
    down_urdf = T_base_lidar[:3, :3].T @ np.array([0.0, 0.0, -1.0])     # down, in the sensor frame
    rng = np.linalg.norm(pts_lidar, axis=1)
    use = (rng > g.lidar_blind()) & (rng < 20.0) & (pts_lidar @ down_urdf > 0.5)
    pts = pts_lidar[use]
    if len(pts) < 200:
        raise ValueError(f"only {len(pts)} points below the sensor beyond the vehicle")
    n, dist, inl = fit_plane(pts, down_urdf)
    resid = float(np.sqrt(np.mean((pts[inl] @ n - dist) ** 2)))

    # The measured "down" in the mount's frame (before the flip): its tilt from
    # vertical IS the trim, in the URDF's convention R_trim = Ry(pitch) Rx(roll):
    #     R_trim^T (0, 0, -1) = (sin p, -sin r cos p, -cos r cos p)
    T_mount_lidar = inverse(g.T("livox_mount")) @ T_base_lidar if "livox_mount" in g._T else T_base_lidar
    d = T_mount_lidar[:3, :3] @ n
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, d[0]))))
    roll = math.degrees(math.atan2(-d[1], -d[2]))
    height = dist                                    # the sensor origin to the ground
    urdf_height = g.height_above_ground(lidar_frame)
    lidar_z_urdf = float(g.T("livox_mount")[2, 3]) if "livox_mount" in g._T else float(T_base_lidar[2, 3])
    return {
        "height": height, "urdf_height": urdf_height,
        "lidar_z": lidar_z_urdf + (height - urdf_height),
        "trim_roll_deg": roll, "trim_pitch_deg": pitch,
        "tilt_from_urdf_deg": math.degrees(math.acos(max(-1.0, min(1.0, float(n @ down_urdf))))),
        "inliers": int(inl.sum()), "points": int(len(pts)), "rms_m": resid,
    }


def report(m: dict) -> str:
    return "\n".join([
        f"ground plane: {m['inliers']} of {m['points']} points, {100 * m['rms_m']:.1f} cm rms",
        f"height above the ground   measured {m['height']:.3f} m   URDF {m['urdf_height']:.3f} m"
        f"   ({100 * (m['height'] - m['urdf_height']):+.1f} cm)",
        f"tilt against the URDF     {m['tilt_from_urdf_deg']:.2f} deg",
        "",
        "for ugv.urdf.xacro, if the vehicle was standing level:",
        f'  <xacro:property name="lidar_z"              value="{m["lidar_z"]:.3f}"/>',
        f'  <xacro:property name="lidar_trim_roll_deg"  value="{m["trim_roll_deg"]:.2f}"/>',
        f'  <xacro:property name="lidar_trim_pitch_deg" value="{m["trim_pitch_deg"]:.2f}"/>',
    ])


def _collect(topic: str, seconds: float) -> np.ndarray:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "mapping", "ugv_terrain"))
    from ugv_terrain.ros_convert import cloud_xyz

    rclpy.init()
    node = rclpy.create_node("ugv_lidar_mount_check")
    chunks, frames = [], set()

    def on_cloud(msg):
        frames.add(msg.header.frame_id)
        chunks.append(cloud_xyz(msg))
    node.create_subscription(PointCloud2, topic, on_cloud, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds + 10.0 and (not chunks or time.monotonic() - t0 < seconds):
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not chunks:
        raise RuntimeError(f"nothing on {topic} — is the driver up, in PointCloud2 mode?")
    print(f"{len(chunks)} scans from {topic} ({', '.join(sorted(frames))})")
    return np.concatenate(chunks)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/livox/lidar")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--urdf", default=None)
    args = ap.parse_args()
    g = VehicleGeometry.from_xacro(args.urdf)
    try:
        pts = _collect(args.topic, args.seconds)
        print(report(measure_mount(pts, g)))
    except (RuntimeError, ValueError) as exc:
        print(f"mount check: {exc}")
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
