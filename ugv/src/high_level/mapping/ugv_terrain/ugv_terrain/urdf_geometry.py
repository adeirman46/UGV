"""The vehicle's geometry, read from the URDF: one place for every number.

    from ugv_terrain.urdf_geometry import VehicleGeometry
    g = VehicleGeometry.from_xacro()          # the ugv_description URDF (or a path)
    g.T("livox_frame")                        # 4x4, base_link <- livox_frame
    g.self_box(margin=0.10)                   # the vehicle's extent: every collision box
    g.hull_box()                              # base_link's own box: what hides the ground
    g.lio_bridge()                            # the two static transforms FAST-LIO2 needs
    g.lidar_blind()                           # the farthest part of the vehicle the LiDAR sees

The terrain map node, fastlio2.sh (through ugv/tools/urdf/mount.py) and
test_geometry_consistency.py all read the mount from here, so moving a sensor
is one edit in ugv.urdf.xacro.

Pure numpy and xml: no ROS needed, except xacro to expand the .xacro file.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

BASE = "base_link"
# The MID-360's vertical field, in its OWN frame: -7 to +52 degrees.
MID360_FOV_DEG = (-7.0, 52.0)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF's rpy: fixed axes X, then Y, then Z, so R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def inverse(T: np.ndarray) -> np.ndarray:
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def quaternion(R: np.ndarray) -> Tuple[float, float, float, float]:
    """(x, y, z, w), w >= 0. Shepperd's method: stable for every rotation,
    including the 180-degree roll an upside-down LiDAR is."""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * math.sqrt(1.0 + t)
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = (s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = ((R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s)
    q = np.array(q, dtype=float)
    q /= np.linalg.norm(q)
    return tuple(float(v) for v in (-q if q[3] < 0 else q))


def _floats(text: Optional[str], n: int = 3) -> Tuple[float, ...]:
    return tuple(float(v) for v in text.split()) if text else (0.0,) * n


@dataclass
class Box:
    """A collision box: T maps box coordinates to base_link; size is full edges."""
    link: str
    T: np.ndarray
    size: np.ndarray

    def corners(self) -> np.ndarray:
        h = self.size / 2.0
        c = np.array([[sx * h[0], sy * h[1], sz * h[2]]
                      for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        return c @ self.T[:3, :3].T + self.T[:3, 3]

    def top_corners(self) -> np.ndarray:
        """The four corners of the face with the highest centre (base_link z)."""
        c = self.corners()
        return c[np.argsort(c[:, 2])[-4:]]


def default_xacro() -> str:
    """ugv_description's URDF: the installed share if ROS knows it, else the source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("ugv_description"), "urdf", "ugv.urdf.xacro")
        if os.path.isfile(p):
            return p
    except Exception:  # no ROS, or not built: the source tree is next door
        pass
    here = os.path.dirname(os.path.realpath(__file__))
    for up in (os.path.join(here, "..", ".."), os.path.join(here, "..", "..", "..", "..", "src", "high_level")):
        p = os.path.normpath(os.path.join(up, "description", "ugv_description", "urdf", "ugv.urdf.xacro"))
        if os.path.isfile(p):
            return p
    project = os.environ.get("UGV_PROJECT", "/workspace/ugv")
    return os.path.join(project, "src", "high_level", "description", "ugv_description", "urdf",
                        "ugv.urdf.xacro")


def expand_xacro(path: str, mappings: Optional[Dict[str, str]] = None) -> str:
    try:
        import xacro
        return xacro.process_file(path, mappings=mappings or {}).toxml()
    except ImportError:
        exe = shutil.which("xacro")
        if exe is None:
            raise RuntimeError("xacro is not installed here: source ROS 2, or run in the container")
        args = [exe, path] + [f"{k}:={v}" for k, v in (mappings or {}).items()]
        return subprocess.run(args, check=True, capture_output=True, text=True).stdout


class VehicleGeometry:
    def __init__(self, urdf_xml: str) -> None:
        root = ET.fromstring(urdf_xml)
        self._links = {l.get("name"): l for l in root.findall("link")}
        children: Dict[str, List[Tuple[str, np.ndarray]]] = {}
        parents = set()
        for j in root.findall("joint"):
            if j.get("type") not in ("fixed", None):
                continue        # moving joints have no fixed pose; this vehicle has none
            o = j.find("origin")
            T = transform(_floats(o.get("xyz")) if o is not None else (0, 0, 0),
                          _floats(o.get("rpy")) if o is not None else (0, 0, 0))
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            children.setdefault(parent, []).append((child, T))
            parents.add(child)
        if BASE not in self._links:
            raise ValueError(f"the URDF has no {BASE}")
        self._T: Dict[str, np.ndarray] = {BASE: np.eye(4)}
        stack = [BASE]
        while stack:
            p = stack.pop()
            for c, T in children.get(p, []):
                self._T[c] = self._T[p] @ T
                stack.append(c)
        self.boxes: List[Box] = []
        for name, link in self._links.items():
            if name not in self._T:
                continue
            for col in link.findall("collision"):
                box = col.find("geometry/box")
                if box is None:
                    continue
                o = col.find("origin")
                Tc = transform(_floats(o.get("xyz")) if o is not None else (0, 0, 0),
                               _floats(o.get("rpy")) if o is not None else (0, 0, 0))
                self.boxes.append(Box(name, self._T[name] @ Tc, np.array(_floats(box.get("size")))))

    @classmethod
    def from_xacro(cls, path: Optional[str] = None, mappings: Optional[Dict[str, str]] = None):
        return cls(expand_xacro(path or default_xacro(), mappings))

    # ── frames ──────────────────────────────────────────────────────────────

    def T(self, frame: str) -> np.ndarray:
        """base_link <- frame, 4x4."""
        if frame not in self._T:
            raise KeyError(f"no frame {frame!r} under {BASE} (have: {', '.join(sorted(self._T))})")
        return self._T[frame].copy()

    def ground_z(self) -> float:
        """The ground under the tracks, in base_link: base_footprint's z."""
        return float(self._T["base_footprint"][2, 3]) if "base_footprint" in self._T else 0.0

    def height_above_ground(self, frame: str) -> float:
        return float(self.T(frame)[2, 3] - self.ground_z())

    # ── the vehicle's extent ────────────────────────────────────────────────

    def self_box(self, margin: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
        """Axis-aligned box (base_link) around EVERY collision box: hull, tracks,
        hoop. The plan's self-filter crop box, from the model."""
        c = np.concatenate([b.corners() for b in self.boxes])
        return c.min(axis=0) - margin, c.max(axis=0) + margin

    def hull_box(self) -> Tuple[np.ndarray, np.ndarray]:
        """base_link's own collision box: the hull from the ground to the deck.
        Solid, so it is what hides the ground from a camera above it; the hoop's
        tubes are thin and do not."""
        own = [b for b in self.boxes if b.link == BASE]
        if not own:
            raise ValueError(f"{BASE} has no collision box")
        c = own[0].corners()
        return c.min(axis=0), c.max(axis=0)

    def top_height_above_ground(self) -> float:
        return float(self.self_box()[1][2] - self.ground_z())

    # ── the LiDAR ───────────────────────────────────────────────────────────

    def lio_bridge(self, imu_frame: str = "livox_imu", ground_frame: str = "base_footprint"):
        """The two static transforms that tie FAST-LIO2 to the vehicle.

        FAST-LIO2 publishes camera_init -> body, with body the MID-360's IMU and
        camera_init where that IMU was at the start. odom starts on the ground
        under the vehicle (REP-105), so

            odom -> camera_init   = ground <- IMU, at the start
            body -> base_link     = IMU <- base_link, always

        and the chain odom -> camera_init -> body -> base_link puts base_link at
        the ground-to-base offset when FAST-LIO2 has not moved yet. ROTATION
        INCLUDED: with the sensor upside down both carry a 180-degree roll, and a
        translation-only bridge would hang the whole map upside down.

        Returns ((xyz, quat_xyzw) odom->camera_init, (xyz, quat_xyzw) body->base_link).
        """
        T_base_imu = self.T(imu_frame)
        T_ground_base = inverse(self.T(ground_frame)) if ground_frame in self._T else np.eye(4)
        a = T_ground_base @ T_base_imu
        b = inverse(T_base_imu)
        return ((tuple(a[:3, 3]), quaternion(a[:3, :3])), (tuple(b[:3, 3]), quaternion(b[:3, :3])))

    def lidar_fov(self, lidar_frame: str = "livox_frame") -> Tuple[float, float]:
        """The MID-360's vertical field in the VEHICLE's frame, degrees (low, high).
        Upright -7..+52; upside down -52..+7."""
        up = self.T(lidar_frame)[:3, 2]          # the sensor's z axis, in base_link
        lo, hi = MID360_FOV_DEG
        return (-hi, -lo) if up[2] < 0 else (lo, hi)

    def lidar_blind(self, lidar_frame: str = "livox_frame", margin: float = 0.05) -> float:
        """FAST-LIO2's preprocess.blind for this mount: the farthest part of the
        vehicle the LiDAR can see, plus margin.

        FAST-LIO2 can only drop points by range (a sphere), so the sphere has to
        reach the farthest visible piece of the vehicle: the deck's far corners,
        seen from above. Points on the vehicle that stay are fatal to odometry —
        they move WITH the sensor, so they argue for "not moving" in every scan.
        Only the top faces count: from up on the hoop the deck hides the rest.
        """
        o = self.T(lidar_frame)[:3, 3]
        top = np.concatenate([b.top_corners() for b in self.boxes])
        return float(np.linalg.norm(top - o, axis=1).max() + margin)

    def lidar_nearest_ground(self, lidar_frame: str = "livox_frame") -> float:
        """Range at which the LiDAR's steepest downward ray meets level ground. A
        blind larger than this costs the nearest ring of ground."""
        lo, _ = self.lidar_fov(lidar_frame)
        h = self.height_above_ground(lidar_frame)
        return float(h / math.sin(math.radians(-lo))) if lo < 0 else float("inf")

    # ── the camera ──────────────────────────────────────────────────────────

    def camera_ground_from(self, camera_frame: str = "front_camera_optical_frame") -> float:
        """How far ahead of the VEHICLE's front the camera first sees the ground
        on the centreline, past the deck. Nothing nearer is visible to it."""
        o = self.T(camera_frame)[:3, 3]
        lo, hi = self.hull_box()
        front, deck = hi[0], hi[2]
        if o[2] <= deck:
            return 0.0
        slope = (o[2] - deck) / max(1e-6, front - o[0])
        return float((o[2] - self.ground_z()) / slope + o[0] - front)


def describe(g: VehicleGeometry) -> str:
    """A human summary, for mount.py report and the docs."""
    out = []
    gz = g.ground_z()
    for f in ("livox_frame", "livox_imu", "front_camera_optical_frame", "cctv_camera_link"):
        if f in g._T:
            T = g.T(f)
            r, p, y = (math.degrees(v) for v in _rpy(T[:3, :3]))
            out.append(f"{f:28s} x {T[0, 3]:+.3f}  y {T[1, 3]:+.3f}  z {T[2, 3]:+.3f}"
                       f"  ({T[2, 3] - gz:.3f} m above ground)  rpy {r:+.1f} {p:+.1f} {y:+.1f} deg")
    lo, hi = g.self_box()
    out.append(f"vehicle extent (base_link)   x {lo[0]:+.3f}..{hi[0]:+.3f}  y {lo[1]:+.3f}..{hi[1]:+.3f}"
               f"  z {lo[2]:+.3f}..{hi[2]:+.3f}  (top {hi[2] - gz:.3f} m above ground)")
    hlo, hhi = g.hull_box()
    out.append(f"hull / deck                  deck {hhi[2] - gz:.3f} m above ground")
    if "livox_frame" in g._T:
        flo, fhi = g.lidar_fov()
        out.append(f"LiDAR field (vehicle frame)  {flo:+.0f}..{fhi:+.0f} deg; ground from "
                   f"{g.lidar_nearest_ground():.2f} m range; farthest vehicle part "
                   f"{g.lidar_blind(margin=0.0):.2f} m -> blind {g.lidar_blind():.2f} m")
    if "front_camera_optical_frame" in g._T:
        out.append(f"camera sees the ground from  {g.camera_ground_from():.2f} m ahead of the vehicle's front"
                   " (the deck hides anything nearer)")
    return "\n".join(out)


def _rpy(R: np.ndarray) -> Tuple[float, float, float]:
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(R[2, 0]) < 0.999999:
        return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])
    return math.atan2(-R[1, 2], R[1, 1]), pitch, 0.0
