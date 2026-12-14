"""Overhead things: judged by their height, which the LiDAR measures (2026-12-13, the operator: "masa roof 0,
lihat dong ketinggiannya" - a roof is not 0, look at its height).

The VLM rates terrain: 0 drive on it .. 1 keep off. A roof, a ceiling, a beam is neither: the vehicle drives
UNDER it when it is high enough, and hits it when it is not. Cosmos-Reason2 gave the carport's "metal roof
structure" 0.0, which the overlay painted as ground to drive on. Here each label's height comes from the LiDAR
points that land in its SAM mask (projected with the camera's pose):

    overhead     all its points above the vehicle's clearance (the lowest 10 % of them): the vehicle passes
                 under; it paints nothing on the ground (not "drive on it", not "keep off")
    too low      an overhead thing with points below the clearance: risk 1.0, the vehicle would hit it
    unseen       an overhead word with no LiDAR points on it: the MID-360, upside down, sees at most ~7 deg
                 above its own height, so the roof right over the vehicle is out of its sight (2026-12-13: its
                 points above 2.4 m came from 3.6-32 m away, at the horizon; the roof's mask was far above).
                 Then the camera's geometry: a ray above the horizon goes up, so all of a mask that lies above
                 it (by min_elev_deg, for the camera's pitch error) is higher than the camera: "overhead,
                 above 2.0 m (camera)". Otherwise "overhead (height unseen)". Either way it paints no ground;
                 the terrain map's LiDAR geometry still makes a low one an obstacle where the LiDAR sees it

Any label measured entirely above the clearance counts as overhead (tree canopy, signs, wires), whatever its
words; a thing with points low down keeps its risk.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from .terrain_schema import GROUND_WORDS, Region

# Structures above, and the sky. Not "light" ("light grey gravel"), "cable" or "wire" (one lying on the road):
# a word here takes a label OFF the ground unless the LiDAR finds it low.
OVERHEAD_WORDS = frozenset("""
roof roofs rooftop ceiling ceilings canopy canopies awning awnings rafter rafters beam beams girder girders
truss trusses overhang overhangs eave eaves soffit sky clouds cloud
""".split())
_WORDS = re.compile(r"[a-z]+")


def is_overhead(label: str) -> bool:
    """A label naming something overhead (a roof, a beam), not the ground under or near it."""
    words = set(_WORDS.findall(label.lower()))
    return bool(words & OVERHEAD_WORDS) and not (words & GROUND_WORDS)


@dataclass
class Height:
    points: int             # LiDAR points that land in the label's mask
    low: float              # their 10th-percentile height above the ground (m)
    mid: float              # their median height


def label_heights(masks: Dict[str, np.ndarray], uv: np.ndarray, z: np.ndarray) -> Dict[str, Height]:
    """For each mask, the heights of the points whose pixels (uv: (N, 2) int, inside the image) fall in it."""
    out = {}
    for label, m in masks.items():
        if m is None or not len(uv):
            continue
        inside = m[uv[:, 1], uv[:, 0]]
        if inside.any():
            zz = z[inside]
            out[label] = Height(int(zz.size), float(np.percentile(zz, 10)), float(np.median(zz)))
    return out


@dataclass
class Judged:
    region: Optional[Region]   # what goes into the risk image; None: nothing (overhead, clear)
    note: str                  # for the operator: "" or "overhead 2.6 m", "1.9 m: too low", ...


def judge(region: Region, h: Optional[Height], clearance_m: float = 2.4, min_points: int = 20,
          above_m: Optional[float] = None) -> Judged:
    """A region as the risk image should use it, by its height. above_m: the camera's height when all of the
    region's mask lies above the horizon (min_elevation_deg), None otherwise."""
    measured = h is not None and h.points >= min_points
    if measured and h.low >= clearance_m:
        return Judged(None, f"overhead {h.low:.1f} m")
    if not is_overhead(region.label):
        return Judged(region, "")
    if measured:
        return Judged(Region(region.label, 1.0, False), f"{h.low:.1f} m: too low")
    if above_m is not None:
        return Judged(None, f"overhead, above {above_m:.1f} m (camera)")
    return Judged(None, "overhead (height unseen)")


def min_elevation_deg(mask: np.ndarray, fx: float, fy: float, cx: float, cy: float, R_ground_optical: np.ndarray,
                      stride: int = 4) -> Optional[float]:
    """The lowest elevation (degrees above horizontal, in the ground frame) of the rays through a mask's pixels:
    above 0, all of it is higher than the camera. R_ground_optical: optical (x right, y down, z ahead) ->
    ground frame."""
    vs, us = np.nonzero(mask[::stride, ::stride])
    if not len(vs):
        return None
    d = np.column_stack([(us * stride - cx) / fx, (vs * stride - cy) / fy, np.ones(len(vs))]) @ \
        np.asarray(R_ground_optical, float).T
    return float(np.degrees(np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1]))).min())


def project(points_cam: np.ndarray, fx: float, fy: float, cx: float, cy: float, shape: Tuple[int, int],
            body: bool) -> Tuple[np.ndarray, np.ndarray]:
    """Points in the camera's frame (N, 3) -> pixels (M, 2) int inside the image, and which of the N they are.
    body: the frame is x-ahead (the URDF's front_camera_optical_frame), not optical (z-ahead)."""
    p = np.asarray(points_cam, float).reshape(-1, 3)
    X, Y, Z = (-p[:, 1], -p[:, 2], p[:, 0]) if body else (p[:, 0], p[:, 1], p[:, 2])
    front = Z > 0.3
    zs = np.where(front, Z, 1.0)
    u = np.floor(fx * X / zs + cx).astype(int)
    v = np.floor(fy * Y / zs + cy).astype(int)
    h, w = shape
    ok = front & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    return np.column_stack([u[ok], v[ok]]), np.nonzero(ok)[0]
