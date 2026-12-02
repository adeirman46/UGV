"""Which pixel sees which map cell: the lens, and what is in the way.

Array-module agnostic — numpy (the tests, a laptop) or CuPy (the node, where
elevation_mapping_cupy keeps the map on the GPU). Every function takes its
module from its array arguments.

Camera coordinates are OPTICAL: z forward, x right, y down. The URDF's
front_camera_optical_frame is x-forward despite its name; body_to_optical()
turns one into the other.
"""

from __future__ import annotations

import math
from typing import Sequence, Tuple

import numpy as np


def array_module(a):
    """numpy, or cupy if `a` lives on the GPU."""
    try:
        import cupy
        return cupy.get_array_module(a)
    except ImportError:  # pragma: no cover - numpy-only machine
        return np


def body_to_optical() -> np.ndarray:
    """x-forward/y-left/z-up -> z-forward/x-right/y-down, as a 4x4."""
    T = np.eye(4)
    T[:3, :3] = [[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]]
    return T


def project(C, K: Tuple[float, float, float, float], model: str = "plumb_bob",
            D: Sequence[float] = (), max_angle_deg: float = 95.0):
    """Camera OPTICAL coordinates (N x 3) -> pixel (u, v), and which points the
    lens actually images.

    The same models and coefficient order as OpenCV, so a calibration from
    camera.sh --calibrate (or camera_calibration, or cv2) drops straight in:

      plumb_bob / rational_polynomial   D = k1 k2 p1 p2 [k3 [k4 k5 k6]]
      equidistant (fisheye)             D = k1 k2 k3 k4, on the angle theta

    A distortion polynomial is fitted over the field the calibration saw and
    folds back beyond it, so a point far outside can land INSIDE the image. A
    point counts only where the model is still monotonic (and, for a fisheye,
    within max_angle_deg of the axis).
    """
    xp = array_module(C)
    fx, fy, cx, cy = (float(k) for k in K)
    x, y, z = C[:, 0], C[:, 1], C[:, 2]
    d = [float(v) for v in D]
    if model == "equidistant":
        k = (d + [0.0] * 4)[:4]
        rxy = xp.sqrt(x * x + y * y)
        theta = xp.arctan2(rxy, z)                       # 0 on the axis, pi/2 sideways

        def warp(t):
            t2 = t * t
            return t * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
        theta_d = warp(theta)
        scale = xp.where(rxy > 1e-9, theta_d / xp.maximum(rxy, 1e-9), 1.0)
        xd, yd = x * scale, y * scale
        ok = (theta <= math.radians(max_angle_deg)) & (warp(theta * 1.001 + 1e-6) > theta_d)
    else:
        k = (d + [0.0] * 8)[:8]                          # k1 k2 p1 p2 k3 k4 k5 k6
        front = z > 1e-3
        zc = xp.where(front, z, 1.0)
        a, b = x / zc, y / zc
        r2 = a * a + b * b

        def radial(q):
            return ((1 + k[0] * q + k[1] * q ** 2 + k[4] * q ** 3)
                    / (1 + k[5] * q + k[6] * q ** 2 + k[7] * q ** 3))
        rad = radial(r2)
        xd = a * rad + 2 * k[2] * a * b + k[3] * (r2 + 2 * a * a)
        yd = b * rad + k[2] * (r2 + 2 * b * b) + 2 * k[3] * a * b
        r2b = r2 * 1.002 + 1e-9                          # radius * ~1.001: still increasing?
        ok = front & (rad > 0) & (xp.sqrt(r2b) * radial(r2b) > xp.sqrt(r2) * rad)
    return fx * xd + cx, fy * yd + cy, ok


def segment_hits_box(o, p, lo, hi, eps: float = 1e-4):
    """Does the segment o -> p[i] pass through the axis-aligned box [lo, hi]?
    Slab test, vectorised: o is (3,), p is (N, 3); returns (N,) bool. The end
    points themselves do not count, so a cell ON the deck edge is not hidden by
    the deck it sits on."""
    xp = array_module(p)
    o, lo, hi = (xp.asarray(v, dtype=p.dtype) for v in (o, lo, hi))
    dvec = p - o
    small = xp.abs(dvec) < 1e-9
    inv = 1.0 / xp.where(small, 1.0, dvec)
    t1 = (lo - o) * inv
    t2 = (hi - o) * inv
    tlo = xp.minimum(t1, t2)
    thi = xp.maximum(t1, t2)
    # Parallel to a slab: no constraint if o is inside it, no hit if outside.
    inside = (o >= lo) & (o <= hi)
    tlo = xp.where(small, xp.where(inside, -xp.inf, xp.inf), tlo)
    thi = xp.where(small, xp.where(inside, xp.inf, -xp.inf), thi)
    t_enter = tlo.max(axis=1)
    t_exit = thi.min(axis=1)
    return (t_exit >= t_enter) & (t_exit > eps) & (t_enter < 1.0 - eps)


def nearest_per_block(u, v, dist, width: int, height: int, stride: int, tolerance: float):
    """A coarse z-buffer: of the points that land in each stride x stride pixel
    block, keep those within `tolerance` of the nearest. Keeps the far side of a
    log from inheriting the log's risk. Distance along the line of sight, not
    depth: a fisheye sees past 90 degrees, where depth is zero or negative."""
    xp = array_module(dist)
    wb = (width + stride - 1) // stride
    hb = (height + stride - 1) // stride
    block = (v.astype(xp.int64) // stride) * wb + (u.astype(xp.int64) // stride)
    zmin = xp.full((hb * wb,), xp.inf, dtype=dist.dtype)
    xp.minimum.at(zmin, block, dist)
    return dist <= zmin[block] + tolerance
