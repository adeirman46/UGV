"""Stage D on elevation_mapping_cupy: the LiDAR height map, and the camera's
risk as one of its multi-modal (MEM) semantic layers — on the GPU.

    m = SemanticElevationMap(MapConfig())
    m.move_to(T_map_base)                                   # the map follows the vehicle
    m.input_scan(points_sensor, T_map_sensor, T_base_sensor, ground_z)
    m.input_risk(risk, (fx, fy, cx, cy), model, D, T_cam_map, occluder=(T_box_map, lo, hi))
    layers = m.layers()      # [ix, iy] numpy, NaN = unknown; m.origin(), m.n

elevation_mapping_cupy (ETH, vendored at the pin in
mapping/vendor/elevation_mapping.repos) is used AS A LIBRARY. What is its:

  * the height of every cell: the per-cell Kalman update with outlier gating,
    edge sharpening, ray-traced visibility cleanup and variance growth;
  * the map that scrolls with the robot (whole cells; the semantic layers move
    with it);
  * the semantic map and its EXPONENTIAL image fusion — the plan's MEM layer.

What is ours, and why:

  * The vehicle is cut out of every scan with a box from the URDF. Its only
    self-filter is a sphere around the sensor, and a sphere that clears a 2.4 m
    vehicle seen from its rear hoop also clears the ground beside it.
  * Canopy. A point is a branch if it is more than the vehicle's height above
    the ground of its cell — this scan's lowest point there, or the map's
    height there — or above a ceiling that rises with distance (terrain ahead
    may climb). Its own height filter measures that distance from the MAP
    ORIGIN (sqrt(x*x + y*y) in map coordinates), not from the sensor: it stops
    rejecting anything once the vehicle has driven away from where it started.
    So its filter is switched off and this one used.
  * Overhangs. Its visibility cleanup erases a cell when a ray passes below
    its height — right for a ghost left by someone walking past, wrong for a
    branch at hoop height with the ground visible under it, which is exactly
    what the vehicle must not drive into. So a return in that band is ALSO
    kept in an "overhang" layer (one of its semantic layers, so it scrolls
    with the map) that makes the cell lethal whatever the height says.
  * Which pixel sees which cell. Its image->cell kernel takes x from the map's
    ROW index while its point kernels put y there — semantics would land
    mirrored across the diagonal — it ignores lens distortion except radtan,
    and it cannot know the vehicle's own deck hides the ground ahead of the
    hoop. This projects through the calibrated lens (fisheye or pinhole),
    z-buffers, drops lines of sight through the hull, and hands the result to
    ITS fusion (SemanticMap.update_layers_image).

Its layout is kept internally: rows are y, columns x, a one-cell border.
layers() returns the interior as [ix, iy] (ros_convert's convention).
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

from ugv_terrain.cost import CostLimits, fuse, geometric_layers
from ugv_terrain.projection import nearest_per_block, project, segment_hits_box

# CuPy compiles its kernels at first use and caches them under ~/.cupy, which a
# fresh container does not keep: every start would recompile for seconds. The
# workspace's build volume survives, so the cache lives there when it exists.
if os.access("/workspace/ugv/build", os.W_OK):
    os.environ.setdefault("CUPY_CACHE_DIR", "/workspace/ugv/build/cupy_kernel_cache")

_HERE = os.path.dirname(os.path.realpath(__file__))
_VENDOR = os.path.realpath(os.path.join(_HERE, "..", "..", "vendor", "elevation_mapping_cupy",
                                        "elevation_mapping_cupy"))

# elevation_mapping_cupy's height filter: ITS parameter names, its node's
# core_param.yaml values unless said otherwise.
EMC_FIELDS = ("sensor_noise_factor", "mahalanobis_thresh", "outlier_variance", "time_variance",
              "time_interval", "max_variance", "initial_variance", "initialized_variance",
              "dilation_size", "wall_num_thresh", "max_ray_length", "cleanup_step",
              "cleanup_cos_thresh", "enable_edge_sharpen", "enable_visibility_cleanup",
              "enable_drift_compensation", "enable_overlap_clearance")


@dataclass
class MapConfig:
    resolution: float = 0.10
    size_m: float = 20.0                  # the plan: robot-centric, 20 x 20 m

    # ── elevation_mapping_cupy (EMC_FIELDS) ──────────────────────────────────
    sensor_noise_factor: float = 0.05     # point variance = factor * z_sensor^2
    mahalanobis_thresh: float = 2.0
    outlier_variance: float = 0.01
    time_variance: float = 0.0001         # added per update_variance() call
    time_interval: float = 0.1
    max_variance: float = 100.0
    initial_variance: float = 1000.0
    initialized_variance: float = 10.0
    dilation_size: int = 3
    wall_num_thresh: int = 20
    max_ray_length: float = 10.0
    cleanup_step: float = 0.1
    cleanup_cos_thresh: float = 0.1
    enable_edge_sharpen: bool = True
    enable_visibility_cleanup: bool = True
    # FAST-LIO2's z does not drift the way leg odometry does, and the
    # compensation shifts the WHOLE map to agree with one scan. Off.
    enable_drift_compensation: bool = False
    # One level, outdoors: nothing above or below to clear. Off.
    enable_overlap_clearance: bool = False

    # ── what a scan may contribute (ours) ────────────────────────────────────
    # base_link frame. The node replaces these with the URDF's collision boxes.
    self_box_min: Tuple[float, float, float] = (-1.33, -0.90, -0.25)
    self_box_max: Tuple[float, float, float] = (1.33, 0.90, 2.20)
    min_range_m: float = 0.6
    max_range_m: float = 18.0
    # Above the ground of its cell by more than this = a branch the vehicle
    # passes under. NEVER less than the vehicle's height (2.25 m to the top of
    # the rear hoop) + margin: anything lower would hit the hoop.
    canopy_clearance_m: float = 2.40
    # Where a cell's ground is unknown: the ceiling is canopy_clearance_m above
    # the ground under the vehicle, rising this steeply with distance.
    ceiling_slope_deg: float = 15.0

    # ── semantics (ours: the projection; the fusion is EMC's) ────────────────
    semantic_max_range_m: float = 15.0
    occlusion_tolerance_m: float = 0.6    # z-buffer slack
    zbuffer_stride_px: int = 4
    max_view_angle_deg: float = 95.0      # a fisheye's edge: beyond, no painting
    # EMC's exponential fusion starts every cell at 0. A second channel of ones
    # ("risk_seen") fused the same way gives the weight seen so far; risk / seen
    # is then the cell's average risk, and a cell counts once seen >= this.
    semantic_min_seen: float = 0.5
    # The preferred surface (the VLM's "preferred", e.g. the road), as ROAM does it (Miki et al., "Bridging
    # vision-language reasoning and learned control for legged navigation in the wild"): while the strip just
    # ahead of the hull is preferred, every seen cell that is not costs at least unpreferred_cost. The vehicle
    # keeps to the road where the route drawn from OSM and GPS runs a metre or two off it, onto the verge;
    # off the road nothing is added, so it can always get back. Not lethal: round an obstacle it may leave it.
    # 0 = off.
    unpreferred_cost: float = 0.5
    preferred_on_fraction: float = 0.5    # this much of the strip preferred: "on the preferred surface"
    preferred_strip_m: Tuple[float, float] = (0.5, 5.0)   # ahead of the hull's front: the camera on the hoop
                                          # cannot see the ground nearer than ~4 m (the deck); the map remembers

    # ── overhangs (ours) ─────────────────────────────────────────────────────
    # A return between a climbable step and the vehicle's height above its
    # cell's ground marks the cell lethal in the "overhang" layer. A scan that
    # sees the cell with nothing in that band fades the mark: x0.98 per scan is
    # a 3.4 s half-life at 10 Hz — a person who walked past clears, a branch the
    # non-repetitive MID-360 pattern hits every few scans stays.
    overhang_fade_per_scan: float = 0.98
    overhang_min: float = 0.5

    limits: CostLimits = field(default_factory=CostLimits)


def emc_config_dir() -> str:
    """elevation_mapping_cupy's config/core (weights.dat, plugin_config.yaml):
    installed, or the vendored source when the workspace is not sourced."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("elevation_mapping_cupy"), "config", "core")
    except Exception:
        return os.path.join(_VENDOR, "config", "core")


def _import_emc():
    try:
        from elevation_mapping_cupy import ElevationMap, Parameter
    except ImportError:
        if not os.path.isdir(_VENDOR):
            raise ImportError("elevation_mapping_cupy is not installed and not vendored: "
                              "./scripts/setup/assets/vendor_elevation_mapping.sh")
        sys.path.insert(0, _VENDOR)
        from elevation_mapping_cupy import ElevationMap, Parameter
    return ElevationMap, Parameter


class SemanticElevationMap:
    CHANNELS = ("risk", "risk_seen")      # fused from the camera, by its image fusion
    PREF_CHANNELS = ("preferred", "preferred_seen")   # the same way, when a preferred mask comes with it
    OVERHANG = "overhang"                  # written here, per scan

    def __init__(self, cfg: Optional[MapConfig] = None) -> None:
        import cupy as cp
        ElevationMap, Parameter = _import_emc()
        self.cp = cp
        self.cfg = cfg = cfg or MapConfig()
        conf = emc_config_dir()
        p = Parameter(use_chainer=False, weight_file=os.path.join(conf, "weights.dat"),
                      plugin_config_file=os.path.join(conf, "plugin_config.yaml"))
        p.resolution = float(cfg.resolution)
        p.map_length = float(cfg.size_m)
        for name in EMC_FIELDS:
            setattr(p, name, getattr(cfg, name))
        # Its point filters OFF — ours run before it (see the module docstring).
        p.min_valid_distance = float(cfg.min_range_m)
        p.max_height_range = 1.0e4
        p.ramped_height_range_a, p.ramped_height_range_b, p.ramped_height_range_c = 0.0, 0.0, 1.0e4
        p.subscriber_cfg = {}
        p.additional_layers = []
        p.fusion_algorithms = ["image_exponential"]
        p.image_channel_fusions = {"default": "exponential"}
        p.pointcloud_channel_fusions = {"default": "average"}
        p.update()
        self.param = p
        self.m = ElevationMap(p)
        for ch in self.CHANNELS + self.PREF_CHANNELS + (self.OVERHANG,):
            self.m.semantic_map.add_layer(ch)
        self.cells = int(self.m.cell_n)                 # with the one-cell border
        self.n = self.cells - 2                         # what is published
        self.res = float(self.m.resolution)
        c = self.cells
        # Cell centres relative to the map centre, in its layout (rows y, cols x).
        off = (cp.arange(c, dtype=cp.float32) + 0.5 - 0.5 * c) * self.res
        self._dx = cp.broadcast_to(off[None, :], (c, c))
        self._dy = cp.broadcast_to(off[:, None], (c, c))
        self.scans = 0
        self.on_preferred: Optional[float] = None    # set by layers(robot=...)

    # ── geometry ────────────────────────────────────────────────────────────

    def centre(self) -> np.ndarray:
        return self.cp.asnumpy(self.m.center).astype(np.float64)

    def origin(self) -> Tuple[float, float]:
        """Lower-left corner of the published (interior) grid, map frame."""
        cx, cy, _ = self.centre()
        return (cx + (1 - 0.5 * self.cells) * self.res, cy + (1 - 0.5 * self.cells) * self.res)

    def _flat_index(self, xy):
        """Map-frame xy (cupy, N x 2) -> flat index in its layout, and whether
        the point is inside the interior. The same arithmetic as its kernels."""
        cp = self.cp
        cx, cy = self.m.center[0], self.m.center[1]
        ix = cp.floor((xy[:, 0] - cx) / self.res + 0.5 * self.cells).astype(cp.int64)
        iy = cp.floor((xy[:, 1] - cy) / self.res + 0.5 * self.cells).astype(cp.int64)
        inside = (ix >= 1) & (ix < self.cells - 1) & (iy >= 1) & (iy < self.cells - 1)
        return cp.where(inside, iy * self.cells + ix, 0), inside

    def move_to(self, T_map_base: np.ndarray) -> None:
        """Scroll the map so the vehicle stays at its centre."""
        self.m.move_to(np.asarray(T_map_base[:3, 3], dtype=np.float32),
                       np.asarray(T_map_base[:3, :3], dtype=np.float32))

    def init_footprint(self, T_map_base: np.ndarray, lo_xy: Sequence[float], hi_xy: Sequence[float],
                       ground_z: float) -> int:
        """The ground under the tracks is the ground the vehicle stands on.
        Neither sensor can see it (the deck is in the way), and a vehicle that
        starts inside unknown cells starts with nowhere to go. Only cells with no
        height of their own are written. elevation_mapping_cupy's own
        initializer is not used: it goes through the same index arithmetic as
        the image kernel."""
        cp = self.cp
        T = np.linalg.inv(T_map_base)
        cx, cy, cz = (float(v) for v in self.centre())
        X = self._dx + cx
        Y = self._dy + cy
        bx = T[0, 0] * X + T[0, 1] * Y + T[0, 3]
        by = T[1, 0] * X + T[1, 1] * Y + T[1, 3]
        foot = (bx >= lo_xy[0]) & (bx <= hi_xy[0]) & (by >= lo_xy[1]) & (by <= hi_xy[1])
        with self.m.map_lock:
            em = self.m.elevation_map
            new = foot & (em[2] < 0.5)
            new[0, :] = new[-1, :] = False
            new[:, 0] = new[:, -1] = False
            em[0] = cp.where(new, ground_z - cz, em[0])
            em[1] = cp.where(new, cp.float32(self.cfg.initialized_variance), em[1])
            em[2] = cp.where(new, 1.0, em[2])
        return int(new.sum())

    def clear_footprint(self, T_map_base: np.ndarray, lo_xy: Sequence[float], hi_xy: Sequence[float],
                        ground_z: float, ring_m: float = 1.0):
        """The ground under the vehicle NOW is ground: the vehicle is standing on it. The cells under the hull
        get the height of the ground measured just around it (the median of a ring_m ring, so no step appears
        at the hull's edge; ground_z if the ring is unseen), and lose any overhang mark and camera risk.
        Neither sensor sees under the deck, so whatever a cell held when it was still ahead stayed there: a person
        walking past, a rider's leg, a noisy return became an obstacle INSIDE the vehicle once it drove onto it,
        and Smac refused to plan ("Start occupied", 2026-12-10).
        All on the GPU, nothing read back: a mask assignment or a count waits for the GPU to finish the scan in
        flight, and done that way every scan took 82 ms instead of 30. Returns the cells cleared, as a 0-d GPU
        array (reading it is what waits)."""
        cp = self.cp
        T = np.linalg.inv(T_map_base)
        cx, cy, cz = (float(v) for v in self.centre())
        X = self._dx + cx
        Y = self._dy + cy
        bx = T[0, 0] * X + T[0, 1] * Y + T[0, 3]
        by = T[1, 0] * X + T[1, 1] * Y + T[1, 3]
        inner = cp.zeros(bx.shape, dtype=cp.bool_)
        inner[1:-1, 1:-1] = True
        foot = (bx >= lo_xy[0]) & (bx <= hi_xy[0]) & (by >= lo_xy[1]) & (by <= hi_xy[1]) & inner
        near = (bx >= lo_xy[0] - ring_m) & (bx <= hi_xy[0] + ring_m) & (by >= lo_xy[1] - ring_m) & \
               (by <= hi_xy[1] + ring_m)
        clear = (bx >= lo_xy[0] - 0.2) & (bx <= hi_xy[0] + 0.2) & (by >= lo_xy[1] - 0.2) & (by <= hi_xy[1] + 0.2)
        sm = self.m.semantic_map
        with self.m.map_lock:
            em = self.m.elevation_map
            ring = near & ~clear & (em[2] > 0.5)
            measured = cp.nanmedian(cp.where(ring, em[0], cp.float32(cp.nan)))
            z = cp.where(ring.sum() >= 10, measured, cp.float32(ground_z - cz)).astype(cp.float32)
            em[0] = cp.where(foot, z, em[0])
            em[1] = cp.where(foot, cp.float32(self.cfg.initialized_variance), em[1])
            em[2] = cp.where(foot, cp.float32(1.0), em[2])
            for name in (self.OVERHANG,) + self.CHANNELS + self.PREF_CHANNELS:
                i = sm.layer_names.index(name)
                sm.semantic_map[i] = cp.where(foot, cp.float32(0.0), sm.semantic_map[i])
        return foot.sum()

    # ── LiDAR ───────────────────────────────────────────────────────────────

    def scan_mask(self, pts, T_map_sensor: np.ndarray, T_base_sensor: np.ndarray, ground_z: float):
        """Which points of a scan (N x 3, sensor frame, cupy) are terrain: not
        the vehicle, in range, below the canopy. Returns (mask, cells that had
        a point, cells that had an overhang) — the last two flat, its layout."""
        cp, cfg = self.cp, self.cfg
        r = cp.sqrt((pts * pts).sum(axis=1))
        keep = (r > cfg.min_range_m) & (r < cfg.max_range_m)

        Rb = cp.asarray(T_base_sensor[:3, :3], dtype=cp.float32)
        tb = cp.asarray(T_base_sensor[:3, 3], dtype=cp.float32)
        pb = pts @ Rb.T + tb
        lo = cp.asarray(cfg.self_box_min, dtype=cp.float32)
        hi = cp.asarray(cfg.self_box_max, dtype=cp.float32)
        keep &= ~((pb > lo) & (pb < hi)).all(axis=1)

        Rm = cp.asarray(T_map_sensor[:3, :3], dtype=cp.float32)
        tm = cp.asarray(T_map_sensor[:3, 3], dtype=cp.float32)
        pm = pts @ Rm.T + tm
        z = pm[:, 2]
        # The ceiling, around the SENSOR's xy (not the map origin's).
        dxy = cp.sqrt(((pm[:, :2] - tm[:2]) ** 2).sum(axis=1))
        keep &= z <= ground_z + cfg.canopy_clearance_m + math.tan(math.radians(cfg.ceiling_slope_deg)) * dxy

        # Canopy per cell: above the cell's ground by more than the clearance.
        # The ground is the lowest point of this scan in the cell, or the map's
        # height there if that is lower (the ground was seen before, the
        # branch is all this scan sees).
        idx, inside = self._flat_index(pm[:, :2])
        sel = keep & inside
        zmin = cp.full(self.cells * self.cells, cp.inf, dtype=cp.float32)
        cp.minimum.at(zmin, idx[sel], z[sel])
        em = self.m.elevation_map
        mapz = cp.where(em[2] > 0.5, em[0] + self.m.center[2], cp.inf).ravel()
        above = z - cp.minimum(zmin[idx], mapz[idx])
        keep &= ~inside | (above <= cfg.canopy_clearance_m)

        # Overhangs. One height per cell cannot hold a branch AND the ground
        # under it: fused together they come out half way, a 1.9 m branch as a
        # 0.9 m bump. Anything between a climbable step and the vehicle's height
        # above a cell's ground is something the vehicle hits, so it IS the
        # cell — the ground under it is dropped from this scan.
        step = cfg.limits.max_step_m
        band = keep & inside & (above > step)
        hit = cp.zeros(self.cells * self.cells, dtype=cp.bool_)
        hit[idx[band]] = True
        seen = cp.zeros(self.cells * self.cells, dtype=cp.bool_)
        seen[idx[keep & inside]] = True
        keep &= ~(inside & hit[idx] & (above <= step))
        return keep, seen, hit

    def input_scan(self, points_sensor, T_map_sensor: np.ndarray, T_base_sensor: np.ndarray,
                   ground_z: float) -> int:
        """One scan, in the sensor's frame. Returns the points that went in."""
        cp = self.cp
        pts = cp.asarray(points_sensor, dtype=cp.float32)
        if pts.shape[0] == 0:
            return 0
        keep, seen, hit = self.scan_mask(pts, T_map_sensor, T_base_sensor, ground_z)
        sm = self.m.semantic_map
        with self.m.map_lock:
            ov = sm.semantic_map[sm.layer_names.index(self.OVERHANG)]
            flat = ov.reshape(-1)
            flat *= cp.where(seen & ~hit, cp.float32(self.cfg.overhang_fade_per_scan), cp.float32(1.0))
            flat[hit] = 1.0
        pts = pts[keep]
        if pts.shape[0] == 0:
            return 0
        self.m.input_pointcloud(pts, ["x", "y", "z"],
                                np.asarray(T_map_sensor[:3, :3], dtype=np.float32),
                                np.asarray(T_map_sensor[:3, 3], dtype=np.float32), 0.0, 0.0)
        self.scans += 1
        return int(pts.shape[0])

    def update_variance(self) -> None:
        self.m.update_variance()

    def update_time(self) -> None:
        self.m.update_time()

    # ── camera ──────────────────────────────────────────────────────────────

    def correspondence(self, K, model: str, D: Sequence[float], T_cam_map: np.ndarray,
                       width: int, height: int, ground_z: Optional[float] = None,
                       occluder: Optional[Tuple[np.ndarray, Sequence[float], Sequence[float]]] = None):
        """For every cell: the pixel that sees it (u, v) and whether it does.
        In its layout, ready for SemanticMap.update_layers_image.

        Cells are projected (not pixels back-projected) because the map knows
        where the ground is: a cell lands on exactly the pixel that sees it, at
        its real height. A cell with no height yet (water returns nothing) is
        projected at `ground_z` — the ground under the vehicle — or skipped."""
        cp, cfg = self.cp, self.cfg
        c = self.cells
        em = self.m.elevation_map
        cx, cy, cz = self.m.center[0], self.m.center[1], self.m.center[2]
        valid = em[2] > 0.5
        Z = em[0] + cz
        if ground_z is not None:
            Z = cp.where(valid, Z, cp.float32(ground_z))
            usable = cp.ones((c, c), dtype=cp.bool_)
        else:
            usable = valid
        usable = usable.copy()
        usable[0, :] = usable[-1, :] = False
        usable[:, 0] = usable[:, -1] = False
        P = cp.stack([(self._dx + cx).ravel(), (self._dy + cy).ravel(), Z.ravel()], axis=1)

        T = cp.asarray(T_cam_map, dtype=cp.float32)
        C = P @ T[:3, :3].T + T[:3, 3]
        dist = cp.sqrt((C * C).sum(axis=1))
        u, v, ok = project(C, K, model, D, cfg.max_view_angle_deg)
        ok &= usable.ravel() & (dist > 0.3) & (dist < cfg.semantic_max_range_m)
        ok &= (u >= 0) & (u <= width - 1) & (v >= 0) & (v <= height - 1)
        if occluder is not None and bool(ok.any()):
            T_box_map, lo, hi = occluder
            Tn = np.asarray(T_cam_map, dtype=np.float64)
            cam = -(Tn[:3, :3].T @ Tn[:3, 3])                      # the camera's centre, map frame
            Tb = np.asarray(T_box_map, dtype=np.float64)
            o = Tb[:3, :3] @ cam + Tb[:3, 3]
            # A camera INSIDE the box would see every cell "through" it. That is
            # a geometry error (the URDF puts the camera in the hull), not a
            # reason to paint nothing — so the box is ignored, not obeyed.
            if not bool(((o > np.asarray(lo)) & (o < np.asarray(hi))).all()):
                pb = P @ cp.asarray(Tb[:3, :3], dtype=cp.float32).T + cp.asarray(Tb[:3, 3], dtype=cp.float32)
                ok &= ~segment_hits_box(o, pb, lo, hi)
        idx = cp.nonzero(ok)[0]
        vis = nearest_per_block(u[idx], v[idx], dist[idx], width, height,
                                cfg.zbuffer_stride_px, cfg.occlusion_tolerance_m)
        idx = idx[vis]
        valid_corr = cp.zeros(c * c, dtype=cp.bool_)
        valid_corr[idx] = True
        uv = cp.zeros((2, c * c), dtype=cp.float32)
        uv[0, idx] = u[idx]
        uv[1, idx] = v[idx]
        return uv.reshape(2, c, c), valid_corr.reshape(c, c)

    def input_risk(self, risk, K, model: str, D: Sequence[float], T_cam_map: np.ndarray,
                   ground_z: Optional[float] = None, occluder=None, preferred=None) -> int:
        """The risk image (H x W, 0..1) into the semantic layers, through
        elevation_mapping_cupy's exponential image fusion. T_cam_map is map ->
        camera OPTICAL frame. `preferred` (H x W, 1 = the preferred surface, 0 = not), from the same
        frame, goes in with it. Returns how many cells were updated."""
        cp = self.cp
        r = cp.asarray(risk, dtype=cp.float32)
        h, w = r.shape
        uv, valid = self.correspondence(K, model, D, T_cam_map, w, h, ground_z, occluder)
        n = int(valid.sum())
        if n == 0:
            return 0
        ones = cp.ones_like(r)
        channels = list(self.CHANNELS)
        if preferred is not None and tuple(preferred.shape) == (h, w):
            pf = (cp.asarray(preferred, dtype=cp.float32) >= 0.5).astype(cp.float32)
            image = cp.stack([r, ones, pf, ones])
            channels += list(self.PREF_CHANNELS)
        else:
            image = cp.stack([r, ones])
        with self.m.map_lock:
            self.m.semantic_map.update_layers_image(image, channels, uv, valid,
                                                    cp.float32(h), cp.float32(w))
        return n

    # ── layers ──────────────────────────────────────────────────────────────

    def _preferred_ahead(self, pref, pref_ok, T_map_base: np.ndarray, lo_xy: Sequence[float],
                         hi_xy: Sequence[float]) -> Optional[float]:
        """How much of the seen ground in the strip ahead of the hull (as wide as the hull, preferred_strip_m
        beyond its front) is preferred; None when too little of it has been seen to say."""
        cp, cfg = self.cp, self.cfg
        T = np.linalg.inv(T_map_base)
        cx, cy, _ = (float(v) for v in self.centre())
        X = self._dx[1:-1, 1:-1] + cx
        Y = self._dy[1:-1, 1:-1] + cy
        bx = T[0, 0] * X + T[0, 1] * Y + T[0, 3]
        by = T[1, 0] * X + T[1, 1] * Y + T[1, 3]
        a, b = cfg.preferred_strip_m
        strip = (bx >= hi_xy[0] + a) & (bx <= hi_xy[0] + b) & (by >= lo_xy[1]) & (by <= hi_xy[1]) & pref_ok
        n = int(strip.sum())
        if n < 30:
            return None
        return float(cp.where(strip, pref >= 0.5, False).sum()) / n

    def layers(self, on_gpu: bool = False, robot=None) -> Dict[str, object]:
        """Every layer of the published grid, [ix, iy], NaN = unknown:
        elevation, variance, risk, preferred (0..1), slope, step, roughness, geometric_cost,
        overhang (0/1), cost. robot = (T_map_base, hull lo_xy, hull hi_xy): with it, the preferred-surface
        cost (MapConfig.unpreferred_cost); self.on_preferred says how much of the strip ahead was."""
        cp, cfg = self.cp, self.cfg
        sm = self.m.semantic_map
        with self.m.map_lock:
            em = self.m.elevation_map[:, 1:-1, 1:-1].copy()
            cz = self.m.center[2].copy()
            risk_sum = sm.semantic_map[sm.layer_names.index("risk"), 1:-1, 1:-1].copy()
            seen = sm.semantic_map[sm.layer_names.index("risk_seen"), 1:-1, 1:-1].copy()
            ov = sm.semantic_map[sm.layer_names.index(self.OVERHANG), 1:-1, 1:-1].copy()
            pref_sum = sm.semantic_map[sm.layer_names.index("preferred"), 1:-1, 1:-1].copy()
            pref_seen = sm.semantic_map[sm.layer_names.index("preferred_seen"), 1:-1, 1:-1].copy()
        valid = em[2] > 0.5
        nan = cp.float32(np.nan)
        elev = cp.where(valid, em[0] + cz, nan)
        risk_ok = seen >= cfg.semantic_min_seen
        risk = cp.where(risk_ok, risk_sum / cp.maximum(seen, 1e-6), nan)
        geo = geometric_layers(elev, valid, self.res, cfg.limits)
        cost = fuse(geo["geometric_cost"], valid, cp.nan_to_num(risk, nan=0.0), risk_ok, cfg.limits)
        overhang = ov >= cfg.overhang_min
        cost = cp.where(overhang, cp.float32(1.0), cost)
        pref_ok = pref_seen >= cfg.semantic_min_seen
        pref = cp.where(pref_ok, pref_sum / cp.maximum(pref_seen, 1e-6), nan)
        self.on_preferred = None
        if robot is not None and cfg.unpreferred_cost > 0:
            self.on_preferred = self._preferred_ahead(pref, pref_ok, *robot)
            if self.on_preferred is not None and self.on_preferred >= cfg.preferred_on_fraction:
                off_it = valid & pref_ok & (pref < 0.5)
                cost = cp.where(off_it, cp.maximum(cost, cp.float32(cfg.unpreferred_cost)), cost)
        out = {"elevation": elev, "variance": cp.where(valid, em[1], nan), "risk": risk, "preferred": pref,
               **geo, "overhang": overhang.astype(cp.float32), "cost": cost}
        if on_gpu:
            return {k: v.T for k, v in out.items()}
        return {k: cp.asnumpy(v.T) for k, v in out.items()}
