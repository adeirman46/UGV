"""A robot-centric semantic elevation map on the GPU. PyTorch, no ROS.

    tm = TerrainMap(TerrainConfig(), device="cuda")
    tm.recenter(x, y)
    tm.integrate_scan(points_base, T_map_base, lidar_in_base, now)
    tm.integrate_semantics(risk_image, K, T_cam_map, now)
    layers = tm.compute(now)     # elevation, slope, step, roughness, geometric, semantic, cost

Stage D of the plan, with its rules as code:

  * Final cost = max(geometric, semantic). Geometry stops collisions; semantics
    catches what a LiDAR cannot see — water, mud, grass hiding rocks.
  * The semantic layer can only ADD cost. A VLM that calls a log "trail" cannot
    make the log's cell cheaper than its height already made it.
  * No LiDAR return is UNKNOWN, not free. Still water often returns nothing.
    A cell with no geometry stays unknown unless the camera says it is a hazard,
    in which case it takes the hazard's cost.
  * Canopy is not an obstacle: points far above the lowest point in their cell
    are branches the vehicle passes under.
  * The vehicle does not map itself: a box around the hull and roll bars is
    cut from every scan.

Why not elevation_mapping_cupy, which the plan names: its ROS 2 (Jazzy) branch
documents CUDA 12 CuPy on x86 and says nothing about aarch64 or Blackwell, and
it takes semantics only as point-cloud channels. This keeps the same layer
structure in ~400 lines of torch that run on the GB10 today, and swapping to it
later changes the node, not the topics.

Grid convention: tensors are [ix, iy], ix along +x of the map frame, cell (0, 0)
at the lower-left corner `origin`. NaN marks an unknown cell in every layer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import torch
import torch.nn.functional as F


@dataclass
class TerrainConfig:
    resolution: float = 0.10            # m per cell
    size_m: float = 24.0                # square, centred on the vehicle

    # ── what a scan may contribute (base_link frame) ─────────────────────────
    # The hull, tracks and BOTH roll-bar hoops, with margin. 2.45 x 1.59 x 1.12 m
    # measured; the hoops reach ~1.45 m above base_link.
    self_box_min: Tuple[float, float, float] = (-1.40, -0.95, -0.40)
    self_box_max: Tuple[float, float, float] = (1.40, 0.95, 1.60)
    min_range_m: float = 0.6
    max_range_m: float = 18.0
    # Absolute ceiling above base_link: anything higher is canopy, whatever else.
    max_height_above_base_m: float = 3.0
    # Per-cell: points more than this above the LOWEST point of their cell, in
    # the same scan, are branches. 1.12 m of vehicle + roll bars + margin.
    canopy_clearance_m: float = 1.7

    # ── fusing heights over time (a 1-D Kalman filter per cell) ──────────────
    sensor_sigma_m: float = 0.03                # MID-360 range noise, near
    sigma_per_metre: float = 0.003              # grows with range (beam footprint, angle)
    outlier_gate_sigma: float = 4.0             # innovation beyond this resets the cell
    process_sigma_m_per_sqrt_s: float = 0.02    # odometry drift; old cells lose confidence
    max_sigma_m: float = 0.4                    # beyond this a cell is unknown again

    # ── the vehicle's limits -> geometric cost ───────────────────────────────
    max_slope_deg: float = 25.0                 # lethal above this (pitch/roll limit)
    slope_window_cells: int = 2               # 5x5 smoothing before the gradient
    max_step_m: float = 0.20                    # lethal step within a 3x3 window
    max_roughness_m: float = 0.08               # lethal residual roughness (std)
    roughness_window_cells: int = 2
    cost_exponent: float = 2.0                  # cost = ratio^2: half the limit costs 0.25

    # ── semantics ────────────────────────────────────────────────────────────
    semantic_max_range_m: float = 15.0
    semantic_alpha: float = 0.5                 # EMA weight of a new observation
    semantic_forget_s: float = 30.0             # unseen this long -> forgotten
    occlusion_tolerance_m: float = 0.6          # z-buffer slack
    zbuffer_stride_px: int = 4
    # A cell with NO geometry takes its semantic cost only when the camera calls
    # it a hazard at least this bad (water); otherwise it stays unknown.
    semantic_unknown_threshold: float = 0.7

    @property
    def cells(self) -> int:
        return int(round(self.size_m / self.resolution))


class TerrainMap:
    def __init__(self, cfg: TerrainConfig, device: str = "cuda") -> None:
        self.cfg = cfg
        self.device = torch.device(device)
        n = cfg.cells
        self.n = n
        nan = float("nan")
        kw = dict(device=self.device, dtype=torch.float32)
        self.elev = torch.full((n, n), nan, **kw)
        self.var = torch.full((n, n), nan, **kw)
        self.t_geo = torch.full((n, n), -1e9, **kw)
        self.sem = torch.full((n, n), nan, **kw)
        self.t_sem = torch.full((n, n), -1e9, **kw)
        # Lower-left corner of cell (0, 0), always a multiple of the resolution so
        # cells line up across recentres and nothing is ever resampled.
        self.origin = torch.zeros(2, dtype=torch.float64)
        self._centre_idx: Optional[Tuple[int, int]] = None
        self._t_decay: Optional[float] = None

    # ── geometry of the grid ────────────────────────────────────────────────

    def recenter(self, x: float, y: float) -> None:
        """Keep the vehicle in the middle. Whole-cell shifts only: data is moved,
        never interpolated, and the strip that scrolls in is unknown."""
        res = self.cfg.resolution
        cx, cy = int(math.floor(x / res)), int(math.floor(y / res))
        if self._centre_idx is None:
            self._centre_idx = (cx, cy)
        dx, dy = cx - self._centre_idx[0], cy - self._centre_idx[1]
        if dx or dy:
            for name in ("elev", "var", "sem"):
                setattr(self, name, _shift(getattr(self, name), -dx, -dy, float("nan")))
            for name in ("t_geo", "t_sem"):
                setattr(self, name, _shift(getattr(self, name), -dx, -dy, -1e9))
            self._centre_idx = (cx, cy)
        half = self.n // 2
        self.origin = torch.tensor([(cx - half) * res, (cy - half) * res], dtype=torch.float64)

    def cell_centres(self) -> Tuple[torch.Tensor, torch.Tensor]:
        res = self.cfg.resolution
        i = torch.arange(self.n, device=self.device, dtype=torch.float32)
        xs = float(self.origin[0]) + (i + 0.5) * res
        ys = float(self.origin[1]) + (i + 0.5) * res
        return torch.meshgrid(xs, ys, indexing="ij")

    def _index(self, xy: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        res = self.cfg.resolution
        ix = torch.floor((xy[:, 0] - float(self.origin[0])) / res).long()
        iy = torch.floor((xy[:, 1] - float(self.origin[1])) / res).long()
        return ix, iy

    # ── LiDAR ───────────────────────────────────────────────────────────────

    def integrate_scan(self, pts_base: torch.Tensor, T_map_base: torch.Tensor,
                       lidar_in_base: Tuple[float, float, float], now: float) -> int:
        """One scan, points in base_link. Returns how many points were used."""
        cfg = self.cfg
        self._decay(now)
        p = pts_base.to(self.device, torch.float32)
        p = p[torch.isfinite(p).all(dim=1)]

        # Range from the LiDAR, and the vehicle's own body.
        rng = torch.linalg.norm(p - torch.tensor(lidar_in_base, device=self.device), dim=1)
        lo = torch.tensor(cfg.self_box_min, device=self.device)
        hi = torch.tensor(cfg.self_box_max, device=self.device)
        on_self = ((p >= lo) & (p <= hi)).all(dim=1)
        keep = (rng >= cfg.min_range_m) & (rng <= cfg.max_range_m) & ~on_self
        p, rng = p[keep], rng[keep]

        T = T_map_base.to(self.device, torch.float32)
        pw = p @ T[:3, :3].T + T[:3, 3]
        robot_z = float(T[2, 3])
        keep = pw[:, 2] <= robot_z + cfg.max_height_above_base_m
        ix, iy = self._index(pw[:, :2])
        keep &= (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        pw, rng, ix, iy = pw[keep], rng[keep], ix[keep], iy[keep]
        if pw.shape[0] == 0:
            return 0
        lin = ix * self.n + iy
        z = pw[:, 2]
        nn = self.n * self.n

        # Canopy: drop points far above their cell's lowest return this scan.
        cell_min = torch.full((nn,), float("inf"), device=self.device)
        cell_min = cell_min.scatter_reduce(0, lin, z, reduce="amin")
        under = z <= cell_min[lin] + cfg.canopy_clearance_m
        lin, z, rng = lin[under], z[under], rng[under]

        # One measurement per cell: the HIGHEST kept point (an obstacle must not
        # be averaged into the ground), with the noise of the NEAREST point.
        meas = torch.full((nn,), float("-inf"), device=self.device).scatter_reduce(
            0, lin, z, reduce="amax")
        rmin = torch.full((nn,), float("inf"), device=self.device).scatter_reduce(
            0, lin, rng, reduce="amin")
        hit = torch.isfinite(meas)
        sig = cfg.sensor_sigma_m + cfg.sigma_per_metre * rmin
        mvar = sig * sig

        e = self.elev.view(-1)
        v = self.var.view(-1)
        known = torch.isfinite(e)
        innov = meas - e
        S = v + mvar
        gate = innov.abs() > cfg.outlier_gate_sigma * torch.sqrt(S)
        # New cells, and cells whose height changed beyond any doubt (something
        # arrived, or left), take the measurement outright; the rest are fused.
        reset = hit & (~known | gate)
        fuse = hit & known & ~gate
        K = torch.where(fuse, v / S, torch.zeros_like(v))
        new_e = torch.where(reset, meas, torch.where(fuse, e + K * innov, e))
        new_v = torch.where(reset, mvar, torch.where(fuse, (1 - K) * v, v))
        self.elev = new_e.view(self.n, self.n)
        self.var = new_v.view(self.n, self.n)
        self.t_geo = torch.where(hit.view(self.n, self.n),
                                 torch.full_like(self.t_geo, now), self.t_geo)
        return int(z.shape[0])

    def _decay(self, now: float) -> None:
        """Old heights lose confidence, then are forgotten."""
        if self._t_decay is None:
            self._t_decay = now
            return
        dt = max(0.0, now - self._t_decay)
        self._t_decay = now
        q = self.cfg.process_sigma_m_per_sqrt_s
        self.var = self.var + q * q * dt
        lost = self.var > self.cfg.max_sigma_m ** 2
        if lost.any():
            self.elev = torch.where(lost, torch.full_like(self.elev, float("nan")), self.elev)
            self.var = torch.where(lost, torch.full_like(self.var, float("nan")), self.var)

    # ── camera ──────────────────────────────────────────────────────────────

    def integrate_semantics(self, risk: torch.Tensor, K: Tuple[float, float, float, float],
                            T_cam_map: torch.Tensor, now: float,
                            ground_z: Optional[float] = None) -> int:
        """Project every cell into the risk image and read its risk.

        risk       HxW float, 0..1 (the risk image)
        K          (fx, fy, cx, cy) of THAT image
        T_cam_map  4x4, map -> camera OPTICAL frame (z forward, x right, y down)
        ground_z   height to assume for cells with no elevation yet (water!);
                   default: the median of the known cells

        Cells are projected (not pixels back-projected) because the map already
        knows where the ground is: a cell lands on exactly the pixel that sees
        it, at its real height, and a z-buffer keeps the far side of a log from
        inheriting the log's risk. Returns how many cells were updated.
        """
        cfg = self.cfg
        fx, fy, cx, cy = K
        r = risk.to(self.device, torch.float32)
        h, w = r.shape
        X, Y = self.cell_centres()
        Z = self.elev.clone()
        if ground_z is None:
            known = Z[torch.isfinite(Z)]
            ground_z = float(known.median()) if known.numel() else 0.0
        Z = torch.where(torch.isfinite(Z), Z, torch.full_like(Z, ground_z))

        T = T_cam_map.to(self.device, torch.float32)
        P = torch.stack([X, Y, Z], dim=-1).view(-1, 3)
        C = P @ T[:3, :3].T + T[:3, 3]
        depth = C[:, 2]
        ok = (depth > 0.3) & (depth < cfg.semantic_max_range_m)
        u = fx * C[:, 0] / depth.clamp(min=1e-3) + cx
        v = fy * C[:, 1] / depth.clamp(min=1e-3) + cy
        ok &= (u >= 0) & (u <= w - 1) & (v >= 0) & (v <= h - 1)
        if not ok.any():
            return 0
        idx = torch.nonzero(ok).squeeze(1)
        ui, vi, d = u[idx].long(), v[idx].long(), depth[idx]

        # Occlusion: per pixel block, keep the nearest cells only.
        s = cfg.zbuffer_stride_px
        wb = (w + s - 1) // s
        block = (vi // s) * wb + (ui // s)
        zmin = torch.full((((h + s - 1) // s) * wb,), float("inf"), device=self.device)
        zmin = zmin.scatter_reduce(0, block, d, reduce="amin")
        vis = d <= zmin[block] + cfg.occlusion_tolerance_m
        idx, ui, vi = idx[vis], ui[vis], vi[vis]

        obs = r[vi, ui]
        sem = self.sem.view(-1)
        tsem = self.t_sem.view(-1)
        prev = sem[idx]
        fresh = torch.isfinite(prev) & ((now - tsem[idx]) < cfg.semantic_forget_s)
        a = cfg.semantic_alpha
        sem[idx] = torch.where(fresh, (1 - a) * prev + a * obs, obs)
        tsem[idx] = now
        return int(idx.numel())

    # ── layers ──────────────────────────────────────────────────────────────

    def compute(self, now: float) -> Dict[str, torch.Tensor]:
        cfg = self.cfg
        e = self.elev
        valid = torch.isfinite(e)
        res = cfg.resolution

        # Slope: gradient of a masked box-smoothed surface.
        smooth, cnt = _masked_mean(e, valid, cfg.slope_window_cells)
        surf = torch.where(cnt > 0, smooth, torch.full_like(smooth, float("nan")))
        gx, gy = _gradient(surf, res)
        slope = torch.rad2deg(torch.atan(torch.sqrt(gx * gx + gy * gy)))

        # Step: highest minus lowest known cell in the 3x3 around each cell. On a
        # 25 deg slope that is 0.13 m, under the 0.20 m limit; a 0.2 m kerb or
        # log is at the limit by itself.
        hi = _maxpool(torch.where(valid, e, torch.full_like(e, -1e9)), 1)
        lo = -_maxpool(torch.where(valid, -e, torch.full_like(e, -1e9)), 1)
        step = torch.where(valid, hi - lo, torch.full_like(e, float("nan")))

        # Roughness: std of the residual from the smoothed surface.
        resid = torch.where(valid, e - surf, torch.zeros_like(e))
        m2, c2 = _masked_mean(resid * resid, valid, cfg.roughness_window_cells)
        rough = torch.sqrt(torch.clamp(m2, min=0.0))

        ratio = torch.stack([
            torch.nan_to_num(slope / cfg.max_slope_deg, nan=0.0),
            torch.nan_to_num(step / cfg.max_step_m, nan=0.0),
            torch.nan_to_num(rough / cfg.max_roughness_m, nan=0.0),
        ]).amax(dim=0)
        geo = torch.where(ratio >= 1.0, torch.ones_like(ratio),
                          ratio.clamp(0.0, 1.0) ** cfg.cost_exponent)
        geo = torch.where(valid, geo, torch.full_like(geo, float("nan")))

        sem_ok = torch.isfinite(self.sem) & ((now - self.t_sem) < cfg.semantic_forget_s)
        sem = torch.where(sem_ok, self.sem, torch.full_like(self.sem, float("nan")))

        # max(geometric, semantic); semantics only ever adds.
        both = torch.maximum(geo, torch.nan_to_num(sem, nan=0.0))
        hazard_without_geometry = ~valid & sem_ok & (self.sem >= cfg.semantic_unknown_threshold)
        cost = torch.where(valid, both,
                           torch.where(hazard_without_geometry, self.sem,
                                       torch.full_like(geo, float("nan"))))
        return {
            "elevation": e, "variance": self.var, "slope": slope, "step": step,
            "roughness": torch.where(valid, rough, torch.full_like(rough, float("nan"))),
            "geometric_cost": geo, "semantic_risk": sem, "cost": cost,
        }


# ── tensor helpers ───────────────────────────────────────────────────────────

def _shift(t: torch.Tensor, sx: int, sy: int, fill: float) -> torch.Tensor:
    """Move contents by (sx, sy) cells; what scrolls in is `fill`."""
    n0, n1 = t.shape
    out = torch.full_like(t, fill)
    if abs(sx) >= n0 or abs(sy) >= n1:
        return out
    src_x = slice(max(0, -sx), n0 - max(0, sx))
    dst_x = slice(max(0, sx), n0 - max(0, -sx))
    src_y = slice(max(0, -sy), n1 - max(0, sy))
    dst_y = slice(max(0, sy), n1 - max(0, -sy))
    out[dst_x, dst_y] = t[src_x, src_y]
    return out


def _box(t: torch.Tensor, r: int) -> torch.Tensor:
    """Sum over a (2r+1)^2 window, zero-padded. `t` must contain no NaN."""
    k = 2 * r + 1
    return F.conv2d(t[None, None], torch.ones(1, 1, k, k, device=t.device, dtype=t.dtype),
                    padding=r)[0, 0]


def _masked_mean(t: torch.Tensor, mask: torch.Tensor, r: int) -> Tuple[torch.Tensor, torch.Tensor]:
    """Mean of the masked cells in a (2r+1)^2 window, and how many there were."""
    m = mask.float()
    s = _box(torch.where(mask, t, torch.zeros_like(t)), r)
    c = _box(m, r)
    return s / c.clamp(min=1.0), c


def _maxpool(t: torch.Tensor, r: int) -> torch.Tensor:
    return F.max_pool2d(t[None, None], 2 * r + 1, stride=1, padding=r)[0, 0]


def _gradient(z: torch.Tensor, res: float) -> Tuple[torch.Tensor, torch.Tensor]:
    """Central differences; NaN where a neighbour is unknown."""
    gx = torch.full_like(z, float("nan"))
    gy = torch.full_like(z, float("nan"))
    gx[1:-1, :] = (z[2:, :] - z[:-2, :]) / (2 * res)
    gy[:, 1:-1] = (z[:, 2:] - z[:, :-2]) / (2 * res)
    return gx, gy


def body_to_optical() -> torch.Tensor:
    """x-forward/y-left/z-up -> z-forward/x-right/y-down, as a 4x4."""
    T = torch.eye(4)
    T[:3, :3] = torch.tensor([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
    return T

