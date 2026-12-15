"""Vision navigation: the road the camera sees -> the path to drive (2026-12-13).

The pattern of camera-only drivable-area navigation (ROD, TwinLiteNet+, TerrainNet: segment the road in the
image, put it on the ground in a bird's-eye view, drive down the middle of it), on this stack's segmentation:
SAM 3.1's "preferred surface" mask, prompted by Cosmos-Reason2's labels (the road, the concrete yard, the dirt
track: whatever the VLM marked preferred), and its risk image (things at risk >= block_risk split the road).

    GroundProjector   image pixel -> point on the ground (base_footprint, z = 0), from the camera's intrinsics
                      and its pose on the vehicle only: no LiDAR (inverse perspective mapping, flat ground)
    RoadMemory        those points in the odom frame, a rolling grid: SAM gives a mask every 0.5-1 s, the
                      vehicle moves in between, and the road it saw stays where it is on the ground
    centerline()      from the vehicle forward: at each step across the road, the middle of the road segment
                      it is on (a wide yard: the side towards the goal, clear of the edges), at most the
                      vehicle's turning curvature per step, until the road ends, is blocked or was not seen

The GPS/OSM route only gives the goal direction (which branch at a fork, which way across a yard); the
LiDAR is for what matters (the controller's collision stop on the costmap), not for where the road is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

XY = Tuple[float, float]


# ── image -> ground ─────────────────────────────────────────────────────────

class GroundProjector:
    """Pixels of a (h, w) image to points on the ground plane z = 0 of the frame T maps into (base_footprint).

    K: fx, fy, cx, cy at THIS image size. R, t: camera optical frame -> ground frame (p_ground = R p_cam + t).
    Precomputed once for every stride-th pixel whose ray meets the ground between x_min and x_max ahead and
    within |y| <= y_max: project() is then an index."""

    def __init__(self, fx: float, fy: float, cx: float, cy: float, shape: Tuple[int, int],
                 R: np.ndarray, t: Sequence[float], stride: int = 4, x_min: float = 0.5, x_max: float = 16.0,
                 y_max: float = 10.0) -> None:
        h, w = shape
        vs, us = np.mgrid[stride // 2:h:stride, stride // 2:w:stride]
        d = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us, dtype=float)], axis=-1).reshape(-1, 3)
        d = d @ np.asarray(R, float).T
        t = np.asarray(t, float)
        down = d[:, 2] < -1e-6
        lam = np.full(len(d), np.nan)
        lam[down] = -t[2] / d[down, 2]
        p = t[None, :] + lam[:, None] * d
        ok = down & (lam > 0) & (p[:, 0] >= x_min) & (p[:, 0] <= x_max) & (np.abs(p[:, 1]) <= y_max)
        self.v = vs.reshape(-1)[ok]
        self.u = us.reshape(-1)[ok]
        self.xy = p[ok, :2]
        self.shape = (h, w)

    def project(self, img: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """(N, 2) ground points and the image's value at each."""
        return self.xy, img[self.v, self.u]


def ground_to_pixel(xy: np.ndarray, fx: float, fy: float, cx: float, cy: float, R: np.ndarray,
                    t: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
    """The inverse of GroundProjector: points on the ground (N, 2) in the ground frame -> pixels (N, 2) and
    which are in front of the camera. R, t as for GroundProjector (camera optical -> ground)."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    p = np.column_stack([xy, np.zeros(len(xy))]) - np.asarray(t, float)[None, :]
    c = p @ np.asarray(R, float)                      # R^T (p - t): ground -> optical
    front = c[:, 2] > 0.3
    z = np.where(front, c[:, 2], 1.0)
    return np.column_stack([fx * c[:, 0] / z + cx, fy * c[:, 1] / z + cy]), front


# ── the road in every frame: SAM teaches, a colour model follows ─────────────

class RoadColorModel:
    """SAM 3.1 finds the road 1-2 times a second (slow, smart, and the window froze between its masks: "frame
    vision lambat", 2026-12-14). Each of its masks teaches this model what the road looks like NOW (a hue /
    saturation / value histogram of road pixels against the rest); the model then finds the road in EVERY camera
    frame, a few milliseconds each: P(road | colour) per pixel. The node keeps the region of it the vehicle stands
    on. Lessons are blended (keep), so the model follows the light and the surface as the vehicle drives on."""

    def __init__(self, bins: Tuple[int, int, int] = (18, 8, 8), keep: float = 0.6, min_pixels: int = 300) -> None:
        self.bins = bins
        self.keep = keep
        self.min_pixels = min_pixels
        self.road = None
        self.other = None
        self.lessons = 0

    def _index(self, hsv: np.ndarray) -> np.ndarray:
        hb, sb, vb = self.bins
        h = np.minimum(hsv[..., 0].astype(np.int32) * hb // 180, hb - 1)        # OpenCV hue: 0..179
        s = hsv[..., 1].astype(np.int32) * sb // 256
        v = hsv[..., 2].astype(np.int32) * vb // 256
        return (h * sb + s) * vb + v

    def _blend(self, which: str, idx: np.ndarray, keep: float) -> bool:
        n = int(np.prod(self.bins))
        if idx.size < self.min_pixels:
            return False
        h = np.bincount(idx, minlength=n).astype(float)
        h /= h.sum()
        old = getattr(self, which)
        setattr(self, which, h if old is None else keep * old + (1.0 - keep) * h)
        return True

    def learn(self, hsv: np.ndarray, road: np.ndarray, other: Optional[np.ndarray] = None,
              keep: Optional[float] = None) -> bool:
        """hsv: (H, W, 3) uint8 (OpenCV HSV); road: (H, W) bool, the road in this very frame; other: what is NOT
        road (default: the rest). Pixels in neither teach nothing (SAM's unlabelled ground is not "not road")."""
        idx = self._index(hsv)
        k = self.keep if keep is None else keep
        a = self._blend("road", idx[road], k)
        b = self._blend("other", idx[~road if other is None else other], k)
        if a or b:
            self.lessons += 1
        return a and b

    def learn_pixels(self, hsv: np.ndarray, road_uv: np.ndarray, other_uv: np.ndarray, keep: float = 0.9,
                     grow: int = 1, other_mask: Optional[np.ndarray] = None) -> bool:
        """The same from sample pixels (N, 2) (u, v): the LiDAR's ground points (road) and obstacle points (not),
        projected into the frame; each with its (2 grow + 1)^2 neighbourhood."""
        h, w = hsv.shape[:2]

        def mask(uv):
            m = np.zeros((h, w), bool)
            uv = np.asarray(uv, int).reshape(-1, 2)
            for du in range(-grow, grow + 1):
                for dv in range(-grow, grow + 1):
                    u, v = uv[:, 0] + du, uv[:, 1] + dv
                    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
                    m[v[ok], u[ok]] = True
            return m
        road, other = mask(road_uv), mask(other_uv)
        if other_mask is not None:                 # e.g. above the horizon: never ground
            other |= other_mask
        road &= ~other
        return self.learn(hsv, road, other, keep=keep)

    @property
    def ready(self) -> bool:
        return self.road is not None and self.other is not None

    def prob(self, hsv: np.ndarray) -> np.ndarray:
        """P(road | colour) per pixel, 0..1 (a colour never seen: 0)."""
        if not self.ready:
            return np.zeros(hsv.shape[:2], np.float32)
        lut = (self.road / np.maximum(self.road + self.other, 1e-9)).astype(np.float32)
        lut[(self.road + self.other) < 1e-6] = 0.0
        return lut[self._index(hsv)]


GRASS_WORDS = ("grass", "lawn", "meadow", "field", "turf", "vegetation", "moss")


def height_cost(dz, deadband_m: float = 0.03, scale_m: float = 0.35, power: float = 1.0):
    """How far ground is off the vehicle's own level (dz, m; NaN unknown -> NaN), as a cost 0..1: 0 at the
    vehicle's contour, rising smoothly, 1 at scale_m above or below and beyond. Not "obstacle or not": a ramp
    costs more the higher it climbs, so the vehicle keeps to ground at its own level as long as there is some
    (2026-12-15, LoNG's height grid: "bukan diskrit obstacle atau bukan, pilih jalan dengan kontur yang sama
    dengan UGV")."""
    a = np.maximum(0.0, np.abs(np.asarray(dz, float)) - deadband_m) / scale_m
    return np.minimum(1.0, a ** power)


def vegetation_mask(hsv: np.ndarray, min_s: int = 60, min_v: int = 35, hue: Tuple[int, int] = (30, 95)) -> np.ndarray:
    """Saturated green (OpenCV HSV, hue 0-179): grass, leaves. A paved surface is grey even wet or mossy (low
    saturation). 2026-12-14: SAN called the grass verges "paved road" too; this tells them apart."""
    h, s_, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    return (h >= hue[0]) & (h <= hue[1]) & (s_ >= min_s) & (v >= min_v)


def road_is_paved(labels: Sequence[str]) -> bool:
    """The preferred surface is not itself vegetation (a paved / dirt / gravel road, not a grass field)."""
    labels = [l.lower() for l in labels if l]
    return bool(labels) and not any(w in l for l in labels for w in GRASS_WORDS)


def points_to_pixel(P: np.ndarray, fx: float, fy: float, cx: float, cy: float, R: np.ndarray,
                    t: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
    """3D points (N, 3) in the ground frame -> pixels (N, 2) and which are in front (R, t: optical -> ground)."""
    c = (np.asarray(P, float).reshape(-1, 3) - np.asarray(t, float)[None, :]) @ np.asarray(R, float)
    front = c[:, 2] > 0.3
    z = np.where(front, c[:, 2], 1.0)
    return np.column_stack([fx * c[:, 0] / z + cx, fy * c[:, 1] / z + cy]), front


def above_horizon(fx: float, fy: float, cx: float, cy: float, shape: Tuple[int, int], R: np.ndarray,
                  margin_deg: float = 3.0) -> np.ndarray:
    """(h, w) bool: pixels whose ray points more than margin_deg above level (sky, tree tops): never ground."""
    h, w = shape
    vs, us = np.mgrid[0:h, 0:w]
    d = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones((h, w))], axis=-1) @ np.asarray(R, float).T
    return d[..., 2] / np.linalg.norm(d, axis=-1) > math.sin(math.radians(margin_deg))


def lidar_ground_split(P: np.ndarray, res: float = 0.25, ground_m: float = 1.0, ground_band: float = 0.15,
                       min_h: float = 0.3, max_h: float = 2.4, heights: bool = False):
    """LiDAR points (N, 3), ground frame -> (ground, obstacle) bool per point. Each cell's ground is its median
    height, the local ground the lowest of those within ground_m; a point within ground_band of it is ground,
    min_h..max_h above it an obstacle (the same rule as scan_obstacles)."""
    import cv2
    P = np.asarray(P, float).reshape(-1, 3)
    if not len(P):
        return (np.zeros(0, bool), np.zeros(0, bool)) + ((np.zeros(0), np.zeros(0)) if heights else ())
    ij = np.floor(P[:, :2] / res).astype(int)
    ij -= ij.min(axis=0)
    w, h = ij.max(axis=0) + 1
    if w * h > 4_000_000:
        return (np.zeros(len(P), bool), np.zeros(len(P), bool)) + ((np.zeros(len(P)), np.zeros(len(P)))
                                                                    if heights else ())
    cell = ij[:, 1] * w + ij[:, 0]
    order = np.lexsort((P[:, 2], cell))
    cs, zs = cell[order], P[order, 2]
    starts = np.flatnonzero(np.r_[True, cs[1:] != cs[:-1]])
    counts = np.diff(np.r_[starts, len(cs)])
    med = np.full(w * h, np.inf, np.float32)
    med[cs[starts]] = zs[starts + counts // 2]
    k = max(1, int(round(ground_m / res)))
    local = -cv2.dilate(-med.reshape(h, w), np.ones((2 * k + 1, 2 * k + 1), np.uint8)).reshape(-1)  # min filter
    hgt = P[:, 2] - local[cell]
    if heights:   # and each point's height above its local ground, and its CELL's surface (median) above it:
        surf = med[cell] - local[cell]            # a bank / step lifts the whole surface, grass tufts do not
        return np.abs(hgt) <= ground_band, (hgt >= min_h) & (hgt <= max_h), hgt, surf
    return np.abs(hgt) <= ground_band, (hgt >= min_h) & (hgt <= max_h)


def drivable_mask(prob: np.ndarray, threshold: float = 0.5, seed_rows: float = 0.2, min_area: float = 0.01,
                  close_px: int = 7, open_px: int = 5, blur_px: int = 7, max_hole: float = 0.02) -> np.ndarray:
    """P(road) per pixel -> the drivable region the vehicle can reach (bool): smoothed, thresholded, holes and
    specks removed, then only the connected pieces that reach the bottom band of the image (the ground just in
    front) and are not specks. Road-coloured patches that do not connect to it (a grey wall, a car park across
    a ditch, the sky) are not where it can go."""
    import cv2
    p = cv2.blur(prob.astype(np.float32), (blur_px, blur_px)) if blur_px > 1 else prob.astype(np.float32)
    m = (p >= threshold).astype(np.uint8)
    if close_px > 1:
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_px, close_px)))
    if open_px > 1:
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_px, open_px)))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    if n <= 1:
        return np.zeros(m.shape, bool)
    h = m.shape[0]
    band = np.bincount(labels[int(h * (1.0 - seed_rows)):].reshape(-1), minlength=n)
    band[0] = 0
    keep = (band > 0) & (stats[:, cv2.CC_STAT_AREA] >= min_area * m.size)
    keep[0] = False
    out = keep[labels]
    if max_hole > 0:                              # pale patches, puddles, cracks inside it: still the road
        hn, hl, hs, _ = cv2.connectedComponentsWithStats((~out).astype(np.uint8), connectivity=4)
        hh, ww = out.shape
        for i in range(1, hn):
            x, y, bw, bh, area = hs[i]
            if area <= max_hole * out.size and x > 0 and y > 0 and x + bw < ww and y + bh < hh:
                out[hl == i] = True
    return out


# ── ROAM-style: the path planned in the image itself ─────────────────────────

def pixel_to_ground(uv: np.ndarray, fx: float, fy: float, cx: float, cy: float, R: np.ndarray,
                    t: Sequence[float], x_max: float = 40.0) -> Tuple[np.ndarray, np.ndarray]:
    """Pixels (N, 2) -> where their rays meet the flat ground (N, 2) in the ground frame, and which do (ahead,
    within x_max). R, t as for GroundProjector."""
    uv = np.asarray(uv, float).reshape(-1, 2)
    d = np.column_stack([(uv[:, 0] - cx) / fx, (uv[:, 1] - cy) / fy, np.ones(len(uv))]) @ np.asarray(R, float).T
    t = np.asarray(t, float)
    down = d[:, 2] < -1e-6
    lam = np.where(down, -t[2] / np.where(down, d[:, 2], -1.0), np.nan)
    p = t[None, :] + lam[:, None] * d
    ok = down & (p[:, 0] > 0.0) & (p[:, 0] <= x_max)
    return np.where(ok[:, None], p[:, :2], np.nan), ok


_NEIGHBOURS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
               (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def cheapest_from(cost: np.ndarray, start: Tuple[int, int]) -> Tuple[np.ndarray, np.ndarray]:
    """Dijkstra over an image of step costs (inf = may not enter), 8 neighbours: the cost to reach every cell
    from start (inf = unreachable) and each cell's predecessor (flat index, -1 none)."""
    import heapq
    h, w = cost.shape
    c = cost.reshape(-1).tolist()
    n = h * w
    dist = [math.inf] * n
    parent = [-1] * n
    s = start[0] * w + start[1]
    if not math.isfinite(c[s]):
        return np.full((h, w), np.inf), np.full((h, w), -1)
    dist[s] = 0.0
    heap = [(0.0, s)]
    while heap:
        d, k = heapq.heappop(heap)
        if d > dist[k]:
            continue
        i, j = divmod(k, w)
        ck = c[k]
        for di, dj, ln in _NEIGHBOURS:
            ii, jj = i + di, j + dj
            if ii < 0 or ii >= h or jj < 0 or jj >= w:
                continue
            q = ii * w + jj
            cq = c[q]
            if cq == math.inf:
                continue
            nd = d + ln * 0.5 * (ck + cq)
            if nd < dist[q]:
                dist[q] = nd
                parent[q] = k
                heapq.heappush(heap, (nd, q))
    return np.array(dist).reshape(h, w), np.array(parent).reshape(h, w)


@dataclass
class ImagePlan:
    cells: np.ndarray        # (N, 2) (row, col) on the planning grid, start -> end
    uv: np.ndarray           # (N, 2) the same as pixels of the full image
    ground: np.ndarray       # (M, 2) base_footprint metres, from the vehicle, every step_m, smoothed
    end: str                 # "goal", "road ends", "no road", "blocked ahead"
    cost: np.ndarray         # the cost image the path went through (inf = may not enter), for the picture
    target: Tuple[int, int]  # the goal's cell (row, col)


class ImagePlanner:
    """The path planned in the camera image itself, like ROAM: per pixel, risk and preferred (the road) make a
    cost; the cheapest way through it from just in front of the vehicle (the bottom of the image) to the road
    nearest the goal's pixel is the path. Then, and only then, it is put on the ground (flat ground under the
    camera) for the controller. The image is cut to a small grid (plan_w columns) to keep it to ~20 ms."""

    def __init__(self, fx: float, fy: float, cx: float, cy: float, shape: Tuple[int, int], R: np.ndarray,
                 t: Sequence[float], plan_w: int = 96, x_max: float = 16.0, y_max: float = 12.0) -> None:
        h, w = shape
        self.shape, self.scale = (h, w), plan_w / float(w)
        self.ph, self.pw = max(2, int(round(h * self.scale))), plan_w
        self.cam = (fx, fy, cx, cy, np.asarray(R, float), np.asarray(t, float))
        jj, ii = np.meshgrid(np.arange(self.pw), np.arange(self.ph))
        self.u = (jj + 0.5) / self.scale
        self.v = (ii + 0.5) / self.scale
        g, ok = pixel_to_ground(np.column_stack([self.u.reshape(-1), self.v.reshape(-1)]), fx, fy, cx, cy, R, t,
                                x_max=x_max)
        self.gx, self.gy = g[:, 0].reshape(self.ph, self.pw), g[:, 1].reshape(self.ph, self.pw)
        self.ground = (ok & (np.abs(g[:, 1]) <= y_max)).reshape(self.ph, self.pw)
        # ROAM's depth scaling: a step between far pixels covers more ground, so it costs more (depth / the
        # nearest ground's, 1..max_depth_scale): the cheapest path in pixels is then about the shortest on the ground
        t_ = np.asarray(t, float)
        depth = np.hypot(np.nan_to_num(self.gx) - t_[0], np.nan_to_num(self.gy) - t_[1])
        near = float(np.percentile(depth[self.ground], 5)) if self.ground.any() else 1.0
        self.depth_scale = np.clip(depth / max(near, 1e-3), 1.0, 50.0).astype(np.float32)
        # how many metres one column is across, row by row (for clearances in metres, not pixels)
        dx = np.hypot(np.diff(self.gx, axis=1), np.diff(self.gy, axis=1))
        both = self.ground[:, 1:] & self.ground[:, :-1]
        self.col_m = np.array([float(np.median(dx[i][both[i]])) if both[i].any() else np.inf for i in range(self.ph)])
        rows = np.nonzero(self.ground.any(axis=1))[0]
        self.start = None
        if len(rows):
            r0 = rows.max()                                       # the nearest ground row (the bottom)
            j0 = int(np.nanargmin(np.where(self.ground[r0], np.abs(self.gy[r0]), np.inf)))
            self.start = (int(r0), j0)

    def resize(self, img: np.ndarray, nearest: bool = False) -> np.ndarray:
        import cv2
        return cv2.resize(img.astype(np.float32), (self.pw, self.ph),
                          interpolation=cv2.INTER_NEAREST if nearest else cv2.INTER_AREA)

    def keep_off_edges(self, road: np.ndarray, clear_m: float) -> np.ndarray:
        """The road (bool, planning grid) less clear_m from its sides, row by row in metres: where the vehicle's
        middle can be with its sides still on the road (ROAM grows its no-go by 10 px; pixels shrink with range)."""
        out = np.zeros_like(road, dtype=bool)
        for i in range(self.ph):
            if not math.isfinite(self.col_m[i]) or self.col_m[i] <= 0:
                continue
            k = int(math.ceil(clear_m / self.col_m[i] - 0.5))
            row = road[i].astype(np.int32)
            if k <= 0:
                out[i] = row > 0
                continue
            c = np.concatenate([[0], np.cumsum(row)])
            j = np.arange(self.pw)
            lo, hi = np.clip(j - k, 0, self.pw), np.clip(j + k + 1, 0, self.pw)
            out[i] = (c[hi] - c[lo]) == (2 * k + 1)          # all of [j-k, j+k] road (the image edge is not)
        return out

    def target(self, goal: Optional[XY], far_m: float) -> Tuple[int, int]:
        """The goal's cell: far_m along its bearing (straight ahead with no goal), clamped into the view."""
        b = math.atan2(goal[1], goal[0]) if goal is not None else 0.0
        d = min(far_m, math.hypot(*goal)) if goal is not None else far_m
        fx, fy, cx, cy, R, t = self.cam
        if abs(b) < math.radians(80):
            uv, front = ground_to_pixel(np.array([[d * math.cos(b), d * math.sin(b)]]), fx, fy, cx, cy, R, t)
            u = float(uv[0, 0]) if front[0] else (0.0 if b > 0 else self.shape[1] - 1.0)
            v = float(uv[0, 1]) if front[0] else 0.0
        else:                                                     # to the side or behind: the edge it is on
            u, v = (0.0 if b > 0 else self.shape[1] - 1.0), 0.0
        j = int(np.clip(u * self.scale, 0, self.pw - 1))
        i = int(np.clip(v * self.scale, 0, self.ph - 1))
        rows = np.nonzero(self.ground[:, j])[0] if self.ground[:, j].any() else np.nonzero(self.ground.any(1))[0]
        if len(rows):
            i = int(np.clip(i, rows.min(), rows.max()))
        return i, j

    def plan(self, preferred: np.ndarray, risk: Optional[np.ndarray] = None, lethal: Optional[np.ndarray] = None,
             goal: Optional[XY] = None, far_m: float = 14.0, w_pref: float = 50.0, w_risk: float = 20.0,
             lethal_risk: float = 0.9, road_p: float = 0.5, step_m: float = 0.5, blur_cells: int = 3,
             inflate_cells: int = 1, depth_scale: bool = True, clear_m: float = 1.0,
             prefer: Optional[np.ndarray] = None, w_prefer: float = 3.0,
             height: Optional[np.ndarray] = None, w_height: float = 30.0) -> ImagePlan:
        """ROAM's cost (leggedrobotics/roam image_planner.build_cost_map): 1 + w_risk risk + w_pref (1 - preferred),
        times the depth scale; no-go (inf): off the ground in view, risk >= lethal_risk off the road (grown by
        inflate_cells), lethal (the LiDAR's obstacles, grown by the node). Flat inside the road: across a wide one
        the path goes straight for the goal, not to the middle (only blur_cells keep it off the very edge).
        preferred, risk: 0..1 on the planning grid (resize()). goal: base_footprint (x, y) or None (ahead)."""
        import cv2
        pref = np.clip(preferred.astype(np.float32), 0, 1)
        fits = self.keep_off_edges(pref >= road_p, clear_m) if clear_m > 0 else pref >= road_p
        if not fits.any():                                # narrower than the vehicle everywhere: the road itself
            fits = pref >= road_p
        soft = fits.astype(np.float32)
        soft = cv2.blur(soft, (blur_cells, blur_cells)) if blur_cells > 1 else soft
        cost = 1.0 + w_pref * (1.0 - soft)
        if prefer is not None:                    # SAM's preferred surface (the road, not the grass): a mild pull
            cost = cost + w_prefer * (1.0 - np.clip(prefer.astype(np.float32), 0, 1))
        if height is not None:                    # height_cost per cell (0..1, NaN unknown): off the vehicle's level
            cost = cost + w_height * np.nan_to_num(height.astype(np.float32), nan=0.0)
        bad = np.zeros(pref.shape, bool)
        if risk is not None:
            r = np.clip(np.nan_to_num(risk.astype(np.float32), nan=0.0), 0, 1)
            cost = cost + w_risk * r
            bad |= (r >= lethal_risk) & (pref < road_p)
        if inflate_cells > 0 and bad.any():
            bad = cv2.dilate(bad.astype(np.uint8), np.ones((2 * inflate_cells + 1,) * 2, np.uint8)) > 0
        bad |= ~self.ground
        if lethal is not None:
            bad |= lethal
        if depth_scale:
            cost = cost * self.depth_scale
        cost = np.where(bad, np.inf, cost)
        tgt = self.target(goal, far_m)
        empty = np.zeros((0, 2))
        if self.start is None or not np.isfinite(cost[self.start]):
            return ImagePlan(empty.astype(int), empty, empty, "blocked ahead" if self.start else "no ground in view",
                             cost, tgt)
        dist, parent = cheapest_from(cost, self.start)
        ok = np.isfinite(dist) & fits
        if not ok.any():
            return ImagePlan(empty.astype(int), empty, empty, "no road", cost, tgt)
        ii, jj = np.nonzero(ok)
        # the reachable road nearest the goal's cell (rows count more: they are farther apart on the ground)
        k = int(np.argmin(np.hypot(2.0 * (ii - tgt[0]), jj - tgt[1])))
        cells = [(int(ii[k]), int(jj[k]))]
        q = int(parent[cells[0]])
        while q >= 0:
            cells.append(divmod(q, self.pw))
            q = int(parent[cells[-1]])
        cells = np.array(cells[::-1], int)
        uv = np.column_stack([self.u[cells[:, 0], cells[:, 1]], self.v[cells[:, 0], cells[:, 1]]])
        g = np.column_stack([self.gx[cells[:, 0], cells[:, 1]], self.gy[cells[:, 0], cells[:, 1]]])
        g = np.vstack([[0.0, 0.0], g[np.isfinite(g).all(1)]])
        ground = _resample(_moving_average(g, 5), step_m)
        if not self._clear(ground, cost):            # smoothing cut a corner into something: as searched
            ground = _resample(g, step_m)
        reach = math.hypot(*g[-1])
        end = "goal" if (abs(cells[-1, 0] - tgt[0]) <= 1 and abs(cells[-1, 1] - tgt[1]) <= 2) or reach >= 0.85 * far_m \
            else "road ends"
        return ImagePlan(cells, uv, ground, end, cost, tgt)


    def cell_of(self, ground: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Ground points (N, 2) -> their planning-grid cells (N, 2) and which are in view."""
        fx, fy, cx, cy, R, t = self.cam
        uv, front = ground_to_pixel(ground, fx, fy, cx, cy, R, t)
        i = np.floor(uv[:, 1] * self.scale).astype(int)
        j = np.floor(uv[:, 0] * self.scale).astype(int)
        inside = front & (i >= 0) & (i < self.ph) & (j >= 0) & (j < self.pw)
        return np.column_stack([np.clip(i, 0, self.ph - 1), np.clip(j, 0, self.pw - 1)]), inside

    def _clear(self, ground: np.ndarray, cost: np.ndarray) -> bool:
        cells, inside = self.cell_of(ground)
        c = cells[inside]
        on_ground = self.ground[c[:, 0], c[:, 1]]
        return bool(np.isfinite(cost[c[on_ground, 0], c[on_ground, 1]]).all())


@dataclass
class Corridor:
    """A vehicle-wide band ahead: a steady turn (an arc), or a turn to a heading then straight on (a trapezoid in
    the image once straight)."""
    curvature: float         # 1/m at its start, + = left
    heading_deg: float       # its heading at its end, from the vehicle's
    length_m: float          # how far it stays on the road and clear
    centre: np.ndarray       # (N, 2) base_footprint, every step, the vehicle first: the path
    left: np.ndarray         # (N, 2) its edges
    right: np.ndarray
    goal_off_deg: float      # its direction (to its end) against the GPS waypoint's
    end: str                 # "length", "road ends", "obstacle (LiDAR)", "blocked", "out of view"
    score: float
    kind: str = "arc"        # "arc" | "turn+straight"
    rough_m: float = 0.0     # how far the ground under it is off the vehicle's level, mean |dz| (m), 0 unknown


def _integrate(h: np.ndarray, ds: float) -> Tuple[np.ndarray, np.ndarray]:
    c, s_ = np.cos(h), np.sin(h)
    x = np.concatenate([[0.0], np.cumsum(0.5 * (c[1:] + c[:-1]) * ds)])
    y = np.concatenate([[0.0], np.cumsum(0.5 * (s_[1:] + s_[:-1]) * ds)])
    return x, y


def corridors(pl: "ImagePlanner", preferred: np.ndarray, lethal: Optional[np.ndarray] = None,
              goal: Optional[XY] = None, blocked=None, half_m: float = 1.1, far_m: float = 14.0,
              min_m: float = 6.0, min_turn_radius_m: float = 3.4, n: int = 21, road_min: float = 0.85,
              step_m: float = 0.25, prev_heading_deg: Optional[float] = None, turns_deg: float = 60.0,
              turn_step_deg: float = 5.0, w_length: float = 0.8, near_m: float = 2.5,
              inner_m: Optional[float] = None, ground_road=None, stick: float = 0.15,
              goal_deadband_deg: float = 0.0, height=None, w_flat: float = 0.6, flat_scale_m: float = 0.35,
              flat_look_m: float = 10.0, flat_margin_m: float = 0.8, w_turn: float = 0.12,
              flat_deadband_m: float = 0.03) -> List[Corridor]:
    """The vehicle's corridor (half_m each side of its middle: half its width and a margin) along candidate ways
    ahead: n steady turns from hard left to hard right, and turns (at twice the tightest radius) to a heading every
    turn_step_deg up to turns_deg each side, then straight on. Each goes as far as it stays on the road (preferred,
    across road_min of its width), off the no-go cells (lethal, in the image) and clear of blocked(xy) (the LiDAR,
    also close in front where the camera can't see). Best first: the one heading nearest the GPS waypoint (goal,
    base_footprint; straight on without one) that reaches far_m, less a little for turning and for changing its
    mind (prev_heading_deg; the same heading again gets `stick` off). height(xy) -> the ground's height OFF THE
    VEHICLE'S OWN LEVEL (dz, NaN unknown; ObstacleGrid.dz_at): each corridor costs up to w_flat more for how far
    the ground under it and flat_margin_m beside it (half weight) is off that level (height_cost with
    flat_deadband_m / flat_scale_m), its mean and its worst stretch over its first flat_look_m: of the ways that
    fit, the one at the vehicle's own contour wins, a ramp or a bank costs the more the higher it is, continuously
    (2026-12-15 LoNG's height grid; before: "cari jalan yang datar dulu", "ini ada tanjakan, pilih ke kanan"). ground_road(xy) -> P(road) (NaN unknown) at
    base_footprint points: the road memory and the LiDAR's free ground, many frames together; where it knows, it
    decides, the image only where it does not (2026-12-14 "masih ga stabil": one frame's mask flipped the
    corridor from straight on to hard left). 2026-12-14: "jangan langsung ambil tengah kalau di jalan luas, bikin semacam
    trapezoid, lihat arah waypoint gps": on a wide road the path is not the middle, it is the way to the waypoint
    that fits."""
    s = np.arange(0.0, far_m + 1e-9, step_m)
    across = np.linspace(-half_m, half_m, max(7, int(round(2 * half_m / 0.2)) + 1))
    b = math.atan2(goal[1], goal[0]) if goal is not None else 0.0
    kmax = 1.0 / min_turn_radius_m
    with np.errstate(invalid="ignore"):
        seen_x = np.nan_to_num(pl.gx, nan=np.inf)[pl.ground]
    first_seen = float(seen_x.min()) if len(seen_x) else 0.0      # nearer than this the camera can't see
    cands = []
    for kappa in np.linspace(-kmax, kmax, n):
        cands.append(("arc", float(kappa), kappa * s))
    k2 = kmax / 2.0
    for d in np.arange(-turns_deg, turns_deg + 1e-9, turn_step_deg):
        if abs(d) < 1e-9:
            continue                                               # straight on: the arc with kappa 0
        dr = math.radians(d)
        cands.append(("turn+straight", math.copysign(k2, dr), np.sign(dr) * np.minimum(s * k2, abs(dr))))
    out = []
    for kind, kappa, h in cands:
        x, y = _integrate(h, step_m)
        lx = x[:, None] - across[None, :] * np.sin(h)[:, None]
        ly = y[:, None] + across[None, :] * np.cos(h)[:, None]
        pts = np.column_stack([lx.reshape(-1), ly.reshape(-1)])
        cells, inside = pl.cell_of(pts)
        ok_cell = inside & pl.ground[cells[:, 0], cells[:, 1]]
        road_flat = np.where(ok_cell, preferred[cells[:, 0], cells[:, 1]] >= 0.5, False)
        seen_flat = ok_cell.copy()
        if ground_road is not None:
            gp = np.asarray(ground_road(pts), float)
            known = np.isfinite(gp)
            road_flat = np.where(known, gp >= 0.5, road_flat)
            seen_flat |= known
        road = road_flat.reshape(len(s), -1)
        seen = seen_flat.reshape(len(s), -1)
        bad = np.zeros_like(seen)
        if lethal is not None:
            bad |= np.where(ok_cell, lethal[cells[:, 0], cells[:, 1]], False).reshape(len(s), -1)
        # close in front the view is narrower than the band: there the LiDAR checks it, the camera only what it sees
        near = x < first_seen + near_m
        hit_lidar = np.zeros(len(s), bool)
        if blocked is not None:
            hits = np.asarray(blocked(pts), bool).reshape(len(s), -1)
            if inner_m is not None:               # beside the vehicle now: only what is in its own width counts
                hits = hits & ~(near[:, None] & (np.abs(across)[None, :] > inner_m))
            hit_lidar = hits.any(1)
        frac = road.sum(1) / np.maximum(seen.sum(1), 1)
        few = seen.sum(1) < 0.6 * len(across)
        fail_road = (few & ~near) | (~few & (frac < road_min))
        fail_obs = bad.any(1) | hit_lidar
        fail = fail_road | fail_obs
        i = int(np.argmax(fail)) if fail.any() else len(s)
        length = float(s[i - 1]) if i > 0 else 0.0
        if i == len(s):
            end = "length"
        elif hit_lidar[i]:
            end = "obstacle (LiDAR)"
        elif bad[i].any():
            end = "blocked"
        elif few[i]:
            end = "out of view"
        else:
            end = "road ends"
        k = max(i, 1)
        ex, ey = x[k - 1], y[k - 1]
        dirn = math.atan2(ey, ex) if math.hypot(ex, ey) > 0.5 else 0.0
        off = abs(math.atan2(math.sin(dirn - b), math.cos(dirn - b)))
        off_score = max(0.0, off - math.radians(goal_deadband_deg))   # within the deadband: just the road
        if goal is None:
            off_score = 0.0                # no route: no direction to prefer, the road decides (a bend: follow it)
        head = math.degrees(h[k - 1])
        score = off_score + w_length * (1.0 - length / far_m) + w_turn * abs(head) / turns_deg
        if prev_heading_deg is not None:
            score += 0.1 * abs(head - prev_heading_deg) / turns_deg
            if abs(head - prev_heading_deg) < turn_step_deg / 2 and length >= min_m:
                score -= stick                     # the way it is on: kept unless another is clearly better
        if length < min_m:
            score += 10.0
        rough = 0.0
        if height is not None:
            rows = min(k, int(flat_look_m / step_m) + 1)
            wide = np.linspace(-(half_m + flat_margin_m), half_m + flat_margin_m, len(across) + 4)
            wt = np.where(np.abs(wide) <= half_m, 1.0, 0.6)        # beside the vehicle counts a little less
            fx = x[:rows, None] - wide[None, :] * np.sin(h[:rows])[:, None]
            fy = y[:rows, None] + wide[None, :] * np.cos(h[:rows])[:, None]
            dz = np.asarray(height(np.column_stack([fx.ravel(), fy.ravel()])), float).reshape(rows, -1)
            fin = np.isfinite(dz)
            good = fin.sum(1) >= 3
            if good.sum() >= 3:
                cst = np.where(fin, height_cost(np.nan_to_num(dz), flat_deadband_m, flat_scale_m), 0.0)
                ww = np.where(fin, wt[None, :], 0.0)
                row = (cst * ww).sum(1)[good] / np.maximum(ww.sum(1)[good], 1e-9)
                score += w_flat * (0.6 * float(row.mean()) + 0.4 * float(row.max()))
                rough = float((np.abs(np.nan_to_num(dz)) * ww).sum() / max(ww.sum(), 1e-9))   # mean |dz|, m
        out.append(Corridor(kappa, head, length, np.column_stack([x[:k], y[:k]]),
                            np.column_stack([lx[:k, -1], ly[:k, -1]]), np.column_stack([lx[:k, 0], ly[:k, 0]]),
                            math.degrees(off), end, score, kind, rough))
    out.sort(key=lambda c: c.score)
    return out


def _moving_average(g: np.ndarray, n: int) -> np.ndarray:
    if len(g) < 3 or n <= 1:
        return g
    pad = np.vstack([np.repeat(g[:1], n // 2, 0), g, np.repeat(g[-1:], n // 2, 0)])
    k = np.ones(n) / n
    out = np.column_stack([np.convolve(pad[:, 0], k, "valid"), np.convolve(pad[:, 1], k, "valid")])
    out[0], out[-1] = g[0], g[-1]
    return out


def _resample(g: np.ndarray, step: float) -> np.ndarray:
    if len(g) < 2:
        return g
    seg = np.hypot(*np.diff(g, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-6:
        return g[:1]
    at = np.append(np.arange(0.0, s[-1], step), s[-1])
    return np.column_stack([np.interp(at, s, g[:, 0]), np.interp(at, s, g[:, 1])])


# ── the road on the ground ──────────────────────────────────────────────────

class RoadMemory:
    """A rolling grid in the odom frame: road probability and blocked probability per cell, NaN never seen.
    Each new view is averaged in (alpha); cells keep what they had when out of view."""

    def __init__(self, res: float = 0.25, size_m: float = 60.0, alpha: float = 0.6) -> None:
        self.res = res
        self.n = int(round(size_m / res))
        self.alpha = alpha
        self.road = np.full((self.n, self.n), np.nan, np.float32)
        self.block = np.zeros((self.n, self.n), np.float32)
        self.ox = self.oy = None        # the grid's lower-left corner in odom

    def _recentre(self, cx: float, cy: float) -> None:
        half = self.n * self.res / 2.0
        if self.ox is None:
            self.ox, self.oy = cx - half, cy - half
            return
        mx, my = self.ox + half, self.oy + half
        if abs(cx - mx) < half / 2 and abs(cy - my) < half / 2:
            return
        di = int(round((cx - mx) / self.res))
        dj = int(round((cy - my) / self.res))
        self.road = _shift(self.road, dj, di, np.nan)
        self.block = _shift(self.block, dj, di, 0.0)
        self.ox += di * self.res
        self.oy += dj * self.res

    def update(self, xy: np.ndarray, road: np.ndarray, block: Optional[np.ndarray], centre: XY,
               alpha: Optional[float] = None) -> None:
        """xy: (N, 2) odom points seen now; road, block: (N,) in 0..1 (block None: nothing blocked). alpha: this
        view's weight (default the memory's)."""
        a_ = self.alpha if alpha is None else alpha
        self._recentre(*centre)
        i = np.floor((xy[:, 0] - self.ox) / self.res).astype(int)
        j = np.floor((xy[:, 1] - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        if not ok.any():
            return
        k = j[ok] * self.n + i[ok]
        cnt = np.bincount(k, minlength=self.n * self.n)
        seen = cnt > 0
        r_mean = np.bincount(k, weights=np.asarray(road, float)[ok], minlength=self.n * self.n)[seen] / cnt[seen]
        flat = self.road.reshape(-1)
        old = flat[seen]
        flat[seen] = np.where(np.isnan(old), r_mean, old + a_ * (r_mean - old))
        if block is not None:
            b_mean = np.bincount(k, weights=np.asarray(block, float)[ok], minlength=self.n * self.n)[seen] / cnt[seen]
            bf = self.block.reshape(-1)
            bf[seen] = bf[seen] + a_ * (b_mean - bf[seen])

    def sample(self, x: np.ndarray, y: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Road probability (NaN unseen / outside) and blocked probability at odom points."""
        if self.ox is None:
            return np.full(np.shape(x), np.nan), np.zeros(np.shape(x))
        i = np.floor((np.asarray(x) - self.ox) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        r = np.full(np.shape(x), np.nan)
        b = np.zeros(np.shape(x))
        r[ok] = self.road[j[ok], i[ok]]
        b[ok] = self.block[j[ok], i[ok]]
        return r, b


def _grow(hit: np.ndarray, k: int) -> np.ndarray:
    """hit grown by a disk of k cells."""
    grown = hit.copy()
    for dj in range(-k, k + 1):
        for di in range(-k, k + 1):
            if (di or dj) and di * di + dj * dj <= k * k:
                grown |= _shift(hit, dj, di, False)
    return grown


def _shift(a: np.ndarray, dj: int, di: int, fill) -> np.ndarray:
    """a moved by (-dj, -di) cells: the grid's origin moved by (+dj, +di)."""
    out = np.full_like(a, fill)
    n0, n1 = a.shape
    if abs(dj) >= n0 or abs(di) >= n1:
        return out
    src = a[max(dj, 0):n0 + min(dj, 0), max(di, 0):n1 + min(di, 0)]
    out[max(-dj, 0):max(-dj, 0) + src.shape[0], max(-di, 0):max(-di, 0) + src.shape[1]] = src
    return out


# ── what the LiDAR says is in the way ───────────────────────────────────────

class ObstacleGrid:
    """The terrain costmap's lethal cells (the LiDAR's obstacles, steps and slopes, and what the camera alone
    calls lethal off the LiDAR's ground), grown by margin_m: where the vehicle's outline must not go. The road
    is where the camera sees road AND this is free (2026-12-13: the path ran through a parked truck and bicycles
    the LiDAR had mapped, because it only looked at the camera). data: an OccupancyGrid's, row-major from
    (ox, oy), not rotated."""

    def __init__(self, data, width: int, height: int, res: float, ox: float, oy: float, lethal: int = 100,
                 margin_m: float = 0.25, free_below: int = 50) -> None:
        a = np.asarray(data, np.int16).reshape(height, width)
        hit = a >= lethal
        self.free = (a >= 0) & (a < free_below)         # ground the LiDAR saw and found drivable
        self.k = int(math.ceil(margin_m / res)) if margin_m > 0 else 0
        self.grid, self.res, self.ox, self.oy = _grow(hit, self.k), res, ox, oy
        self.hit = hit                                  # as the LiDAR saw them (for drawing)
        self.cells = int(hit.sum())
        self.height = None                              # the ground's height per cell (NaN: unknown), if given
        self.dz = None                                  # ... relative to the vehicle's own contour (plane)
        self.steep = None                               # steeper than the vehicle can climb
        self.plane = None                               # (z0, slope forward, slope left, x0, y0, yaw)

    def dz_at(self, x, y) -> np.ndarray:
        """The ground's height off the vehicle's own level at odom points (NaN where unknown / outside)."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        out = np.full(np.shape(x), np.nan)
        if self.dz is None:
            return out
        i = np.floor((x - self.ox) / self.res).astype(int)
        j = np.floor((y - self.oy) / self.res).astype(int)
        h, w = self.dz.shape
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        out[ok] = self.dz[j[ok], i[ok]]
        return out

    def height_at(self, x, y) -> np.ndarray:
        """The LiDAR's ground height at odom points (NaN where unknown / outside)."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        out = np.full(np.shape(x), np.nan)
        if self.height is None:
            return out
        i = np.floor((x - self.ox) / self.res).astype(int)
        j = np.floor((y - self.oy) / self.res).astype(int)
        h, w = self.height.shape
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        out[ok] = self.height[j[ok], i[ok]]
        return out

    def without_hull(self, pose: Tuple[float, float, float], half_length: float, half_width: float,
                     inset: float = 0.0) -> "ObstacleGrid":
        """A copy with nothing inside the vehicle's own outline where it stands: whatever the map holds there is
        the hull's edges or an obstacle's margin grown into it, not something to hit; it blocked every
        direction, even those with room (2026-12-13). Obstacles just outside the hull are kept."""
        out = object.__new__(ObstacleGrid)
        out.__dict__.update(self.__dict__)
        h, w = self.grid.shape
        jj, ii = np.mgrid[0:h, 0:w]
        dx = self.ox + (ii + 0.5) * self.res - pose[0]
        dy = self.oy + (jj + 0.5) * self.res - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        inside = (np.abs(dx * c + dy * s) < half_length - inset) & (np.abs(-dx * s + dy * c) < half_width - inset)
        out.hit = self.hit & ~inside
        out.grid = _grow(out.hit, self.k)              # the margins again, from what is left
        return out

    def blocked(self, x, y) -> np.ndarray:
        """True where an obstacle (grown) is; outside the costmap: False (not seen by the LiDAR)."""
        return self._look(self.grid, x, y)

    def seen_free(self, x, y) -> np.ndarray:
        """True where the LiDAR saw drivable ground (known, low cost); unknown and outside: False."""
        return self._look(self.free, x, y)

    def _look(self, grid, x, y) -> np.ndarray:
        x, y = np.asarray(x, float), np.asarray(y, float)
        i = np.floor((x - self.ox) / self.res).astype(int)
        j = np.floor((y - self.oy) / self.res).astype(int)
        h, w = grid.shape
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        out = np.zeros(np.shape(x), bool)
        out[ok] = grid[j[ok], i[ok]]
        return out


def _fill_gaps(a: np.ndarray, iters: int = 2) -> np.ndarray:
    """NaN cells next to known ones get their neighbours' mean, iters times (the LiDAR's rings leave 0.2-0.4 m
    gaps between them on the ground: a height grid without holes, like LoNG's)."""
    out = a.copy()
    for _ in range(iters):
        nan = ~np.isfinite(out)
        if not nan.any():
            break
        tot = np.zeros_like(out)
        cnt = np.zeros_like(out)
        for dj, di in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            sh = _shift(out, dj, di, np.nan)
            ok = np.isfinite(sh)
            tot += np.where(ok, sh, 0.0)
            cnt += ok
        fill = nan & (cnt > 0)
        out[fill] = tot[fill] / cnt[fill]
    return out


def scan_obstacles(points: np.ndarray, pose: Tuple[float, float, float], res: float = 0.2, size_m: float = 24.0,
                   min_h: float = 0.22, max_h: float = 2.05, ground_m: float = 0.8, min_points: int = 2,
                   half_length: float = 1.29, half_width: float = 0.785, hull_pad: float = 0.15,
                   side_pad: Optional[float] = None,
                   margin_m: float = 0.25, ground_z: float = 0.0, below_m: float = 0.25,
                   max_grade: float = 0.12, max_slope: float = 0.47, slope_base_m: float = 0.8,
                   object_spread_m: float = 0.15, high_surface_m: float = 0.9,
                   plane_back_m: float = 3.5, plane_ahead_m: float = 4.5, plane_side_m: float = 1.6) -> ObstacleGrid:
    """The LiDAR's latest scans (points: (N, 3) in odom; no memory, so nothing a mistake left behind) as OBJECTS
    and TERRAIN (2026-12-15, LoNG's height grid: "bukan diskrit obstacle atau bukan berdasarkan ketinggian").

    Objects (hard: the path does not cross them): a cell where at least min_points of its points stand min_h..
    max_h above the local ground (the lowest cell within ground_m) AND something stands IN the cell (its points
    spread object_spread_m or more: a post, a wall, a person, a vehicle's side, a step's face), or its surface
    lies high_surface_m or more above the local ground (a car's roof, low branches with no ground under them).
    Terrain: everything else with points, raised or not: a bank, a ramp, a berm, a slab's top. Its height is kept
    RELATIVE TO THE VEHICLE'S OWN CONTOUR (dz): a plane fitted to the ground just ahead of and behind the vehicle,
    along its own track (plane_*), so a road that climbs evenly is level and a bank beside it is not. height_cost
    turns dz into a smooth cost the planners add up: the vehicle keeps to ground at its own level where there is
    some. Only what it physically cannot climb stays hard: steeper than max_slope (0.47 = 25 deg).
    The vehicle's own body (hull + hull_pad, side_pad at the sides) is left out; points lower than the ground
    could be (wet-ground mirror images) are dropped first (2026-12-13)."""
    x0, y0, yaw = pose
    n = int(round(size_m / res))
    ox, oy = x0 - n * res / 2.0, y0 - n * res / 2.0
    P = np.asarray(points, float).reshape(-1, 3)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = P[:, 0] - x0, P[:, 1] - y0
    f, l = dx * c + dy * s, -dx * s + dy * c
    keep = ~((np.abs(f) < half_length + hull_pad) & (np.abs(l) < half_width + (hull_pad if side_pad is None
                                                                               else side_pad)))
    keep &= P[:, 2] >= ground_z - below_m - max_grade * np.hypot(f, l)
    P = P[keep]
    i = np.floor((P[:, 0] - ox) / res).astype(int)
    j = np.floor((P[:, 1] - oy) / res).astype(int)
    ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
    P, k = P[ok], (j[ok] * n + i[ok])
    # Per cell: its own ground (the 25th percentile of its heights: a post's cell still shows the ground round
    # the post), its median (the local ground below is the lowest MEDIAN near: a few mirror points on wet ground
    # pull a minimum down, 2026-12-13) and its spread (10th..90th percentile: something standing in it).
    own = np.full(n * n, np.nan)
    med = np.full(n * n, np.inf)
    spread = np.zeros(n * n)
    if len(k):
        order = np.lexsort((P[:, 2], k))
        ks, zs = k[order], P[order, 2]
        cells, start, count = np.unique(ks, return_index=True, return_counts=True)
        own[cells] = zs[start + count // 4]
        med[cells] = zs[start + count // 2]
        spread[cells] = zs[start + np.minimum(count - 1, (count * 9) // 10)] - zs[start + count // 10]
    own, med, spread = own.reshape(n, n), med.reshape(n, n), spread.reshape(n, n)
    g = max(1, int(round(ground_m / res)))
    ground = med.copy()
    for dj in range(-g, g + 1):
        for di in range(-g, g + 1):
            if di or dj:
                ground = np.minimum(ground, _shift(med, dj, di, np.inf))
    h = P[:, 2] - ground.reshape(-1)[k]
    band = (h >= min_h) & (h <= max_h)
    count = np.bincount(k[band], minlength=n * n).reshape(n, n)
    seen = np.isfinite(med)
    with np.errstate(invalid="ignore"):
        raised = own - ground                                     # the cell's surface above the local ground
        objects = (count >= min_points) & ((spread >= object_spread_m) | (raised >= high_surface_m))
        terrain = seen & ~objects & ~(raised >= high_surface_m)
    height = np.where(terrain, own, np.nan)
    # The vehicle's own contour: the ground ahead of and behind it, along its track (not beside it: a bank there
    # would tilt it), as a plane z0 + a f + b l; a horizontal one where too little is seen.
    jj, ii = np.mgrid[0:n, 0:n]
    cx_, cy_ = ox + (ii + 0.5) * res - x0, oy + (jj + 0.5) * res - y0
    cf, cl = cx_ * c + cy_ * s, -cx_ * s + cy_ * c
    track = terrain & (np.abs(cl) <= plane_side_m) & (cf >= -plane_back_m) & (cf <= plane_ahead_m) \
        & (np.abs(cf) >= half_length + hull_pad)
    z0, a_, b_ = float(np.nanmedian(height[track])) if track.any() else ground_z, 0.0, 0.0
    if track.sum() >= 12:
        A = np.column_stack([np.ones(int(track.sum())), cf[track], cl[track]])
        zt = height[track]
        use = np.ones(len(zt), bool)
        for _ in range(2):                                        # least squares, the outliers out once
            sol, *_ = np.linalg.lstsq(A[use], zt[use], rcond=None)
            res_ = np.abs(A @ sol - zt)
            use = res_ < max(0.06, 2.5 * float(np.median(res_)))
            if use.sum() < 12:
                break
        z0, a_, b_ = float(sol[0]), float(np.clip(sol[1], -0.35, 0.35)), float(np.clip(sol[2], -0.35, 0.35))
    elif not track.any():
        near = terrain & (np.hypot(cf, cl) < 5.0)
        if near.any():
            z0 = float(np.nanmedian(height[near]))
    dz = height - (z0 + a_ * cf + b_ * cl)
    # What it cannot climb (the physical limit only; below it the height cost decides)
    steep = np.zeros((n, n), bool)
    if max_slope > 0:
        kk = max(1, int(round(slope_base_m / (2 * res))))
        gx = (_shift(height, 0, -kk, np.nan) - _shift(height, 0, kk, np.nan)) / (2 * kk * res)
        gy = (_shift(height, -kk, 0, np.nan) - _shift(height, kk, 0, np.nan)) / (2 * kk * res)
        with np.errstate(invalid="ignore"):
            slope = np.hypot(np.nan_to_num(gx), np.nan_to_num(gy))
            steep = np.isfinite(height) & (np.isfinite(gx) | np.isfinite(gy)) & (slope > max_slope)
    data = np.where(seen, 0, -1).astype(np.int16)
    data[objects | steep] = 100
    og = ObstacleGrid(data.ravel(), n, n, res, ox, oy, lethal=100, margin_m=margin_m)
    filled = _fill_gaps(np.where(steep | objects, np.nan, height))     # the rings' gaps, not objects' cells
    filled[objects | steep] = np.nan
    og.height = filled
    og.dz = filled - (z0 + a_ * cf + b_ * cl)
    og.steep = steep
    og.plane = (z0, a_, b_, x0, y0, yaw)
    return og


# ── the path down the road ──────────────────────────────────────────────────

@dataclass
class PathParams:
    length_m: float = 14.0        # how far ahead (the camera sees ~15 m of ground usefully)
    step_m: float = 0.5
    search_m: float = 6.0         # across the road, each side of the straight-on point
    min_width_m: float = 1.9      # the vehicle (1.57 m) + a margin: narrower is not a way through
    wide_m: float = 7.0           # wider than this is a yard / open ground, not a lane: head for the goal in it
    edge_m: float = 1.1           # in a yard, the centre line keeps this far from the edge (half width + margin)
    road_p: float = 0.5           # road probability that counts as road
    block_p: float = 0.5          # blocked probability that splits the road
    min_turn_radius_m: float = 3.4
    blind_m: float = 4.0          # the deck hides the ground this far ahead of the camera: straight on through it
    aim_m: float = 2.5            # the road's middle is looked for this far ahead of each step (pure pursuit):
                                  # nearer zig-zags across the middle, further cuts the bends
    goal_weight: float = 1.0      # at a fork: how much the goal direction counts against staying on course
    half_width_m: float = 0.79    # the vehicle's outline, checked against the LiDAR's obstacles at each point
    half_length_m: float = 1.29
    look_m: float = 5.0           # each step's turn is rolled out this far and must keep the outline clear:
                                  # far enough to swing round a post (3.4 m turning radius + the front overhang)
    turns: int = 9                # the turns tried per step, from hard left to hard right ("tentacles")


@dataclass
class VisionPath:
    points: List[Tuple[float, float, float]]   # (x, y, yaw) in odom, from the vehicle on
    end: str                                   # why it stops: "length", "road ends", "not seen", "blocked",
                                               # "obstacle (LiDAR)"
    seen_m: float                              # how much of it is on road the camera saw


def _rollout(obstacles: ObstacleGrid, mem: Optional[RoadMemory], x: float, y: float, h: float, dh: float,
             prm: PathParams, n: int) -> Tuple[int, bool]:
    """Turning dh per step for n steps of step_m: for how many the outline stays clear of obstacles, and
    whether the centre stays on the road the camera saw (or on ground it has not seen) for those."""
    hs = h + dh * np.arange(1, n + 1)
    xs = x + prm.step_m * np.cumsum(np.cos(hs))
    ys = y + prm.step_m * np.cumsum(np.sin(hs))
    across = np.arange(-prm.half_width_m, prm.half_width_m + 1e-9, obstacles.res)[None, None, :]
    along = np.array([-prm.half_length_m, 0.0, prm.half_length_m])[None, :, None]
    c, s = np.cos(hs)[:, None, None], np.sin(hs)[:, None, None]
    px = xs[:, None, None] + along * c - across * s
    py = ys[:, None, None] + along * s + across * c
    hit = obstacles.blocked(px, py).reshape(n, -1).any(axis=1)
    clear = int(np.argmax(hit)) if hit.any() else n
    if mem is None:
        return clear, True
    r, b = mem.sample(xs, ys)
    off = ~np.isnan(r) & ((np.nan_to_num(r) < prm.road_p) | (b >= prm.block_p))
    return clear, not off[:max(clear, 1)].any()


def _steer_clear(obstacles: Optional[ObstacleGrid], mem: Optional[RoadMemory], x: float, y: float, h: float,
                 desired: float, prm: PathParams) -> Optional[float]:
    """The turn for this step: `desired` (the road's middle, the goal) if its roll-out keeps the outline clear
    for look_m; else the turn nearest to it that does (round an obstacle); else, when no turn gets past (a wall
    across the road), the one nearest to `desired` that is clear for the next step: on towards it, no last-moment
    swerve, and the path ends before it. A turn only gets past if it also keeps to the road the camera sees
    (drivable = road AND free): dodging a wall by driving off the road is not a way past (2026-12-13). Already
    off the road, that condition is dropped. None: no turn is clear even for one step."""
    if obstacles is None:
        return desired
    max_dh = prm.step_m / prm.min_turn_radius_m
    n = max(1, int(round(prm.look_m / prm.step_m)))
    cands = [desired] + sorted(np.linspace(-max_dh, max_dh, prm.turns).tolist(), key=lambda d: abs(d - desired))
    keep_road = True
    if mem is not None:
        r0, _ = mem.sample(np.array([x]), np.array([y]))
        keep_road = bool(np.isnan(r0[0]) or r0[0] >= prm.road_p)
    fallback = None
    for d in cands:
        clear, on_road = _rollout(obstacles, mem, x, y, h, d, prm, n)
        if clear == n and (on_road or not keep_road):
            return d
        if clear >= 1 and fallback is None:
            fallback = d
    return fallback


def _outline_hits(obstacles: Optional[ObstacleGrid], x: float, y: float, h: float, prm: PathParams,
                  rear: bool = True) -> bool:
    """Would the vehicle's outline at (x, y, h) touch a (grown) obstacle? Its rear, middle and front, across
    (rear False: middle and front only)."""
    if obstacles is None:
        return False
    c, s = math.cos(h), math.sin(h)
    across = np.arange(-prm.half_width_m, prm.half_width_m + 1e-9, obstacles.res)
    for along in ((-prm.half_length_m, 0.0, prm.half_length_m) if rear else (0.0, prm.half_length_m)):
        px, py = x + along * c, y + along * s
        if obstacles.blocked(px - across * s, py + across * c).any():
            return True
    return False


def centerline(mem: RoadMemory, pose: Tuple[float, float, float], goal: Optional[XY],
               prm: PathParams = PathParams(), obstacles: Optional[ObstacleGrid] = None) -> VisionPath:
    """The path along the road from pose (odom x, y, yaw), towards goal (odom, or None: along the road), clear
    of what the LiDAR mapped (obstacles: the terrain costmap's lethal cells, or None)."""
    x, y, h = pose
    pts = [(x, y, h)]
    offs = np.arange(-prm.search_m, prm.search_m + 1e-9, mem.res)
    max_dh = prm.step_m / prm.min_turn_radius_m
    steps = int(round(prm.length_m / prm.step_m))
    seen_m, end, started = 0.0, "length", False
    for k in range(1, steps + 1):
        cx, cy = x + prm.aim_m * math.cos(h), y + prm.aim_m * math.sin(h)
        nx, ny = -math.sin(h), math.cos(h)
        r, b = mem.sample(cx + offs * nx, cy + offs * ny)
        seen = ~np.isnan(r)
        if not seen.any():
            if not started and (k - 1) * prm.step_m + prm.aim_m <= prm.blind_m:
                dh = _steer_clear(obstacles, mem, x, y, h, 0.0, prm)  # the deck's shadow: straight on, round
                if dh is None:                                         # what the LiDAR sees there
                    end = "obstacle (LiDAR)"
                    break
                h = _wrap(h + dh)
                x, y = x + prm.step_m * math.cos(h), y + prm.step_m * math.sin(h)
                pts.append((x, y, h))
                continue
            end = "not seen"
            break
        road_ok = seen & (np.nan_to_num(r) >= prm.road_p)
        road = road_ok & (b < prm.block_p)
        lidar = None
        if obstacles is None:
            segs = _segments(road, offs, mem.res, prm.min_width_m)
        else:
            # Where the vehicle can be across the road: free of the LiDAR's obstacles here AND over the look_m
            # beyond (swept along the heading), so a post ahead moves the road's middle to its free side now,
            # while there is room to swing round it; with no such room (a wall across), only here.
            lidar = obstacles.blocked(cx + offs * nx, cy + offs * ny)
            ds = np.arange(0.0, prm.look_m + 1e-9, prm.step_m)[:, None]
            swept = obstacles.blocked(cx + ds * math.cos(h) + offs[None, :] * nx,
                                      cy + ds * math.sin(h) + offs[None, :] * ny).any(axis=0)
            segs = (_segments(road & ~swept, offs, mem.res, prm.min_width_m)
                    or _segments(road & ~lidar, offs, mem.res, prm.min_width_m))
        if not segs:
            if lidar is not None and (road_ok & lidar).any():
                end = "obstacle (LiDAR)"
            else:
                end = "blocked" if road_ok.any() else "road ends"
            break
        o_goal = None
        if goal is not None:
            o_goal = (goal[0] - cx) * nx + (goal[1] - cy) * ny
        best, best_cost, best_o = None, math.inf, 0.0
        for lo, hi in segs:
            if hi - lo > prm.wide_m and o_goal is not None:
                o_des = min(max(o_goal, lo + prm.edge_m), hi - prm.edge_m)
            else:
                o_des = 0.5 * (lo + hi)
            stay = 0.0 if lo <= 0.0 <= hi else min(abs(lo), abs(hi))
            go = abs(o_des - o_goal) / prm.search_m if o_goal is not None else 0.0
            cost = stay + prm.goal_weight * go
            if cost < best_cost:
                best, best_cost, best_o = (lo, hi), cost, o_des
        desired = max(-max_dh, min(max_dh, math.atan2(best_o, prm.aim_m)))
        dh = _steer_clear(obstacles, mem, x, y, h, desired, prm)
        if dh is None:
            end = "obstacle (LiDAR)"                # every turn would touch it: the path stops before
            break
        h = _wrap(h + dh)
        x, y = x + prm.step_m * math.cos(h), y + prm.step_m * math.sin(h)
        pts.append((x, y, h))
        seen_m += prm.step_m
        started = True
    if not started:
        return VisionPath([], end, 0.0)
    smooth = _smooth(pts)
    if obstacles is not None and any(_outline_hits(obstacles, *p, prm) for p in smooth[1:]):
        smooth = pts                                # smoothing cut into a margin: the checked points as they are
    return VisionPath(smooth, end, seen_m)


def _segments(mask: np.ndarray, offs: np.ndarray, res: float, min_width: float) -> List[Tuple[float, float]]:
    """Contiguous True runs as (lo, hi) offsets, at least min_width wide."""
    out = []
    i, n = 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            lo, hi = offs[i] - res / 2, offs[j] + res / 2
            if hi - lo >= min_width:
                out.append((lo, hi))
            i = j + 1
        else:
            i += 1
    return out


def _smooth(pts: List[Tuple[float, float, float]]) -> List[Tuple[float, float, float]]:
    """A 3-point moving average of the positions (ends kept), the yaw from the neighbours."""
    if len(pts) < 3:
        return pts
    xy = np.array([(p[0], p[1]) for p in pts])
    s = xy.copy()
    s[1:-1] = (xy[:-2] + xy[1:-1] + xy[2:]) / 3.0
    out = []
    for i in range(len(s)):
        a, b = s[max(i - 1, 0)], s[min(i + 1, len(s) - 1)]
        out.append((float(s[i, 0]), float(s[i, 1]), math.atan2(b[1] - a[1], b[0] - a[0])))
    return out


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class FreeWay:
    yaw: float              # odom: the direction to drive
    turn: float             # from the vehicle's heading, + left: more than ~35 deg is a pivot first
    length_m: float         # how far that way is clear


def pivot_room(obstacles: ObstacleGrid, x: float, y: float, prm: PathParams) -> bool:
    """Can the vehicle turn on the spot here: is the circle its corners sweep clear of (grown) obstacles?"""
    r = math.hypot(prm.half_length_m, prm.half_width_m)
    g = np.arange(-r, r + 1e-9, obstacles.res)
    X, Y = np.meshgrid(g, g)
    disk = X * X + Y * Y <= r * r
    return not obstacles.blocked(x + X[disk], y + Y[disk]).any()


def free_way(obstacles: ObstacleGrid, pose: Tuple[float, float, float], goal: Optional[XY],
             prm: PathParams = PathParams(), prev_yaw: Optional[float] = None, step_deg: float = 10.0,
             min_m: float = 5.0, max_m: float = 8.0, min_seen: float = 0.6,
             pivot_deg: float = 35.0, w_height: float = 2.0, max_height_cost: float = 0.6) -> Optional[FreeWay]:
    """The way out the LiDAR sees when the camera sees none (it looks ahead only; the LiDAR all round): the
    direction, all round the vehicle, whose straight corridor keeps the vehicle's outline clear of obstacles
    for at least min_m, over ground the LiDAR saw free (min_seen of it, past the first 1.5 m, which the hull
    hides), with room to turn on the spot if it is more than pivot_deg off the heading. Of those: nearest to
    the goal's direction (the GPS route), else the smallest turn; the previous choice is kept while it still
    holds, so a pivot does not switch sides half way (2026-12-13: forward a parked truck, to the right an empty
    road only the LiDAR could see)."""
    x, y, h = pose
    n = max(1, int(round(max_m / prm.step_m)))
    room = None
    best, best_key = None, math.inf
    g_yaw = math.atan2(goal[1] - y, goal[0] - x) if goal is not None else None
    for deg in np.arange(-180.0, 180.0, step_deg):
        turn = math.radians(deg)
        yaw = _wrap(h + turn)
        if abs(deg) > pivot_deg:
            if room is None:
                room = pivot_room(obstacles, x, y, prm)
            if not room:
                continue
        clear, _ = _rollout(obstacles, None, x, y, yaw, 0.0, prm, n)
        length = clear * prm.step_m
        if length < min_m:
            continue
        d = np.arange(1.5, length + 1e-9, obstacles.res)
        if d.size and obstacles.seen_free(x + d * math.cos(yaw), y + d * math.sin(yaw)).mean() < min_seen:
            continue
        key = abs(turn) if g_yaw is None else abs(_wrap(yaw - g_yaw)) + 0.3 * abs(turn)
        if getattr(obstacles, "dz", None) is not None and d.size:   # off the vehicle's level: up a bank, no
            hc = height_cost(obstacles.dz_at(x + d * math.cos(yaw), y + d * math.sin(yaw)))
            if np.isfinite(hc).any():
                mc = float(np.nanmean(hc))
                if mc > max_height_cost:
                    continue
                key += w_height * mc
        if prev_yaw is not None and abs(_wrap(yaw - prev_yaw)) < math.radians(15.0):
            key -= 0.35
        if key < best_key:
            best, best_key = FreeWay(yaw, turn, length), key
    return best


def straight_path(pose: Tuple[float, float, float], yaw: float, length_m: float,
                  step_m: float = 0.5) -> List[Tuple[float, float, float]]:
    """From the vehicle, straight along yaw: the first pose already pointing that way (the mission turns on the
    spot to it first when it is far off the heading)."""
    x, y, _ = pose
    k = int(length_m / step_m)
    return [(x + i * step_m * math.cos(yaw), y + i * step_m * math.sin(yaw), yaw) for i in range(k + 1)]


# ── keeping to the camera's road through a bad moment (2026-12-15 "tidak tiba-tiba ganti ke GPS mode") ─────

def path_length(pts) -> float:
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])))


def trim_to_vehicle(pts, pose: Tuple[float, float, float], max_off_m: float = 1.5,
                    max_yaw_deg: float = 60.0) -> Optional[list]:
    """A path planned a moment ago (odom poses), from where the vehicle is now on: what is behind it dropped.
    None when the vehicle is no longer on it: further off it than max_off_m, or turned more than max_yaw_deg
    away from it (it pivoted, it took another way)."""
    if len(pts) < 2:
        return None
    xy = np.array([(p[0], p[1]) for p in pts], float)
    d = np.hypot(xy[:, 0] - pose[0], xy[:, 1] - pose[1])
    i = int(np.argmin(d))
    if d[i] > max_off_m:
        return None
    j = min(i + 1, len(pts) - 1)
    a = pts[max(j - 1, 0)]
    b = pts[j]
    if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-6:
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if abs(math.atan2(math.sin(yaw - pose[2]), math.cos(yaw - pose[2]))) > math.radians(max_yaw_deg):
            return None
    out = list(pts[i:])
    return out if len(out) >= 2 else None


def band_share(mask: np.ndarray, top: float = 0.55, side: float = 0.2) -> float:
    """How much of the band of the image right ahead of the vehicle (the bottom rows from top on, the middle
    without side on each side) is road."""
    h, w = mask.shape[:2]
    band = mask[int(h * top):, int(w * side): max(int(w * side) + 1, int(w * (1.0 - side)))]
    return float((band > 0).mean()) if band.size else 0.0


class ShareWatch:
    """A frame whose road suddenly shrinks to less than drop x the usual share in the band ahead is a bad frame,
    not a new road: a shadow, the sun in the lens, a frame the segmentation missed (2026-12-14 "segmentasi hilang
    2"). Up to max_skip in a row are left out (the road memory, the colour model's lessons, the plan keep the
    last good one); a change that lasts is the scene itself (a turn, the road ends): taken."""

    def __init__(self, drop: float = 0.4, min_usual: float = 0.15, max_skip: int = 2, alpha: float = 0.25):
        self.drop, self.min_usual, self.max_skip, self.alpha = drop, min_usual, max_skip, alpha
        self.usual: Optional[float] = None
        self.skipped = 0
        self.ignored = 0

    def ok(self, share: float) -> bool:
        if self.usual is None:
            self.usual = share
            return True
        if self.usual >= self.min_usual and share < self.drop * self.usual and self.skipped < self.max_skip:
            self.skipped += 1
            self.ignored += 1
            return False
        if self.skipped >= self.max_skip:            # it lasted: the scene changed
            self.usual = share
        else:
            self.usual = (1.0 - self.alpha) * self.usual + self.alpha * share
        self.skipped = 0
        return True


class PathArbiter:
    """Which path goes out each tick (2026-12-14: 22 switches camera <-> GPS route in 10 min, each one a brake
    and a jump of the path).

    - "camera": the camera's path this tick, usable (long enough, not heading away from the route);
    - "held": none this tick, but the last usable one is at most hold_s old: that one, from where the vehicle is
      (the caller trims it and cuts it at the LiDAR's obstacles now; too short then: held_failed());
    - "fallback": the GPS route / the LiDAR's way out, only after fallback_after_s without a usable camera path;
      back to the camera after return_s of usable ones in a row (one good frame is not the road back);
    - "wait": in between: the camera's short path (cut before something) or none: the mission stops and waits.
    """

    def __init__(self, hold_s: float = 3.0, fallback_after_s: float = 2.0, return_s: float = 0.6):
        self.hold_s, self.fallback_after_s, self.return_s = hold_s, fallback_after_s, return_s
        self.src: Optional[str] = None           # what went out last: camera / held / route / lidar / wait
        self.t_ok = -math.inf                    # the last tick with a usable camera path
        self.ok_since: Optional[float] = None    # usable camera paths in a row since
        self.good = None                         # (plan time, odom poses): the last usable camera path, uncut

    def on_fallback(self) -> bool:
        return self.src in ("route", "lidar")

    def step(self, now: float, usable: bool, pts=None, plan_t: Optional[float] = None) -> str:
        if usable:
            self.t_ok = now
            if self.ok_since is None:
                self.ok_since = now
            if pts is not None:
                self.good = (now if plan_t is None else plan_t, list(pts))
        else:
            self.ok_since = None
        if usable and (not self.on_fallback() or now - self.ok_since >= self.return_s):
            return "camera"
        if not self.on_fallback() and self.good is not None and now - self.good[0] <= self.hold_s:
            return "held"
        return self.held_failed(now)

    def held_failed(self, now: float) -> str:
        return "fallback" if (self.on_fallback() or now - self.t_ok >= self.fallback_after_s) else "wait"

    def without_camera_s(self, now: float) -> float:
        return now - self.t_ok


def _height_rgb(dz: np.ndarray) -> np.ndarray:
    """LoNG's height grid: grey at the vehicle's level, green deepening the higher, blue the lower (RGB)."""
    a = np.clip((np.abs(dz) - 0.04) / 0.45, 0.0, 1.0)[..., None]
    grey = np.array([128, 128, 134], float)
    up_l, up_d = np.array([175, 225, 165], float), np.array([20, 105, 45], float)
    dn_l, dn_d = np.array([170, 200, 240], float), np.array([30, 65, 165], float)
    up = up_l * (1 - a) + up_d * a
    dn = dn_l * (1 - a) + dn_d * a
    out = np.where((dz >= 0.04)[..., None], up, np.where((dz <= -0.04)[..., None], dn, grey))
    return out.astype(np.uint8)


ROAD_NO_HEIGHT = ((88, 88, 96), (48, 48, 54))   # hatched grey: road to the camera, no height from the LiDAR


def render_bev(mem: RoadMemory, obstacles: Optional[ObstacleGrid], pose: Tuple[float, float, float],
               size: Tuple[int, int] = (420, 540), ahead: Tuple[float, float] = (-3.0, 18.0),
               side_m: float = 12.0) -> Tuple[np.ndarray, callable]:
    """What the path is planned on, from above, the vehicle pointing up: an (h, w, 3) RGB picture and a function
    odom (x, y) -> pixel (u, v) to draw on it. LoNG's height grid (2026-12-15): the LiDAR's ground grey at the
    vehicle's own level, green the higher, blue the lower; red: objects (grown by the margin); brown: too steep to
    climb; the camera's road as a white outline (hatched grey where the LiDAR has no height: right in front of the
    bumper the hull hides the ground from the LiDAR on the rear hoop; 2026-12-15 the dim green that was there read
    as "much higher", or as the vehicle itself); orange: blocked
    by the camera (segmentation risk); dark: not seen."""
    h, w = size
    x0, yaw = (pose[0], pose[1]), pose[2]
    fwd = np.linspace(ahead[1], ahead[0], h)[:, None]           # rows: far (top) to behind (bottom)
    left = np.linspace(side_m, -side_m, w)[None, :]             # columns: left to right
    c, s = math.cos(yaw), math.sin(yaw)
    X = x0[0] + fwd * c - left * s
    Y = x0[1] + fwd * s + left * c
    r, b = mem.sample(X, Y)
    img = np.empty((h, w, 3), np.uint8)
    img[:] = (28, 28, 32)
    seen = ~np.isnan(r)
    road = seen & (np.nan_to_num(r) >= 0.5)
    hatch = ((np.arange(h)[:, None] + np.arange(w)[None, :]) % 6) < 2
    unknown = np.where(hatch[..., None], np.array(ROAD_NO_HEIGHT[0], np.uint8), np.array(ROAD_NO_HEIGHT[1], np.uint8))
    img[road] = unknown[road]                                   # the camera's road where the LiDAR has no height
    if obstacles is not None:
        if getattr(obstacles, "dz", None) is not None:
            DZ = obstacles.dz_at(X, Y)
            known = np.isfinite(DZ)
            img[known] = _height_rgb(DZ[known])
        elif getattr(obstacles, "free", None) is not None:   # no heights (the costmap): free / road as before
            img[obstacles.seen_free(X, Y)] = (30, 85, 90)
            img[road] = unknown[road]
    edge = np.zeros((h, w), bool)                               # the camera's road: its outline
    edge[:, 1:] |= road[:, 1:] != road[:, :-1]
    edge[1:, :] |= road[1:, :] != road[:-1, :]
    img[edge] = (235, 235, 235)
    img[seen & (b >= 0.5)] = (230, 140, 30)
    if obstacles is not None:
        img[obstacles.blocked(X, Y)] = (210, 40, 40)
        st = getattr(obstacles, "steep", None)
        if st is not None and st.any():
            img[obstacles._look(st, X, Y)] = (150, 85, 35)
    du = (w - 1) / (2 * side_m)
    dv = (h - 1) / (ahead[1] - ahead[0])

    def to_px(px, py):
        dx, dy = px - x0[0], py - x0[1]
        f = dx * c + dy * s
        l = -dx * s + dy * c
        return (side_m - l) * du, (ahead[1] - f) * dv
    return img, to_px


def route_direction_goal(route: Sequence[XY], here: XY, ahead_m: float, end_m: float = 6.0) -> Optional[XY]:
    """Where to head: the ROUTE'S direction, not the way to a GPS point. The vehicle is projected onto the route
    line; the route from there to ahead_m along it gives a vector; the goal is the vehicle plus that vector. A
    sideways offset (GPS ~2-3 m, an OSM line a few metres off the real road) then changes nothing: on a straight
    road it says "straight along it", before a junction it turns towards the right branch. 2026-12-14: the old
    goal (the bearing from the raw GPS fix to a route point 15 m ahead) pointed 15-24 deg off a straight road and
    the corridor steered into the verge ("jangan saklek sama koordinat gps, yang penting dia menyesuaikan").
    Within end_m of the route's end: the end itself (arriving is about the point)."""
    if len(route) < 2:
        return None
    best = (math.inf, 0, 0.0)
    for k, (a, b) in enumerate(zip(route, route[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        f = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((here[0] - a[0]) * dx + (here[1] - a[1]) * dy) / L2))
        d = math.hypot(a[0] + f * dx - here[0], a[1] + f * dy - here[1])
        if d < best[0]:
            best = (d, k, f)
    _, k, f = best
    a, b = route[k], route[k + 1]
    p0 = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
    left, pt, p1 = ahead_m, p0, None
    for q in route[k + 1:]:
        seg = math.hypot(q[0] - pt[0], q[1] - pt[1])
        if seg >= left and seg > 0:
            p1 = (pt[0] + left / seg * (q[0] - pt[0]), pt[1] + left / seg * (q[1] - pt[1]))
            break
        left -= seg
        pt = q
    if p1 is None:                                    # less than ahead_m of route left
        if ahead_m - left < end_m:
            return tuple(route[-1])
        p1 = tuple(route[-1])
    return (here[0] + p1[0] - p0[0], here[1] + p1[1] - p0[1])


def goal_along(route: Sequence[XY], here: XY, ahead_m: float) -> Optional[XY]:
    """The point ahead_m along route past its point nearest `here` (the route's end if shorter)."""
    if len(route) < 2:
        return None
    d = [math.hypot(p[0] - here[0], p[1] - here[1]) for p in route]
    i = int(np.argmin(d))
    left = ahead_m
    for a, b in zip(route[i:], route[i + 1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= left and seg > 0:
            f = left / seg
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        left -= seg
    return tuple(route[-1])
