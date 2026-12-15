"""Where to drive next: a point a few metres ahead on the live terrain costmap. Pure Python.

Nav2 plans and drives inside the terrain map's 20 x 20 m window. The mission is
kilometres long. In between sits this: every second, given where the route
wants to go (a target point ~8 m along it), pick the best point the vehicle can
actually reach on the fine costmap, and hand that to Nav2 as its goal.

Candidates sit on rings around the vehicle, every few degrees. Each is scored:

    terrain    the cost along the straight line to it (three parallel lines,
               for the vehicle's width) and at it — lethal anywhere: rejected
    heading    how far it turns away from the target's direction
    progress   whether it gets closer to the target
    memory     a penalty from what the mission has learned (places that
               trapped it before)

So on a trail it follows the route; with a log across the route it picks the
gap; with water ahead (the VLM's risk) it prefers the dry way round.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

XY = Tuple[float, float]


@dataclass
class Costmap:
    """An OccupancyGrid's contents: 0..100, -1 unknown, row-major from (ox, oy), not rotated."""

    width: int
    height: int
    res: float
    ox: float
    oy: float
    data: Sequence[int]

    def value(self, x: float, y: float) -> Optional[int]:
        i = int((x - self.ox) / self.res)
        j = int((y - self.oy) / self.res)
        if 0 <= i < self.width and 0 <= j < self.height:
            return self.data[j * self.width + i]
        return None

    def cells(self, stride: int = 1):
        """(x, y, cost) of every known cell (centres), for TerrainMemory."""
        w, r = self.width, self.res
        for j in range(0, self.height, stride):
            row = j * w
            y = self.oy + (j + 0.5) * r
            for i in range(0, w, stride):
                v = self.data[row + i]
                if v >= 0:
                    yield (self.ox + (i + 0.5) * r, y, v)


@dataclass
class Subgoal:
    x: float
    y: float
    yaw: float
    score: float
    is_target: bool = False


def _ray(cm: Costmap, x0: float, y0: float, ang: float, length: float, skip: float, lethal: int,
         unknown_cost: float) -> Optional[float]:
    """Mean cost along a ray, None if it crosses a lethal cell. Outside the map counts as unknown."""
    c, s = math.cos(ang), math.sin(ang)
    step = max(cm.res, 0.1)
    n = 0
    total = 0.0
    d = skip
    while d <= length:
        v = cm.value(x0 + c * d, y0 + s * d)
        if v is not None and v >= lethal:
            return None
        total += unknown_cost if v is None or v < 0 else v
        n += 1
        d += step
    return total / n if n else 0.0


def select(cm: Costmap, robot: XY, target: XY, radii: Sequence[float] = (6.0, 8.5), step_deg: float = 7.5,
           lethal: int = 85, unknown_cost: float = 45.0, skip_m: float = 1.6, half_width: float = 0.9,
           w_cost: float = 1.0, w_head: float = 0.7, w_prog: float = 1.0, w_mem: float = 1.0,
           memory: Optional[Callable[[float, float], float]] = None,
           avoid: Sequence[Tuple[XY, float]] = (), prev: Optional[XY] = None,
           w_stick: float = 0.0) -> Optional[Subgoal]:
    """The best reachable point toward `target`. `avoid`: (point, radius) areas to stay out of (failed goals).
    `prev`, the sub-goal chosen last: a candidate w_stick worse per 4 m away from it, so a flicker in the costmap
    does not move the goal (every 0.5 s it jumped up to 4.5 m sideways, and Nav2 replanned from scratch each
    time, 2026-12-10). None if every candidate is blocked."""
    rx, ry = robot
    d_t = math.hypot(target[0] - rx, target[1] - ry)
    b_t = math.atan2(target[1] - ry, target[0] - rx)
    rings = sorted({min(r, d_t) for r in radii if min(r, d_t) > skip_m + 0.5}) or ([d_t] if d_t > 0.3 else [])
    best: Optional[Subgoal] = None
    angles = [k * step_deg for k in range(int(180 / step_deg) + 1)]
    angles = sorted(set(angles + [-a for a in angles]))
    for r in rings:
        for a in angles:
            ang = b_t + math.radians(a)
            cx, cy = rx + r * math.cos(ang), ry + r * math.sin(ang)
            if any(math.hypot(cx - p[0], cy - p[1]) < rad for p, rad in avoid):
                continue
            end = cm.value(cx, cy)
            if end is None:
                continue                                   # outside the map: nothing known to drive to
            if end >= lethal:
                continue
            costs = []
            for off in (-half_width, 0.0, half_width):
                ox, oy = rx - math.sin(ang) * off, ry + math.cos(ang) * off
                m = _ray(cm, ox, oy, ang, r, skip_m, lethal, unknown_cost)
                if m is None:
                    costs = None
                    break
                costs.append(m)
            if costs is None:
                continue
            terrain = 0.7 * max(costs) + 0.3 * (unknown_cost if end < 0 else end)
            heading = abs(a) / 180.0
            progress = (math.hypot(target[0] - cx, target[1] - cy) - d_t) / max(r, 1e-6)
            mem = memory(cx, cy) if memory else 0.0
            score = w_cost * terrain / 100.0 + w_head * heading + w_prog * progress + w_mem * mem
            if prev is not None and w_stick > 0.0:
                score += w_stick * min(math.hypot(cx - prev[0], cy - prev[1]) / 4.0, 1.0)
            is_target = abs(r - d_t) < 1e-6 and a == 0
            if is_target:
                score -= 0.2                                    # the target itself, reachable: take it
            if best is None or score < best.score:
                best = Subgoal(cx, cy, ang, score, is_target)
    return best


@dataclass
class RouteTracker:
    """Where along the route the vehicle is, and the point `lookahead` metres further on."""

    route: List[XY]
    lookahead: float = 8.0
    goal_tol: float = 2.5
    window: int = 80

    def __post_init__(self):
        self.i = 0
        self.cum = [0.0]
        for a, b in zip(self.route, self.route[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))

    @property
    def length(self) -> float:
        return self.cum[-1]

    def update(self, robot: XY) -> Tuple[XY, bool, float]:
        """-> (target, done, remaining metres)."""
        if not self.route:
            return robot, True, 0.0
        hi = min(len(self.route), self.i + self.window)
        k = min(range(self.i, hi), key=lambda n: math.hypot(self.route[n][0] - robot[0], self.route[n][1] - robot[1]))
        self.i = max(self.i, k)
        end = self.route[-1]
        d_end = math.hypot(end[0] - robot[0], end[1] - robot[1])
        here = self.route[self.i]
        remaining = math.hypot(here[0] - robot[0], here[1] - robot[1]) + self.cum[-1] - self.cum[self.i]
        if d_end < self.goal_tol:
            return end, True, d_end
        j = self.i
        while j < len(self.route) - 1 and self.cum[j] - self.cum[self.i] < self.lookahead:
            j += 1
        return self.route[j], False, remaining


def route_window(tracker: "RouteTracker", length_m: float, back_pts: int = 2) -> List[Tuple[float, float, float]]:
    """The stretch of the route to hand the controller: from just behind where the vehicle is along it to
    length_m on (or the end), each point with the route's heading there: [(x, y, yaw)]."""
    r = tracker.route
    if not r:
        return []
    i0 = max(0, tracker.i - back_pts)
    j = tracker.i
    while j < len(r) - 1 and tracker.cum[j] - tracker.cum[tracker.i] < length_m:
        j += 1
    pts = r[i0:j + 1]
    if len(pts) == 1:
        return [(pts[0][0], pts[0][1], 0.0)]
    out = []
    for k, (x, y) in enumerate(pts):
        a, b = pts[max(0, k - 1)], pts[min(len(pts) - 1, k + 1)]
        out.append((x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
    return out


def heading_error(robot: Tuple[float, float, float], target: XY) -> float:
    """Signed angle (rad) from the vehicle's heading to the target: + = the target is to the left."""
    a = math.atan2(target[1] - robot[1], target[0] - robot[0]) - robot[2]
    return math.atan2(math.sin(a), math.cos(a))


def pivot_clear(cm: "Costmap", centre: XY, radius: float, lethal: int) -> bool:
    """Nothing lethal within `radius` of the centre: the circle the hull sweeps turning on the spot.
    Unknown cells (under and right round the hull, which no sensor sees) do not count against it."""
    step = max(cm.res, 0.1)
    n = int(math.ceil(radius / step))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, y = i * step, j * step
            if x * x + y * y > radius * radius:
                continue
            v = cm.value(centre[0] + x, centre[1] + y)
            if v is not None and v >= lethal:
                return False
    return True


class TrackAligner:
    """map -> odom from the vehicle's own track, with no compass: where the GPS put it (map, east-north) against
    where the LiDAR odometry put it (odom), over the last keep_m metres driven. The rotation that lays one track
    on the other is the heading. 2026-12-10: the V6X's compass, loose on the steel hull, read ~100 deg off;
    the route then lay to the side of a vehicle that faced straight down it.

    add() each GPS fix with the odometry pose at its time (a pair every step_m driven); solve() -> (x, y, yaw)
    of map -> odom, or None until min_track_m has been driven over a spread of at least min_spread_m."""

    def __init__(self, min_track_m: float = 8.0, keep_m: float = 60.0, step_m: float = 0.5,
                 min_spread_m: float = 6.0, max_rms_m: float = 3.0):
        self.min_track, self.keep, self.step = min_track_m, keep_m, step_m
        self.min_spread, self.max_rms = min_spread_m, max_rms_m
        self.pairs: List[Tuple[XY, XY]] = []          # (odom xy, map xy)
        self.last_rms: Optional[float] = None

    def add(self, odom_xy: XY, map_xy: XY) -> None:
        if self.pairs and math.hypot(odom_xy[0] - self.pairs[-1][0][0], odom_xy[1] - self.pairs[-1][0][1]) < self.step:
            return
        self.pairs.append((tuple(odom_xy), tuple(map_xy)))
        length = 0.0                                   # keep the last keep_m metres
        for k in range(len(self.pairs) - 1, 0, -1):
            a, b = self.pairs[k][0], self.pairs[k - 1][0]
            length += math.hypot(a[0] - b[0], a[1] - b[1])
            if length > self.keep:
                del self.pairs[:k]
                break

    def track_length(self) -> float:
        return sum(math.hypot(b[0][0] - a[0][0], b[0][1] - a[0][1]) for a, b in zip(self.pairs, self.pairs[1:]))

    def solve(self) -> Optional[Tuple[float, float, float]]:
        if len(self.pairs) < 6 or self.track_length() < self.min_track:
            return None
        ox = [p[0][0] for p in self.pairs]
        oy = [p[0][1] for p in self.pairs]
        if math.hypot(max(ox) - min(ox), max(oy) - min(oy)) < self.min_spread:
            return None                                # turning on the spot: no direction in it
        n = len(self.pairs)
        mo = (sum(ox) / n, sum(oy) / n)
        mm = (sum(p[1][0] for p in self.pairs) / n, sum(p[1][1] for p in self.pairs) / n)
        sxx = sxy = syx = syy = 0.0
        for (o, m) in self.pairs:
            ax, ay = o[0] - mo[0], o[1] - mo[1]
            bx, by = m[0] - mm[0], m[1] - mm[1]
            sxx += ax * bx
            sxy += ax * by
            syx += ay * bx
            syy += ay * by
        yaw = math.atan2(sxy - syx, sxx + syy)        # 2-D Umeyama / Procrustes: the rotation odom -> map
        c, s_ = math.cos(yaw), math.sin(yaw)
        tx = mm[0] - (c * mo[0] - s_ * mo[1])
        ty = mm[1] - (s_ * mo[0] + c * mo[1])
        rms = math.sqrt(sum((m[0] - (c * o[0] - s_ * o[1] + tx)) ** 2 + (m[1] - (s_ * o[0] + c * o[1] + ty)) ** 2
                            for o, m in self.pairs) / n)
        self.last_rms = rms
        if rms > self.max_rms:
            return None
        return (tx, ty, yaw)


class SmoothAnchor:
    """map -> odom (x, y, yaw), low-passed with time constant tau_s.

    map -> odom is where GPS puts the LiDAR odometry: it carries the GPS's wander. Standing still on the test
    ground the GPS moved 1.7 m in 15 s, map -> odom followed it, and the route (in map) slid up to 1.6 m
    sideways under the vehicle while the controller chased it (2026-12-10). The odometry itself drifts slowly,
    so a slow average keeps the route still under the vehicle and still lets the GPS correct it over minutes.
    A jump bigger than snap_m (a reset of the filter) is taken at once."""

    def __init__(self, tau_s: float = 60.0, snap_m: float = 10.0):
        self.tau, self.snap = tau_s, snap_m
        self.value: Optional[Tuple[float, float, float]] = None
        self.t = 0.0

    def update(self, cur: Tuple[float, float, float], now: float) -> Tuple[float, float, float]:
        v = self.value
        if v is None or math.hypot(cur[0] - v[0], cur[1] - v[1]) > self.snap:
            self.value, self.t = (float(cur[0]), float(cur[1]), float(cur[2])), now
            return self.value
        a = 1.0 if self.tau <= 0 else min(1.0, max(0.0, (now - self.t) / self.tau))
        self.t = now
        dyaw = math.atan2(math.sin(cur[2] - v[2]), math.cos(cur[2] - v[2]))
        self.value = (v[0] + a * (cur[0] - v[0]), v[1] + a * (cur[1] - v[1]), v[2] + a * dyaw)
        return self.value


class StuckDetector:
    """No progress of `min_progress` metres toward the goal in `window_s` seconds = stuck."""

    def __init__(self, window_s: float = 30.0, min_progress: float = 1.5):
        self.window_s, self.min_progress = window_s, min_progress
        self.reset(0.0, math.inf)

    def reset(self, now: float, remaining: float) -> None:
        self.best = remaining
        self.t_best = now

    def update(self, now: float, remaining: float) -> bool:
        if remaining < self.best - self.min_progress or self.best == math.inf:
            self.best, self.t_best = remaining, now
            return False
        if now - self.t_best > self.window_s:
            self.reset(now, remaining)
            return True
        return False


def decimate(points: List[XY], min_step: float) -> List[XY]:
    if len(points) < 3:
        return list(points)
    out = [points[0]]
    for p in points[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= min_step:
            out.append(p)
    out.append(points[-1])
    return out


def blend_onto(win: List[Tuple[float, float, float]], here: Tuple[float, float], converge_m: float = 20.0,
               max_offset_m: float = 8.0) -> List[Tuple[float, float, float]]:
    """The route window the controller gets, starting where the vehicle IS and running parallel to the route,
    the sideways offset fading to nothing over converge_m: the vehicle joins the route line gently instead of
    steering at it. The line itself is a GPS / OSM estimate a few metres off the real road; steering hard at it
    put the vehicle into the verge (2026-12-14 "jangan saklek sama koordinat gps"). Further off than
    max_offset_m it is really off the route: the window as it is."""
    if len(win) < 2:
        return win
    best = (float("inf"), 0, 0.0)
    for k in range(len(win) - 1):
        (ax, ay, _), (bx, by, _) = win[k], win[k + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        f = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((here[0] - ax) * dx + (here[1] - ay) * dy) / L2))
        d = math.hypot(ax + f * dx - here[0], ay + f * dy - here[1])
        if d < best[0]:
            best = (d, k, f)
    dist, k, f = best
    if dist > max_offset_m:
        return win
    (ax, ay, ayaw), (bx, by, _) = win[k], win[k + 1]
    p0 = (ax + f * (bx - ax), ay + f * (by - ay))
    ox, oy = here[0] - p0[0], here[1] - p0[1]
    out = [(here[0], here[1], ayaw)]
    s, prev = 0.0, p0
    for x, y, yaw in win[k + 1:]:
        s += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
        w = max(0.0, 1.0 - s / converge_m)
        out.append((x + w * ox, y + w * oy, yaw))
    return out
