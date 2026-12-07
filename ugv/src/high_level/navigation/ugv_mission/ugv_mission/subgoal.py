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
           avoid: Sequence[Tuple[XY, float]] = ()) -> Optional[Subgoal]:
    """The best reachable point toward `target`. `avoid`: (point, radius) areas to stay out of (failed goals).
    None if every candidate is blocked."""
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
