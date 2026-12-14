"""Off-road: a start and a goal, no road, a forest in between. Pure Python.

The vehicle only ever sees 10 m around itself (the terrain map). Getting to a
goal 2 km away through ground nobody has mapped is the classic problem of
navigating unknown terrain, and the classic answer works here:

  1. TerrainMemory keeps everything the terrain map has shown, for the whole
     mission, at a coarse resolution (1 m): what was lethal stays lethal.
  2. A* plans from the vehicle to the goal over that memory, treating ground
     never seen as passable at a small extra cost (the "free-space
     assumption", as in D* Lite). With nothing seen it is a straight line.
  3. As the vehicle drives, the memory fills in. When the planned path runs
     into something now known to be lethal, A* replans around it.
  4. A dead end the LiDAR cannot see out of — stuck, or Nav2 giving up — is
     written into the memory as blocked, so the next plan goes elsewhere.
     That is what makes it complete: it never tries the same dead end twice.

The local choice of where to drive next (a few metres ahead, on the fine
costmap) is subgoal.py's.
"""

from __future__ import annotations

import heapq
import math
from typing import Callable, Dict, Iterable, List, Optional, Set, Tuple

XY = Tuple[float, float]
Key = Tuple[int, int]

LETHAL = 100


class TerrainMemory:
    def __init__(self, res: float = 1.0, lethal: int = 85):
        self.res = res
        self.lethal = lethal
        self.cells: Dict[Key, int] = {}       # latest observed cost 0..100; missing = never seen
        self.blocked: Set[Key] = set()        # written by stuck / Nav2 failures; observation does not clear them
        self.confirmed: Set[Key] = set()      # seen lethal twice in a row: counted as new once, then never again
        self.version = 0

    def key(self, x: float, y: float) -> Key:
        return (int(math.floor(x / self.res)), int(math.floor(y / self.res)))

    def center(self, k: Key) -> XY:
        return ((k[0] + 0.5) * self.res, (k[1] + 0.5) * self.res)

    def cost(self, k: Key) -> Optional[int]:
        if k in self.blocked:
            return LETHAL
        return self.cells.get(k)

    def is_lethal(self, k: Key) -> bool:
        c = self.cost(k)
        return c is not None and c >= self.lethal

    def add_observation(self, cells: Iterable[Tuple[float, float, int]]) -> int:
        """(x, y, cost) in the memory's frame, cost 0..100 (unknown cells left out). Each memory cell takes the
        worst fine cell seen in it this time. Returns how many cells became lethal: lethal in this observation
        AND the one before, the first time only. A cell flickering 80 <-> 100 in the terrain map counted as a
        new obstacle at every flicker, and the route was detoured once a second (2026-12-10)."""
        fresh: Dict[Key, int] = {}
        for x, y, c in cells:
            k = self.key(x, y)
            if c > fresh.get(k, -1):
                fresh[k] = c
        newly = 0
        for k, c in fresh.items():
            old = self.cells.get(k)
            if c >= self.lethal and old is not None and old >= self.lethal and k not in self.confirmed:
                self.confirmed.add(k)
                newly += 1
            self.cells[k] = c
        if fresh:
            self.version += 1
        return newly

    def mark_blocked(self, x: float, y: float, radius: float) -> None:
        r = int(math.ceil(radius / self.res))
        cx, cy = self.key(x, y)
        for i in range(-r, r + 1):
            for j in range(-r, r + 1):
                if (i * i + j * j) * self.res * self.res <= radius * radius:
                    self.blocked.add((cx + i, cy + j))
        self.version += 1

    def path_blocked(self, path: List[XY], inflate_m: float = 0.0) -> bool:
        infl = int(math.ceil(inflate_m / self.res))
        for x, y in path:
            k = self.key(x, y)
            for i in range(-infl, infl + 1):
                for j in range(-infl, infl + 1):
                    if self.is_lethal((k[0] + i, k[1] + j)):
                        return True
        return False


def astar(mem: TerrainMemory, start: XY, goal: XY, margin_m: float = 60.0, unknown_cost: float = 15.0,
          inflate_m: float = 1.0, max_expansions: int = 400000,
          start_free_m: float = 2.0) -> Tuple[Optional[List[XY]], str]:
    """Cheapest path start -> goal over the memory, unknown = passable at a small extra cost.

    Cell cost per metre: 1 + cost/25 (a cost-50 cell counts triple); lethal cells, grown by inflate_m (half the
    vehicle), are walls. If the goal itself is walled in, the path ends at the reachable cell nearest to it.
    Never a wall within start_free_m of the start (costly instead): the vehicle is standing there, so it can
    drive off it. A "stuck" mark 3 m ahead, grown by the inflation, used to wall the vehicle in where it stood:
    "no way out of the start" for good (2026-12-10).
    Returns (path in the memory's frame, a word on how it went)."""
    res = mem.res
    # Plan coarser on long legs: A* in Python over millions of cells is minutes; the local planner refines.
    span = math.hypot(goal[0] - start[0], goal[1] - start[1]) + 2 * margin_m
    step = max(1, int(math.ceil(span / res / 600)))
    pres = res * step

    def pk(x, y):
        return (int(math.floor(x / pres)), int(math.floor(y / pres)))

    def pcenter(k):
        return ((k[0] + 0.5) * pres, (k[1] + 0.5) * pres)

    lo = pk(min(start[0], goal[0]) - margin_m, min(start[1], goal[1]) - margin_m)
    hi = pk(max(start[0], goal[0]) + margin_m, max(start[1], goal[1]) + margin_m)
    infl = int(math.ceil(inflate_m / res))

    cost_cache: Dict[Key, float] = {}
    s0 = pk(*start)
    free2 = max(start_free_m / pres, 1.5) ** 2          # in planning cells; at least the 8 around the start

    def cell_cost(k: Key) -> float:
        v = raw_cost(k)
        if v == math.inf and (k[0] - s0[0]) ** 2 + (k[1] - s0[1]) ** 2 <= free2:
            return 1.0 + 99 / 25.0                       # the costliest ground that is not a wall
        return v

    def raw_cost(k: Key) -> float:
        """Per-metre cost of a planning cell: the worst memory cell in it (grown by the inflation)."""
        if k in cost_cache:
            return cost_cache[k]
        worst: Optional[int] = None
        base_i, base_j = k[0] * step, k[1] * step
        for i in range(base_i - infl, base_i + step + infl):
            for j in range(base_j - infl, base_j + step + infl):
                c = mem.cost((i, j))
                if c is None:
                    continue
                inside = base_i <= i < base_i + step and base_j <= j < base_j + step
                if c >= mem.lethal:
                    worst = LETHAL
                    break
                if inside and (worst is None or c > worst):
                    worst = c
            if worst == LETHAL:
                break
        v = math.inf if worst == LETHAL else (1.0 + unknown_cost / 25.0 if worst is None else 1.0 + worst / 25.0)
        cost_cache[k] = v
        return v

    s, g = pk(*start), pk(*goal)
    open_: List[Tuple[float, float, Key]] = [(0.0, 0.0, s)]
    came: Dict[Key, Key] = {}
    best = {s: 0.0}
    closest, closest_h = s, math.inf
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    expansions = 0
    reached = None
    while open_ and expansions < max_expansions:
        _, cost, k = heapq.heappop(open_)
        if cost > best.get(k, math.inf):
            continue
        expansions += 1
        h = math.hypot(k[0] - g[0], k[1] - g[1])
        if h < closest_h:
            closest, closest_h = k, h
        if k == g:
            reached = k
            break
        for di, dj, dl in moves:
            m = (k[0] + di, k[1] + dj)
            if not (lo[0] <= m[0] <= hi[0] and lo[1] <= m[1] <= hi[1]):
                continue
            c = cell_cost(m)
            if c == math.inf and m != g:
                continue
            if c == math.inf:
                c = 1.0
            nc = cost + dl * pres * c
            if nc < best.get(m, math.inf):
                best[m], came[m] = nc, k
                heapq.heappush(open_, (nc + math.hypot(m[0] - g[0], m[1] - g[1]) * pres, nc, m))
    end = reached if reached is not None else closest
    how = "ok" if reached is not None else ("goal walled in: nearest reachable" if expansions < max_expansions
                                            else "search limit: nearest reached")
    if end == s and s != g:
        return None, "no way out of the start"
    keys = [end]
    while keys[-1] in came:
        keys.append(came[keys[-1]])
    keys.reverse()
    path = [start] + [pcenter(k) for k in keys[1:-1]] + [goal if end == g else pcenter(end)]
    return shortcut(path, lambda a, b: _line_clear(a, b, cell_cost, pk, pres)), how


def _line_clear(a: XY, b: XY, cell_cost: Callable[[Key], float], pk, pres: float) -> bool:
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(d / (pres * 0.5)))
    base = None
    for i in range(n + 1):
        k = pk(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
        c = cell_cost(k)
        if c == math.inf:
            return False
        base = c if base is None else base
        if c > base * 1.5 + 0.5:       # do not cut a corner through costly ground the path went around
            return False
    return True


def shortcut(path: List[XY], clear: Callable[[XY, XY], bool], max_seg: float = 25.0) -> List[XY]:
    """String-pulling: drop points while a straight line to a later one stays clear."""
    if len(path) < 3:
        return path
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            a, b = path[i], path[j]
            if math.hypot(b[0] - a[0], b[1] - a[1]) <= max_seg and clear(a, b):
                break
            j -= 1
        out.append(path[j])
        i = j
    return out
