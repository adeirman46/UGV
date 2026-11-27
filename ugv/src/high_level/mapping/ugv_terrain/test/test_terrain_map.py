"""The terrain map's rules, on synthetic scans. CPU torch is enough.

    python3 -m pytest ugv/src/high_level/mapping/ugv_terrain/test -q
    python3 ugv/src/high_level/mapping/ugv_terrain/test/test_terrain_map.py

Each test is one rule from the plan, checked where it is easy to get wrong:
a log is lethal and a gentle slope is not; a hole with no returns stays
UNKNOWN; branches overhead are not an obstacle; the vehicle does not map its
own roll bars; and the camera can make a cell MORE expensive, never less.
"""

import math
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_terrain.ros_convert import gridmap_layer, occupancy_data  # noqa: E402
from ugv_terrain.terrain_map import TerrainConfig, TerrainMap, body_to_optical  # noqa: E402

LIDAR = (0.0, 0.0, 1.0)   # in base_link, for range computations


def _map(**kw):
    cfg = TerrainConfig(size_m=12.0, resolution=0.1, **kw)
    m = TerrainMap(cfg, device="cpu")
    m.recenter(0.0, 0.0)
    return m


def _ground(fn, extent=5.0, step=0.04, holes=()):
    """Dense points z = fn(x, y) over a square, minus rectangular holes."""
    g = np.arange(-extent, extent, step, dtype=np.float32)
    X, Y = np.meshgrid(g, g, indexing="ij")
    keep = np.ones_like(X, bool)
    for (x0, x1, y0, y1) in holes:
        keep &= ~((X >= x0) & (X < x1) & (Y >= y0) & (Y < y1))
    X, Y = X[keep], Y[keep]
    return np.stack([X, Y, fn(X, Y)], axis=1).astype(np.float32)


def _scan(m, pts, base_z=0.15, now=0.0):
    """Points given in MAP coordinates; base_link at (0, 0, base_z), level."""
    T = torch.eye(4)
    T[2, 3] = base_z
    pts_base = torch.from_numpy(pts) - torch.tensor([0.0, 0.0, base_z])
    return m.integrate_scan(pts_base, T, LIDAR, now)


def _cell(m, x, y):
    res = m.cfg.resolution
    return (int(math.floor((x - float(m.origin[0])) / res)),
            int(math.floor((y - float(m.origin[1])) / res)))


def _at(layer, m, x, y):
    return float(layer[_cell(m, x, y)])


def test_flat_ground_is_free():
    m = _map()
    _scan(m, _ground(lambda x, y: np.zeros_like(x)))
    L = m.compute(0.0)
    c = L["cost"]
    ix, iy = _cell(m, 3.0, 0.0)
    patch = c[ix - 5:ix + 5, iy - 5:iy + 5]
    assert torch.isfinite(patch).all() and float(patch.max()) < 0.05


def test_a_log_is_lethal():
    m = _map()

    def ground(x, y):
        z = np.zeros_like(x)
        z[(np.abs(x - 3.0) < 0.15) & (np.abs(y) < 1.5)] = 0.30      # 0.3 m log across the path
        return z
    _scan(m, _ground(ground))
    L = m.compute(0.0)
    # Lethal across its whole width; the 0.3 m step shows at its edges (its
    # flat top is caught by roughness, and is unreachable past the edges anyway).
    assert all(_at(L["cost"], m, x, 0.0) == 1.0 for x in (2.85, 2.95, 3.05, 3.15))
    assert max(_at(L["step"], m, x, 0.0) for x in (2.85, 3.15)) > 0.25
    assert _at(L["cost"], m, 2.0, 0.0) < 0.05                       # clear ground before it


def test_slopes_gentle_costs_little_steep_is_lethal():
    for deg, check in ((10.0, lambda c: 0.0 < c < 0.3), (35.0, lambda c: c == 1.0)):
        m = _map()
        k = math.tan(math.radians(deg))
        _scan(m, _ground(lambda x, y: k * x))
        L = m.compute(0.0)
        c = _at(L["cost"], m, 2.0, 0.0)
        s = _at(L["slope"], m, 2.0, 0.0)
        assert abs(s - deg) < 1.5, (deg, s)
        assert check(c), (deg, c)


def test_no_returns_is_unknown_not_free():
    m = _map()
    _scan(m, _ground(lambda x, y: np.zeros_like(x), holes=[(2.0, 3.0, -0.5, 0.5)]))
    L = m.compute(0.0)
    assert math.isnan(_at(L["cost"], m, 2.5, 0.0))
    assert occupancy_data(L["cost"].numpy()).min() == -1


def test_canopy_overhead_is_not_an_obstacle():
    m = _map()
    pts = _ground(lambda x, y: np.zeros_like(x))
    branch = pts[(np.abs(pts[:, 0] - 3.0) < 0.5)].copy()
    branch[:, 2] = 2.6                                                # branches above the trail
    _scan(m, np.concatenate([pts, branch]))
    L = m.compute(0.0)
    assert _at(L["elevation"], m, 3.0, 0.0) < 0.1
    assert _at(L["cost"], m, 3.0, 0.0) < 0.05


def test_a_low_branch_is_an_obstacle():
    m = _map()
    pts = _ground(lambda x, y: np.zeros_like(x))
    branch = pts[(np.abs(pts[:, 0] - 3.0) < 0.1)].copy()
    branch[:, 2] = 1.2                                                # hits the roll bars
    _scan(m, np.concatenate([pts, branch]))
    assert _at(m.compute(0.0)["cost"], m, 3.0, 0.0) == 1.0


def test_the_vehicle_does_not_map_itself():
    m = _map()
    pts = _ground(lambda x, y: np.zeros_like(x))
    hoop = np.array([[x, y, 1.45] for x in (-1.2, 1.2) for y in np.linspace(-0.8, 0.8, 20)],
                    dtype=np.float32)                                 # roll-bar hoops, in base
    _scan(m, np.concatenate([pts, hoop + np.float32([0, 0, 0.15])]))
    e = m.compute(0.0)["elevation"]
    # Under the vehicle is cut too (the hull hides it anyway): unknown, never 1.6 m.
    assert not bool((e[torch.isfinite(e)] > 0.5).any())
    assert math.isnan(_at(e, m, 1.2, 0.0))


def test_recentering_keeps_the_world_fixed():
    m = _map()

    def ground(x, y):
        z = np.zeros_like(x)
        z[(np.abs(x - 3.0) < 0.15) & (np.abs(y) < 1.0)] = 0.5
        return z
    _scan(m, _ground(ground))
    m.recenter(1.05, -0.37)                                           # drive a bit
    assert _at(m.compute(0.0)["elevation"], m, 3.0, 0.0) > 0.45       # the log did not move
    assert _at(m.compute(0.0)["elevation"], m, 2.0, 0.0) < 0.05     # clear of the self-box


def test_a_moved_obstacle_clears():
    m = _map()

    def with_box(x, y):
        z = np.zeros_like(x)
        z[(np.abs(x - 3.0) < 0.3) & (np.abs(y) < 0.3)] = 1.0
        return z
    _scan(m, _ground(with_box), now=0.0)
    _scan(m, _ground(lambda x, y: np.zeros_like(x)), now=0.1)         # the person walked away
    assert _at(m.compute(0.1)["cost"], m, 3.0, 0.0) < 0.05


# ── semantics ────────────────────────────────────────────────────────────────

def _camera(pitch_down_deg=25.0, height=1.5):
    """Map -> optical transform for a camera at (0, 0, height) looking +x."""
    p = math.radians(pitch_down_deg)
    R = torch.tensor([[math.cos(p), 0.0, math.sin(p)],
                      [0.0, 1.0, 0.0],
                      [-math.sin(p), 0.0, math.cos(p)]])
    T_map_cam = torch.eye(4)
    T_map_cam[:3, :3] = R
    T_map_cam[2, 3] = height
    return body_to_optical() @ torch.linalg.inv(T_map_cam)


K = (300.0, 300.0, 320.0, 200.0)


def _risk_left_right(left, right):
    r = torch.full((400, 640), right)
    r[:, :320] = left                                                # left of image = +y
    return r


def test_semantics_paint_left_and_right():
    m = _map()
    _scan(m, _ground(lambda x, y: np.zeros_like(x)))
    n = m.integrate_semantics(_risk_left_right(0.9, 0.1), K, _camera(), 0.0)
    assert n > 100
    L = m.compute(0.0)
    assert abs(_at(L["semantic_risk"], m, 3.0, 1.0) - 0.9) < 1e-5
    assert abs(_at(L["semantic_risk"], m, 3.0, -1.0) - 0.1) < 1e-5
    assert abs(_at(L["cost"], m, 3.0, 1.0) - 0.9) < 1e-5             # max(geo ~0, sem 0.9)
    assert math.isnan(_at(L["semantic_risk"], m, -3.0, 0.0))         # behind the camera


def test_semantics_only_add_cost():
    m = _map()

    def ground(x, y):
        z = np.zeros_like(x)
        z[(np.abs(x - 3.0) < 0.15) & (np.abs(y) < 1.5)] = 0.30
        return z
    _scan(m, _ground(ground))
    m.integrate_semantics(torch.zeros(400, 640), K, _camera(), 0.0)  # "it is all trail"
    assert _at(m.compute(0.0)["cost"], m, 3.0, 0.0) == 1.0          # the log is still lethal


def test_water_with_no_returns_gets_the_hazard_cost():
    m = _map()
    holes = [(2.5, 3.5, 0.5, 1.5), (2.5, 3.5, -1.5, -0.5)]
    _scan(m, _ground(lambda x, y: np.zeros_like(x), holes=holes))
    m.integrate_semantics(_risk_left_right(0.9, 0.2), K, _camera(), 0.0, ground_z=0.0)
    L = m.compute(0.0)
    assert abs(_at(L["cost"], m, 3.0, 1.0) - 0.9) < 1e-5            # water: no geometry, hazard
    assert math.isnan(_at(L["cost"], m, 3.0, -1.0))                   # benign but unseen: unknown


def test_semantics_are_forgotten():
    m = _map()
    _scan(m, _ground(lambda x, y: np.zeros_like(x)))
    m.integrate_semantics(_risk_left_right(0.9, 0.9), K, _camera(), 0.0)
    assert math.isnan(_at(m.compute(100.0)["semantic_risk"], m, 3.0, 1.0))


# ── message layouts ──────────────────────────────────────────────────────────

def test_occupancy_layout_is_x_fastest():
    cost = np.full((3, 2), np.nan, np.float32)        # [ix, iy]: 3 wide, 2 tall
    cost[2, 0] = 1.0                                  # x = max, y = min
    cost[0, 1] = 0.5                                  # x = min, y = max
    occ = occupancy_data(cost)
    assert occ[0 * 3 + 2] == 100 and occ[1 * 3 + 0] == 50 and occ[0] == -1


def test_gridmap_layout_starts_at_max_corner():
    a = np.arange(6, dtype=np.float32).reshape(3, 2)  # a[ix, iy]
    flat = gridmap_layer(a)
    # GridMap(i, j) = a[rows-1-i, cols-1-j], stored at j*rows + i
    rows, cols = a.shape
    for i in range(rows):
        for j in range(cols):
            assert flat[j * rows + i] == a[rows - 1 - i, cols - 1 - j]


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok    {name}")
            except Exception as exc:  # noqa: BLE001
                failed += 1
                print(f"  FAIL  {name}: {type(exc).__name__} {exc}")
    sys.exit(1 if failed else 0)
