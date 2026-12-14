"""The lens, the cost rules and the message layouts — numpy, no GPU, no ROS.

    python3 -m pytest ugv/src/high_level/mapping/ugv_terrain/test/test_projection_cost.py -q

The same functions run on CuPy arrays in the node (test_emc_map.py covers that).
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_terrain.cost import CostLimits, fuse, semantic_cost, geometric_layers  # noqa: E402
from ugv_terrain.projection import nearest_per_block, project, segment_hits_box  # noqa: E402
from ugv_terrain.ros_convert import gridmap_layer, occupancy_data  # noqa: E402

K = (300.0, 300.0, 320.0, 240.0)
RES = 0.1


def _grid(fn, n=80):
    x = (np.arange(n) - n / 2) * RES
    X, Y = np.meshgrid(x, x, indexing="ij")
    return X, Y, fn(X, Y).astype(np.float32)


def _geo(e, valid=None, lim=CostLimits()):
    valid = np.isfinite(e) if valid is None else valid
    return geometric_layers(np.nan_to_num(e), valid, RES, lim), valid


# ── geometry -> cost ─────────────────────────────────────────────────────────

def test_flat_ground_is_free():
    _, _, e = _grid(lambda x, y: 0 * x)
    g, _ = _geo(e)
    assert np.nanmax(g["geometric_cost"][2:-2, 2:-2]) < 1e-6


def test_a_log_is_lethal_at_its_edges():
    X, Y, e = _grid(lambda x, y: np.where((np.abs(x - 1.0) < 0.15) & (np.abs(y) < 2.0), 0.3, 0.0))
    g, _ = _geo(e)
    i = int(np.argmin(np.abs(X[:, 0] - 0.85)))
    j = int(np.argmin(np.abs(Y[0] - 0.0)))
    assert g["step"][i, j] == pytest.approx(0.3, abs=1e-5)
    assert g["geometric_cost"][i, j] == 1.0


def test_a_gentle_slope_costs_little_and_a_steep_one_is_lethal():
    for deg, lo, hi in ((10.0, 0.0, 0.25), (30.0, 0.999, 1.0)):
        _, _, e = _grid(lambda x, y: np.tan(np.radians(deg)) * x)
        g, _ = _geo(e)
        c = g["geometric_cost"][5:-5, 5:-5]
        assert lo <= np.nanmedian(c) <= hi, deg
        assert np.nanmedian(g["slope"][5:-5, 5:-5]) == pytest.approx(deg, abs=0.5)


def test_rough_ground_costs_more_than_smooth():
    rng = np.random.default_rng(1)
    _, _, smooth = _grid(lambda x, y: 0 * x)
    rough = smooth + rng.normal(0, 0.05, smooth.shape).astype(np.float32)
    assert np.nanmedian(_geo(rough)[0]["roughness"]) > 0.03
    assert np.nanmedian(_geo(rough)[0]["geometric_cost"]) > np.nanmedian(_geo(smooth)[0]["geometric_cost"])


def test_no_return_is_unknown_not_free():
    _, _, e = _grid(lambda x, y: 0 * x)
    e[30:40, 30:40] = np.nan                                     # still water: nothing back
    g, valid = _geo(e)
    risk = np.zeros_like(e)
    cost = fuse(g["geometric_cost"], valid, risk, np.zeros_like(valid), CostLimits())
    assert np.isnan(cost[35, 35]) and cost[10, 10] == 0.0


def test_semantics_only_add_and_name_the_water():
    _, _, e = _grid(lambda x, y: np.where(x > 1.0, 0.3, 0.0))    # a step at x = 1
    e[60:70, 30:40] = np.nan                                     # water, no returns
    g, valid = _geo(e)
    risk = np.zeros_like(e)
    risk[60:70, 30:40] = 0.85                                     # the camera: "water"
    risk[10:20, 10:20] = 0.6                                      # "tall grass", on flat ground
    ok = np.ones_like(valid)
    lim = CostLimits(semantic_unknown_threshold=0.7)
    cost = fuse(g["geometric_cost"], valid, risk, ok, lim)
    assert cost[49, 40] == 1.0                                    # the step stays lethal under risk 0
    assert cost[15, 15] == pytest.approx(0.75 * 0.6 ** 1.5)       # grass: graded semantic cost on free ground
    assert cost[65, 35] == pytest.approx(0.75 * 0.85 ** 1.5)      # water: a hazard without geometry
    risk[60:70, 30:40] = 0.5                                      # "maybe mud": not enough to know
    cost = fuse(g["geometric_cost"], valid, risk, ok, CostLimits(semantic_unknown_threshold=0.7))
    assert np.isnan(cost[65, 35])


# ── the lens ─────────────────────────────────────────────────────────────────

def test_the_lens_model_bends_the_projection():
    """A cell off to the side lands on a different pixel through a fisheye than
    through a pinhole — the point of carrying D from camera_info."""
    C = np.array([[1.0, 0.5, 2.0]])
    u0, v0, ok0 = project(C, K, "plumb_bob", ())
    u1, v1, ok1 = project(C, K, "equidistant", (0.05, -0.01, 0.0, 0.0))
    assert ok0[0] and ok1[0]
    assert abs(u0[0] - u1[0]) > 5.0


def test_a_fisheye_sees_past_ninety_degrees():
    beside = np.array([[1.0, 0.0, -0.05]])                       # just behind the image plane
    assert not project(beside, K, "plumb_bob", ())[2][0]
    assert project(beside, K, "equidistant", (0.0, 0.0, 0.0, 0.0), max_angle_deg=95.0)[2][0]


def test_projection_matches_opencv_for_both_lens_models():
    """A cell lands on the pixel OpenCV says — the model a calibration
    (camera.sh --calibrate, or camera_calibration) is fitted in."""
    cv2 = pytest.importorskip("cv2")
    rng = np.random.default_rng(0)
    pts = np.column_stack([rng.uniform(-2, 2, 300), rng.uniform(-1.5, 1.5, 300), rng.uniform(1.0, 6.0, 300)])
    Kcv = np.array([[620.0, 0, 1030.0], [0, 618.0, 778.0], [0, 0, 1]])
    k = (620.0, 618.0, 1030.0, 778.0)
    z = np.zeros((3, 1))
    fish = np.array([0.04, -0.012, 0.003, -0.0005])
    ref, _ = cv2.fisheye.projectPoints(pts.reshape(1, -1, 3), z, z, Kcv, fish.reshape(4, 1))
    u, v, ok = project(pts, k, "equidistant", fish)
    assert ok.all()
    assert np.abs(np.stack([u, v], 1) - ref.reshape(-1, 2)).max() < 0.1
    pin = np.array([-0.28, 0.07, 0.001, -0.0005, -0.008])
    ref, _ = cv2.projectPoints(pts, z, z, Kcv, pin)
    u, v, ok = project(pts, k, "plumb_bob", pin)
    assert ok.mean() > 0.5                        # the far-off-axis fold is refused, the rest kept
    assert np.abs(np.stack([u, v], 1) - ref.reshape(-1, 2))[ok].max() < 0.1


def test_segment_box_hits_only_through_the_box():
    lo, hi = np.array([-1.0, -1.0, 0.0]), np.array([1.0, 1.0, 1.0])
    o = np.array([-0.9, 0.0, 2.0])                 # above the box, like a camera on a hoop
    p = np.array([[2.0, 0.0, 0.0],                 # ground just past the box: ray crosses it
                  [9.0, 0.0, 0.0],                 # far ground: ray clears the top
                  [-0.9, 3.0, 0.0],                # beside: never over the box
                  [0.0, 0.0, 1.0]])                # ON the box's top face: not hidden by it
    assert segment_hits_box(o, p, lo, hi).tolist() == [True, False, False, False]


def test_the_zbuffer_keeps_the_near_side():
    u = np.array([10.0, 11.0, 10.5, 200.0])
    v = np.array([10.0, 10.0, 11.0, 50.0])
    d = np.array([3.0, 3.2, 8.0, 9.0])            # the third is behind the first two, same block
    assert nearest_per_block(u, v, d, 320, 240, 4, 0.6).tolist() == [True, True, False, True]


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
    rows, cols = a.shape                              # GridMap(i, j) = a[rows-1-i, cols-1-j]
    for i in range(rows):
        for j in range(cols):
            assert flat[j * rows + i] == a[rows - 1 - i, cols - 1 - j]


def test_semantic_cost_is_graded_and_lethal_only_for_never():
    """A small puddle (0.2) costs little, mud (0.8) a lot, "never" (>= 0.95) is lethal; and a puddle never costs
    more than the inflation 0.3 m from a LiDAR obstacle (Nav2: 252 * exp(-3 * 0.3) = 102 of 254, 0.40)."""
    lim = CostLimits()
    r = np.array([0.0, 0.2, 0.4, 0.6, 0.8, 0.94, 0.95, 1.0], dtype=np.float32)
    c = semantic_cost(r, lim)
    assert c[0] == 0.0 and c[1] < 0.1 and c[6] == 1.0 and c[7] == 1.0
    assert np.all(np.diff(c) >= 0)                                # more risk, never less cost
    assert c[1] < 252 * np.exp(-3 * 0.3) / 254 and c[4] < 1.0     # a puddle: under the inflation; mud: not lethal



def test_the_camera_alone_never_walls_seen_ground():
    """A parked vehicle's SAM mask painted risk 1.0 a metre or two round the vehicle, and that halo walled the
    road (2026-12-10). On ground the LiDAR sees, the camera alone gives at most semantic_cap_on_ground; the
    LiDAR's lethal stays lethal; a no-return hazard (water) keeps its full semantic cost."""
    lim = CostLimits()
    geometric = np.array([0.0, 1.0, np.nan], dtype=np.float32)
    valid = np.array([True, True, False])
    risk = np.array([1.0, 1.0, 1.0], dtype=np.float32)
    c = fuse(geometric, valid, risk, np.array([True, True, True]), lim)
    assert c[0] == pytest.approx(lim.semantic_cap_on_ground) and c[0] < 0.99
    assert c[1] >= 0.99
    assert c[2] >= 0.99
