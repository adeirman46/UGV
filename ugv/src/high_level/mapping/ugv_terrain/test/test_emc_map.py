"""The semantic elevation map on elevation_mapping_cupy, on the GPU.

    ./scripts/ugv.sh python3 -m pytest ugv/src/high_level/mapping/ugv_terrain/test -q

Skipped where there is no CuPy or no GPU. Every scene is ASYMMETRIC in x and y
on purpose: elevation_mapping_cupy keeps rows as y, and one of its own kernels
got that backwards. A layer read transposed, or semantics mirrored across the
diagonal, fails these instead of passing by symmetry.
"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

cp = pytest.importorskip("cupy")
try:
    cp.cuda.runtime.getDeviceCount()
except Exception:  # pragma: no cover
    pytest.skip("no GPU", allow_module_level=True)

from ugv_terrain.cost import CostLimits  # noqa: E402
from ugv_terrain.emc_map import MapConfig, SemanticElevationMap  # noqa: E402
from ugv_terrain.projection import body_to_optical  # noqa: E402

SENSOR_Z = 2.0          # above the ground, like the rear hoop


def _T(xyz=(0.0, 0.0, 0.0), yaw=0.0):
    T = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = xyz
    return T


def _ground(step=0.05, half=9.0, z=0.0):
    # Off the cell boundaries: points exactly ON them alias, and every other
    # cell comes out empty.
    g = np.arange(-half, half + 1e-9, step) + step / 4
    X, Y = np.meshgrid(g, g, indexing="ij")
    return np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], axis=1)


def _box(lo, hi, step=0.05):
    """The surface of a box, as points."""
    xs, ys, zs = (np.arange(a, b + 1e-9, step) for a, b in zip(lo, hi))
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    top = np.stack([X.ravel(), Y.ravel(), np.full(X.size, hi[2])], axis=1)
    sides = []
    for x in (lo[0], hi[0]):
        Yb, Zb = np.meshgrid(ys, zs, indexing="ij")
        sides.append(np.stack([np.full(Yb.size, x), Yb.ravel(), Zb.ravel()], axis=1))
    for y in (lo[1], hi[1]):
        Xb, Zb = np.meshgrid(xs, zs, indexing="ij")
        sides.append(np.stack([Xb.ravel(), np.full(Xb.size, y), Zb.ravel()], axis=1))
    return np.concatenate([top] + sides)


def _on(pts, lo, hi):
    """The ground with the box's footprint removed (a box hides what is under it), plus the box."""
    under = (pts[:, 0] >= lo[0]) & (pts[:, 0] <= hi[0]) & (pts[:, 1] >= lo[1]) & (pts[:, 1] <= hi[1])
    return np.concatenate([pts[~under], _box(lo, hi)])


def _map(**kw):
    cfg = MapConfig(size_m=16.0, **kw)
    return SemanticElevationMap(cfg)


def _feed(m, world_pts, T_map_base=None, scans=3):
    """World points, as a sensor at SENSOR_Z above the base's ground sees them."""
    T_map_base = _T((0.0, 0.0, 0.15)) if T_map_base is None else T_map_base
    T_base_sensor = _T((0.0, 0.0, SENSOR_Z - 0.15))
    T_map_sensor = T_map_base @ T_base_sensor
    inv = np.linalg.inv(T_map_sensor)
    pts = world_pts @ inv[:3, :3].T + inv[:3, 3]
    m.move_to(T_map_base)
    n = 0
    for _ in range(scans):
        n = m.input_scan(pts.astype(np.float32), T_map_sensor, T_base_sensor,
                         ground_z=float(T_map_base[2, 3]) - 0.15)
    return n


def _cell(m, x, y):
    ox, oy = m.origin()
    return int((x - ox) / m.res), int((y - oy) / m.res)


def test_an_obstacle_is_where_it_is_not_where_its_mirror_is():
    m = _map()
    pts = _on(_ground(), (3.0, 1.0, 0.0), (3.4, 1.4, 0.5))
    assert _feed(m, pts) > 1000
    L = m.layers()
    e, cost = L["elevation"], L["cost"]
    assert e.shape == (m.n, m.n)
    assert e[_cell(m, 3.2, 1.2)] == pytest.approx(0.5, abs=0.06)
    assert e[_cell(m, 1.2, 3.2)] == pytest.approx(0.0, abs=0.05)      # the mirror: flat
    assert cost[_cell(m, 3.2, 1.2)] >= 0.99
    assert cost[_cell(m, -4.0, -2.0)] < 0.05                          # open ground: cheap


def test_the_map_follows_the_vehicle_and_the_world_stays_put():
    m = _map()
    pts = _on(_ground(), (3.0, 1.0, 0.0), (3.4, 1.4, 0.5))
    _feed(m, pts)
    _feed(m, pts, T_map_base=_T((2.0, -1.0, 0.15)), scans=1)
    ox, oy = m.origin()
    assert ox == pytest.approx(2.0 - 8.0, abs=m.res) and oy == pytest.approx(-1.0 - 8.0, abs=m.res)
    assert m.layers()["elevation"][_cell(m, 3.2, 1.2)] == pytest.approx(0.5, abs=0.06)


def test_the_vehicle_is_cut_out_of_every_scan():
    m = _map(self_box_min=(-1.3, -0.8, -0.2), self_box_max=(1.3, 0.8, 2.2))
    hull = _box((-1.2, -0.75, 0.0), (1.2, 0.75, 1.1))                 # the deck, in base_link
    hull[:, 2] -= 0.15                                                 # base_link is 0.15 up
    world = np.concatenate([_ground(), hull + [0, 0, 0.15]])
    _feed(m, world)
    e = m.layers()["elevation"]
    assert np.nanmax(e[_cell(m, 0.0, 0.0)]) < 0.2 or not np.isfinite(e[_cell(m, 0.0, 0.0)])


def test_canopy_is_not_an_obstacle_but_a_low_branch_is():
    m = _map(canopy_clearance_m=2.4)
    canopy = _box((-5.0, 2.0, 3.0), (-4.0, 3.0, 3.2))                  # 3 m up, ground under it
    branch = _box((4.0, -3.0, 1.8), (4.6, -2.4, 2.0))                  # 1.8-2.0 m: hits the hoop
    _feed(m, np.concatenate([_ground(), canopy, branch]))
    L = m.layers()
    assert L["elevation"][_cell(m, -4.5, 2.5)] == pytest.approx(0.0, abs=0.05)
    assert L["cost"][_cell(m, -4.5, 2.5)] < 0.05
    # The ground under the branch is visible, and elevation_mapping_cupy's ray
    # cleanup erases the branch's height; the overhang layer keeps it lethal.
    assert L["overhang"][_cell(m, 4.3, -2.7)] == 1.0
    assert L["cost"][_cell(m, 4.3, -2.7)] >= 0.99


def test_an_overhang_that_leaves_fades():
    m = _map()
    person = _box((5.0, 2.0, 0.0), (5.4, 2.4, 1.7))
    _feed(m, np.concatenate([_ground(), person]), scans=2)
    assert m.layers()["cost"][_cell(m, 5.2, 2.2)] >= 0.99
    _feed(m, _ground(), scans=40)                                      # walked away: 4 s of open ground
    L = m.layers()
    assert L["overhang"][_cell(m, 5.2, 2.2)] == 0.0
    assert L["cost"][_cell(m, 5.2, 2.2)] < 0.05


def _camera(yaw=0.0):
    """A camera at the sensor, looking along +x (yaw) and 20 deg down; optical."""
    pitch = math.radians(20.0)
    T_map_body = _T((0.0, 0.0, SENSOR_Z + 0.03), yaw)
    Rp = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
    T_map_body[:3, :3] = T_map_body[:3, :3] @ Rp
    return body_to_optical() @ np.linalg.inv(T_map_body)


def test_semantics_land_on_the_side_the_camera_saw_them():
    m = _map()
    _feed(m, _ground())
    w, h = 640, 480
    K = (320.0, 320.0, 320.0, 240.0)
    risk = np.full((h, w), 0.1, dtype=np.float32)
    risk[:, : w // 2] = 0.9                       # image LEFT = the vehicle's left = +y
    for _ in range(3):
        assert m.input_risk(risk, K, "plumb_bob", (), _camera()) > 500
    r = m.layers()["risk"]
    assert r[_cell(m, 6.0, 2.0)] == pytest.approx(0.9, abs=0.02)
    assert r[_cell(m, 6.0, -2.0)] == pytest.approx(0.1, abs=0.02)
    assert not np.isfinite(r[_cell(m, -6.0, 0.0)])                    # behind: never seen
    c = m.layers()["cost"]
    assert c[_cell(m, 6.0, 2.0)] == pytest.approx(0.75 * 0.9 ** 1.5, abs=0.02)   # max(geometric ~0, semantic_cost(0.9))


def test_semantics_can_only_add_cost():
    m = _map()
    _feed(m, _on(_ground(), (6.0, -0.3, 0.0), (6.4, 0.3, 0.5)))
    risk = np.zeros((480, 640), dtype=np.float32)                     # "all safe"
    m.input_risk(risk, (320.0, 320.0, 320.0, 240.0), "plumb_bob", (), _camera())
    assert m.layers()["cost"][_cell(m, 6.2, 0.0)] >= 0.99


def test_the_deck_hides_the_ground_ahead_from_the_camera():
    m = _map()
    _feed(m, _ground())
    risk = np.full((480, 640), 0.8, dtype=np.float32)
    deck = (np.eye(4), (-1.2, -0.8, -0.2), (2.4, 0.8, 1.2))           # base frame = map frame here
    m.input_risk(risk, (320.0, 320.0, 320.0, 240.0), "plumb_bob", (), _camera(), occluder=deck)
    r = m.layers()["risk"]
    assert not np.isfinite(r[_cell(m, 4.0, 0.0)])                     # under the deck's shadow
    assert r[_cell(m, 9.0 - 1.5, 0.0)] == pytest.approx(0.8, abs=0.02)


def test_water_without_returns_is_unknown_unless_the_camera_calls_it_a_hazard():
    m = _map(limits=CostLimits(semantic_unknown_threshold=0.7))
    g = _ground()
    hole = (g[:, 0] > 5.0) & (g[:, 0] < 7.0) & (np.abs(g[:, 1]) < 1.0)   # no returns: water
    _feed(m, g[~hole])
    assert not np.isfinite(m.layers()["cost"][_cell(m, 6.0, 0.0)])
    risk = np.full((480, 640), 0.85, dtype=np.float32)
    for _ in range(2):
        m.input_risk(risk, (320.0, 320.0, 320.0, 240.0), "plumb_bob", (), _camera(), ground_z=0.0)
    assert m.layers()["cost"][_cell(m, 6.0, 0.0)] == pytest.approx(0.75 * 0.85 ** 1.5, abs=0.02)


def test_the_footprint_starts_known():
    m = _map()
    T = _T((0.0, 0.0, 0.15))
    m.move_to(T)
    assert m.init_footprint(T, (-1.2, -0.75), (1.2, 0.75), 0.0) > 100
    assert m.layers()["elevation"][_cell(m, 0.5, -0.5)] == pytest.approx(0.0, abs=1e-5)


# ── the rear-hoop mount, end to end (needs xacro: run in the container) ───────

def _geometry():
    from ugv_terrain.urdf_geometry import VehicleGeometry
    try:
        return VehicleGeometry.from_xacro()
    except Exception as exc:                                         # pragma: no cover
        pytest.skip(f"no xacro here: {exc}")


def _raycast(origin, dirs, boxes, ground_z):
    """Nearest hit of each ray on the ground plane or any box; inf = none."""
    t_best = np.full(len(dirs), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = (ground_z - origin[2]) / dirs[:, 2]
        t_best = np.where((tg > 0) & np.isfinite(tg), tg, t_best)
        for lo, hi in boxes:
            t1 = (lo - origin) / dirs
            t2 = (hi - origin) / dirs
            tn = np.nanmax(np.minimum(t1, t2), axis=1)
            tf = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (tf >= tn) & (tf > 0)
            t = np.where(tn > 0, tn, tf)
            t_best = np.where(hit & (t < t_best), t, t_best)
    return t_best


def test_upside_down_lidar_on_the_hoop_maps_the_world_not_itself():
    """What a MID-360 hanging upside down under the rear hoop actually returns —
    ground, a 0.4 m rock, and a lot of its own vehicle — through FAST-LIO2's
    blind and the map's URDF self-box, in the sensor's own frame, as the node
    feeds it."""
    import yaml
    g = _geometry()
    T_bl = g.T("livox_frame")
    o = T_bl[:3, 3]
    gz = g.ground_z()                                            # ground in base_link
    lo_fov, hi_fov = g.lidar_fov()
    assert (lo_fov, hi_fov) == (-52.0, 7.0)                      # upside down
    az, el = np.meshgrid(np.radians(np.arange(0, 360, 0.5)),
                         np.radians(np.arange(lo_fov, hi_fov, 0.25)), indexing="ij")
    dirs = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
    vehicle = [(b.corners().min(0), b.corners().max(0)) for b in g.boxes]
    rock = (np.array([3.5, 1.0, gz]), np.array([4.0, 1.5, gz + 0.4]))
    t = _raycast(o, dirs, vehicle + [rock], gz)
    pts_base = o + dirs[np.isfinite(t)] * t[np.isfinite(t)][:, None]
    pts_lidar = (pts_base - T_bl[:3, 3]) @ T_bl[:3, :3]          # what the sensor reports
    lo_s, hi_s = g.self_box()
    on_vehicle = ((pts_base >= lo_s) & (pts_base <= hi_s)).all(1)
    assert on_vehicle.sum() > 1000, "the deck and hoop should be in the raw scan"

    cfg_path = os.path.join(os.path.dirname(__file__), "..", "..", "..", "localization",
                            "ugv_localization", "config", "fastlio_mid360.yaml")
    blind = yaml.safe_load(open(cfg_path))["/**"]["ros__parameters"]["preprocess"]["blind"]
    keep = np.linalg.norm(pts_lidar, axis=1) > blind
    assert not on_vehicle[keep].any(), "FAST-LIO2's blind lets the vehicle into the odometry"
    assert (~on_vehicle & ~keep).sum() < 0.02 * (~on_vehicle).sum(), "the blind eats the ground"

    lo_m, hi_m = g.self_box(0.10)
    m = SemanticElevationMap(MapConfig(size_m=16.0, self_box_min=tuple(lo_m), self_box_max=tuple(hi_m),
                                       canopy_clearance_m=g.top_height_above_ground() + 0.15))
    T_map_base = np.eye(4)
    T_map_base[2, 3] = -gz                                       # map z = height above ground
    m.move_to(T_map_base)
    for _ in range(3):
        assert m.input_scan(pts_lidar[keep].astype(np.float32), T_map_base @ T_bl, T_bl, 0.0) > 10000
    L = m.layers()
    (ix0, iy0), (ix1, iy1) = _cell(m, 3.45, 0.95), _cell(m, 4.05, 1.55)
    assert np.nanmax(L["cost"][ix0:ix1 + 1, iy0:iy1 + 1]) == 1.0       # the rock
    assert L["elevation"][_cell(m, 3.75, 1.25)] > 0.3
    assert L["cost"][_cell(m, 4.0, -2.0)] < 0.05                       # open ground
    e = L["elevation"].copy()
    e[ix0 - 1:ix1 + 2, iy0 - 1:iy1 + 2] = np.nan
    assert not (e[np.isfinite(e)] > 0.25).any(), "the vehicle mapped itself"
    assert np.isfinite(L["elevation"][_cell(m, 0.5, -2.2)])             # beside the vehicle: seen


def test_the_deck_hides_the_ground_from_the_hoop_camera():
    """The IMX900 3 cm above the LiDAR looks over the deck: the ground just
    ahead of the vehicle is behind the deck, and must not take the risk of the
    deck's own pixels."""
    g = _geometry()
    T_map_base = np.eye(4)
    T_map_base[2, 3] = -g.ground_z()
    T_cam_map = body_to_optical() @ np.linalg.inv(T_map_base @ g.T("front_camera_optical_frame"))
    hlo, hhi = g.hull_box()
    wide = (220.0, 220.0, 320.0, 200.0)                          # ~110 deg across
    ahead = g.camera_ground_from() + hhi[0]                     # first visible ground, base x
    risk = np.full((400, 640), 0.9, dtype=np.float32)

    m = _map()
    _feed(m, _ground(), T_map_base=T_map_base)
    m.input_risk(risk, wide, "plumb_bob", (), T_cam_map, occluder=(np.linalg.inv(T_map_base), hlo, hhi))
    r = m.layers()["risk"]
    assert not np.isfinite(r[_cell(m, hhi[0] + 0.5, 0.0)])             # behind the deck
    assert r[_cell(m, ahead + 1.0, 0.0)] == pytest.approx(0.9, abs=1e-5)  # past it

    m2 = _map()                                                   # the same, no occluder:
    _feed(m2, _ground(), T_map_base=T_map_base)
    m2.input_risk(risk, wide, "plumb_bob", (), T_cam_map)
    assert np.isfinite(m2.layers()["risk"][_cell(m2, hhi[0] + 0.5, 0.0)])


def test_what_the_vehicle_stands_on_is_ground():
    """A blob seen ahead, then driven onto: no sensor sees under the deck, so it stayed lethal INSIDE the
    vehicle and Smac said "Start occupied" (2026-12-10). The cells under the hull are cleared to the height of
    the ground around them: no step at the hull's edge, nothing else touched."""
    m = _map()
    _feed(m, _on(_ground(), (3.8, -0.3, 0.0), (4.2, 0.3, 0.5)))
    _feed(m, _on(_ground(), (-5.2, -0.3, 0.0), (-4.8, 0.3, 0.5)))          # one it does not drive onto
    assert m.layers()["cost"][_cell(m, 4.0, 0.0)] >= 0.99
    assert m.layers()["cost"][_cell(m, -5.0, 0.0)] >= 0.99
    T_on = _T((4.0, 0.0, 0.15))
    assert m.clear_footprint(T_on, (-1.28, -0.82), (1.28, 0.82), ground_z=0.0) > 200
    L = m.layers()
    assert L["cost"][_cell(m, 4.0, 0.0)] < 0.2
    assert abs(L["elevation"][_cell(m, 4.0, 0.0)]) < 0.05
    for x, y in ((5.3, 0.0), (2.7, 0.0), (4.0, 0.9), (4.0, -0.9)):            # just outside the hull
        assert L["geometric_cost"][_cell(m, x, y)] < 0.3, (x, y)
    assert L["cost"][_cell(m, -5.0, 0.0)] >= 0.99                              # elsewhere: as it was


def test_on_the_road_the_verge_costs_more_and_off_it_nothing_is_added():
    """ROAM's preferred area: while the strip ahead of the hull is the preferred surface (the road), the seen
    ground that is not (the verge) costs at least unpreferred_cost, so the route drawn from OSM and GPS a metre
    off the road does not pull the vehicle onto the grass; facing off the road, nothing is added."""
    m = _map()
    _feed(m, _ground())
    w, h = 640, 480
    K = (320.0, 320.0, 320.0, 240.0)
    risk = np.full((h, w), 0.1, dtype=np.float32)            # all low risk: only "preferred" differs
    road = np.zeros((h, w), dtype=np.float32)
    road[:, w // 3: 2 * w // 3] = 1.0                        # the middle third of the image: the road ahead
    for _ in range(3):
        assert m.input_risk(risk, K, "plumb_bob", (), _camera(), preferred=road) > 500
    hull = ((-1.28, -0.82), (1.28, 0.82))
    L = m.layers(robot=(_T((0.0, 0.0, 0.15)), *hull))
    assert m.on_preferred is not None and m.on_preferred > 0.9
    assert L["preferred"][_cell(m, 6.0, 0.0)] > 0.9 and L["preferred"][_cell(m, 6.0, 3.0)] < 0.1
    assert L["cost"][_cell(m, 6.0, 0.0)] < 0.1                          # the road: as cheap as it was
    assert L["cost"][_cell(m, 6.0, 3.0)] == pytest.approx(0.5, abs=0.01)    # the verge: costs more
    assert m.layers()["cost"][_cell(m, 6.0, 3.0)] < 0.1                  # no pose given: no rule
    L2 = m.layers(robot=(_T((0.0, 0.0, 0.15), math.radians(35.0)), *hull))  # facing the verge
    assert m.on_preferred is not None and m.on_preferred < 0.5
    assert L2["cost"][_cell(m, 6.0, 3.0)] < 0.1


def test_risk_without_a_mask_leaves_preferred_unknown():
    m = _map()
    _feed(m, _ground())
    m.input_risk(np.full((480, 640), 0.1, dtype=np.float32), (320.0, 320.0, 320.0, 240.0), "plumb_bob", (),
                 _camera())
    L = m.layers(robot=(_T((0.0, 0.0, 0.15)), (-1.28, -0.82), (1.28, 0.82)))
    assert not np.isfinite(L["preferred"]).any() and m.on_preferred is None
    assert L["cost"][_cell(m, 6.0, 3.0)] < 0.1
