"""Vision navigation: camera -> ground, the road memory, the path down the road. No ROS needed."""

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_mission.vision_path import (GroundProjector, ObstacleGrid, PathParams, RoadMemory,  # noqa: E402
                                     _outline_hits, centerline, free_way, goal_along, ground_to_pixel,
                                     render_bev, scan_obstacles, straight_path, RoadColorModel,
                                     ImagePlanner, pixel_to_ground, ground_to_pixel, drivable_mask)


def _cam(pitch_deg: float):
    """Optical frame (x right, y down, z forward) -> base_footprint (x forward, y left, z up), pitched down."""
    r0 = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    p = math.radians(pitch_deg)
    ry = np.array([[math.cos(p), 0.0, math.sin(p)], [0.0, 1.0, 0.0], [-math.sin(p), 0.0, math.cos(p)]])
    return ry @ r0


def test_a_pixel_lands_where_the_geometry_says():
    """The centre pixel of a camera 1.9 m up, pitched 10 deg down, meets the ground 1.9 / tan(10 deg) ahead."""
    R = _cam(10.0)
    g = GroundProjector(400.0, 400.0, 320.0, 240.0, (481, 640), R, (0.0, 0.0, 1.9), stride=1, x_max=30.0)
    k = np.where((g.v == 240) & (g.u == 320))[0]
    assert len(k) == 1
    x, y = g.xy[k[0]]
    assert abs(x - 1.9 / math.tan(math.radians(10.0))) < 0.05 and abs(y) < 1e-6
    # left of centre in the image is left (+y) on the ground; the sky never lands
    left = np.where((g.v == 300) & (g.u == 100))[0][0]
    assert g.xy[left][1] > 0
    assert not np.any(g.v < 240 - 400 * math.tan(math.radians(10.0)) - 1)


def _paint(mem: RoadMemory, fn, extent=((-5, 30), (-15, 15))):
    xs = np.arange(extent[0][0], extent[0][1], mem.res / 2)
    ys = np.arange(extent[1][0], extent[1][1], mem.res / 2)
    X, Y = np.meshgrid(xs, ys)
    X, Y = X.ravel(), Y.ravel()
    road, block = fn(X, Y)
    mem.update(np.stack([X, Y], 1), road.astype(float), block.astype(float), (10.0, 0.0))


def test_it_drives_down_the_middle_of_the_road():
    """A 4 m road whose middle is 0.8 m left of the vehicle: the path moves over to it and stays."""
    mem = RoadMemory()
    _paint(mem, lambda X, Y: ((Y > -1.2) & (Y < 2.8), np.zeros_like(X)))
    vp = centerline(mem, (0.0, 0.0, 0.0), None)
    ys = [p[1] for p in vp.points]
    assert vp.end == "length" and len(vp.points) > 20
    assert abs(ys[-1] - 0.8) < 0.25
    assert max(abs(p[2]) for p in vp.points) < 0.5          # no swerve


def test_at_a_fork_the_goal_picks_the_branch():
    """The road splits at x = 6 into a left and a right branch; the GPS goal is right."""
    def fork(X, Y):
        trunk = (X < 6) & (np.abs(Y) < 2.0)
        left = (X >= 6) & (np.abs(Y - (X - 6) * 0.6 - 2.5) < 1.5)
        right = (X >= 6) & (np.abs(Y + (X - 6) * 0.6 + 2.5) < 1.5)
        return trunk | left | right, np.zeros_like(X)
    mem = RoadMemory()
    _paint(mem, fork)
    vp = centerline(mem, (0.0, 0.0, 0.0), (25.0, -14.0))
    assert vp.points[-1][1] < -3.0
    vp = centerline(mem, (0.0, 0.0, 0.0), (25.0, 14.0))
    assert vp.points[-1][1] > 3.0


def test_something_across_the_road_ends_the_path_before_it():
    mem = RoadMemory()
    _paint(mem, lambda X, Y: (np.abs(Y) < 2.0, (X > 9) & (X < 10.5) & (np.abs(Y) < 2.5)))
    vp = centerline(mem, (0.0, 0.0, 0.0), None)
    assert vp.end == "blocked"
    assert vp.points[-1][0] < 9.0


def test_in_a_wide_yard_it_heads_for_the_goal_clear_of_the_edge():
    mem = RoadMemory()
    _paint(mem, lambda X, Y: ((Y > -10) & (Y < 3.0), np.zeros_like(X)))
    vp = centerline(mem, (0.0, 0.0, 0.0), (20.0, 12.0))            # goal beyond the yard's left edge
    assert vp.points[-1][1] > 0.5                                    # it went left ...
    assert vp.points[-1][1] <= 3.0 - PathParams().edge_m + 0.3     # ... but stays clear of the edge


def test_no_road_seen_gives_no_path():
    vp = centerline(RoadMemory(), (0.0, 0.0, 0.0), None)
    assert vp.points == [] and vp.end == "not seen"


def test_the_memory_keeps_the_road_where_it_is_as_the_vehicle_moves():
    mem = RoadMemory(size_m=20.0)
    xy = np.array([[2.0, 1.0], [2.0, 1.2]])
    mem.update(xy, np.array([1.0, 1.0]), None, (0.0, 0.0))
    mem.update(np.array([[30.0, 0.0]]), np.array([0.0]), None, (28.0, 0.0))   # far: the grid moves along
    r, _ = mem.sample(np.array([2.0, 30.0]), np.array([1.0, 0.0]))
    assert np.isnan(r[0]) and r[1] == 0.0                                     # out of the window: forgotten
    mem2 = RoadMemory(size_m=20.0)
    mem2.update(xy, np.array([1.0, 1.0]), None, (0.0, 0.0))
    mem2.update(np.array([[8.0, 0.0]]), np.array([0.0]), None, (6.0, 0.0))    # a few metres: kept in place
    r2, _ = mem2.sample(np.array([2.0]), np.array([1.0]))
    assert r2[0] == 1.0


def test_goal_along_the_route():
    route = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    g = goal_along(route, (1.0, 0.5), 12.0)
    assert abs(g[0] - 10.0) < 1e-6 and abs(g[1] - 2.0) < 1e-6
    assert goal_along(route, (0.0, 0.0), 100.0) == (10.0, 10.0)


def _lidar(fn, res=0.1, ox=-5.0, oy=-10.0, w=250, h=200, margin=0.25):
    """An ObstacleGrid from fn(X, Y) -> lethal, over the cell centres."""
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (np.arange(h) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    data = np.where(fn(X, Y), 100, 0).astype(np.int16).ravel()
    return ObstacleGrid(data, w, h, res, ox, oy, margin_m=margin)


def test_the_margin_grows_an_obstacle():
    g = _lidar(lambda X, Y: (np.abs(X - 5.0) < 0.05) & (np.abs(Y) < 0.05), margin=0.25)
    assert g.blocked(np.array([5.0, 5.2, 5.45]), np.array([0.0, 0.0, 0.0])).tolist() == [True, True, False]
    assert not g.blocked(np.array([100.0]), np.array([0.0]))[0]          # outside the costmap: not seen, free


def test_the_path_goes_round_what_the_lidar_mapped():
    """2026-12-13: the path ran through a truck the LiDAR had mapped. A post in the middle of a 7 m road."""
    mem = RoadMemory()
    _paint(mem, lambda X, Y: (np.abs(Y) < 3.5, np.zeros_like(X)))
    post = _lidar(lambda X, Y: (np.abs(X - 7.0) < 0.3) & (np.abs(Y) < 0.3))
    vp = centerline(mem, (0.0, 0.0, 0.0), None, obstacles=post)
    assert vp.end == "length", vp.end
    assert not any(_outline_hits(post, x, y, h, PathParams()) for x, y, h in vp.points[1:])
    beside = [p for p in vp.points if 6.4 <= p[0] <= 7.6]                 # level with the post (and margin)
    assert beside and all(abs(p[1]) > 0.79 + 0.3 for p in beside)      # beside it, not through it


def test_a_wall_the_lidar_sees_ends_the_path_with_the_front_clear():
    mem = RoadMemory()
    _paint(mem, lambda X, Y: (np.abs(Y) < 3.0, np.zeros_like(X)))        # the camera: road all the way
    wall = _lidar(lambda X, Y: (X > 9.0) & (X < 9.4))
    vp = centerline(mem, (0.0, 0.0, 0.0), None, obstacles=wall)
    assert vp.end == "obstacle (LiDAR)", vp.end
    x, y, h = vp.points[-1]
    assert x + PathParams().half_length_m < 9.0                         # the front stops short of it


def test_an_obstacle_under_the_deck_stops_it_too():
    """The first 4 m the camera cannot see: the LiDAR still can."""
    mem = RoadMemory()
    xs, ys = np.meshgrid(np.arange(4.0, 30.0, mem.res / 2), np.arange(-3.0, 3.0, mem.res / 2))
    mem.update(np.stack([xs.ravel(), ys.ravel()], 1), np.ones(xs.size), None, (10.0, 0.0))   # seen beyond 4 m
    box = _lidar(lambda X, Y: np.abs(X - 3.0) < 0.3)                    # a wall across, under the deck
    vp = centerline(mem, (0.0, 0.0, 0.0), None, obstacles=box)
    assert vp.end == "obstacle (LiDAR)" and vp.points == []


def test_ground_to_pixel_undoes_the_ground_projection():
    """The path drawn on the camera image lands where the road it came from is."""
    R = _cam(5.5)
    g = GroundProjector(395.0, 395.0, 320.0, 240.5, (481, 640), R, (-0.85, 0.0, 2.03), stride=8)
    uv, front = ground_to_pixel(g.xy, 395.0, 395.0, 320.0, 240.5, R, (-0.85, 0.0, 2.03))
    assert front.all()
    assert np.allclose(uv[:, 0], g.u, atol=1e-6) and np.allclose(uv[:, 1], g.v, atol=1e-6)


def test_the_top_down_picture_puts_things_where_they_are():
    mem = RoadMemory()
    _paint(mem, lambda X, Y: (np.abs(Y) < 2.0, np.zeros_like(X)))
    post = _lidar(lambda X, Y: (np.abs(X - 8.0) < 0.3) & (np.abs(Y) < 0.3))
    img, to_px = render_bev(mem, post, (0.0, 0.0, 0.0))
    u, v = to_px(8.0, 0.0)
    assert tuple(img[int(round(v)), int(round(u))]) == (210, 40, 40)       # the post: red, ahead, centred
    u2, v2 = to_px(4.0, 1.0)
    assert u2 < u and v2 > v                                               # left is left, nearer is lower
    from ugv_mission.vision_path import ROAD_NO_HEIGHT
    assert tuple(img[int(round(v2)), int(round(u2))]) in ROAD_NO_HEIGHT   # the camera's road, no heights: hatched grey


def _carport(unknown=None, res=0.1, ox=-10.0, oy=-10.0, w=200, h=200, margin=0.25):
    """The 2026-12-13 scene: a truck ahead and to the left, a wall behind, an empty road to the right."""
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (np.arange(h) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    lethal = (((X > 2.4) & (X < 3.0) & (Y > -1.2) & (Y < 8.0))        # the truck, ahead and ahead-left
              | ((Y > 2.2) & (Y < 2.6) & (X > -4.0) & (X < 3.0))      # bicycles along the left (room to pivot)
              | ((X > -2.6) & (X < -2.2)))                            # the back wall
    data = np.where(lethal, 100, 0).astype(np.int16)
    if unknown is not None:
        data[unknown(X, Y)] = -1
    return ObstacleGrid(data.ravel(), w, h, res, ox, oy, margin_m=margin)


def test_blocked_ahead_it_finds_the_open_road_to_the_side():
    """2026-12-13: forward a parked truck; to the right an empty road the camera could not see, the LiDAR could."""
    g = _carport()
    fw = free_way(g, (0.0, 0.0, 0.0), None)
    assert fw is not None and fw.turn < -math.radians(35)                 # a turn to the right, on the spot
    path = straight_path((0.0, 0.0, 0.0), fw.yaw, fw.length_m)
    assert len(path) >= 10 and not any(_outline_hits(g, *p, PathParams()) for p in path[1:])


def test_the_free_way_leans_to_the_gps_goal():
    g = _carport()
    fw = free_way(g, (0.0, 0.0, 0.0), (0.0, -30.0))                      # the goal: straight to the right
    assert abs(fw.yaw - (-math.pi / 2)) < math.radians(15)


def test_no_room_to_turn_on_the_spot_no_sideways_way():
    hemmed = _lidar(lambda X, Y: ((np.abs(X - 2.0) < 0.2) | (np.abs(Y) > 1.5) & (np.abs(Y) < 1.7)) & (X > -1.0),
                    ox=-10.0, w=300)
    assert free_way(hemmed, (0.0, 0.0, 0.0), None) is None


def test_unseen_ground_is_not_a_way():
    g = _carport(unknown=lambda X, Y: Y < -1.0)                          # the right: never seen
    fw = free_way(g, (0.0, 0.0, 0.0), None)
    assert fw is None or fw.turn > -math.radians(35)                      # not the right


def test_a_pivot_keeps_its_side():
    open_both = _lidar(lambda X, Y: (X > 2.4) & (X < 3.0), ox=-10.0, w=300)   # a wall ahead, open both sides
    right = free_way(open_both, (0.0, 0.0, 0.0), None, prev_yaw=-math.pi / 2)
    left = free_way(open_both, (0.0, 0.0, 0.0), None, prev_yaw=math.pi / 2)
    assert right.turn < 0 < left.turn


def test_cells_inside_the_hull_do_not_block_it():
    """Lethal cells on the hull's own edges (where it stands) blocked every direction at 0 m (2026-12-13)."""
    g = _carport()
    edged = _lidar(lambda X, Y: ((X > 2.4) & (X < 3.0) & (Y > -1.2) & (Y < 8.0)) | ((X > -2.6) & (X < -2.2))
                   | ((Y > 2.2) & (Y < 2.6) & (X > -4.0) & (X < 3.0))
                   | ((np.abs(Y + 0.72) < 0.05) & (np.abs(X) < 1.0)),                # an edge cell row inside
                   ox=-10.0, w=200)
    assert free_way(edged, (0.0, 0.0, 0.0), None) is None
    fw = free_way(edged.without_hull((0.0, 0.0, 0.0), 1.29, 0.79), (0.0, 0.0, 0.0), None)
    assert fw is not None and fw.turn < 0
    assert free_way(g, (0.0, 0.0, 0.0), None).turn < 0                                  # the clean case unchanged



def _ground(x0, x1, y0, y1, step=0.1, z=lambda X, Y: 0.0 * X):
    X, Y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.column_stack([X.ravel(), Y.ravel(), np.ravel(z(X, Y))])


def test_obstacles_come_from_the_scan_alone():
    """A post on flat ground is an obstacle; the ground round the hull, a tilted plane and a roof are not."""
    tilted = _ground(-10, 10, -10, 10, z=lambda X, Y: 0.035 * Y)            # 2 deg up to the left
    post = np.array([[6.0, 0.0, z] for z in np.arange(0.1, 1.5, 0.1)])
    roof = _ground(2, 6, -3, 3, step=0.2, z=lambda X, Y: 2.8 + 0 * X)        # a carport roof, 2.8 m up
    hull = np.array([[0.5, 0.5, 1.0], [-1.0, -0.6, 2.0]])                    # the vehicle's own deck and mast
    g = scan_obstacles(np.vstack([tilted, post, roof, hull]), (0.0, 0.0, 0.0))
    assert g.blocked(np.array([6.0]), np.array([0.0]))[0]                     # the post
    assert not g.blocked(np.array([4.0, 4.0, 0.0]), np.array([8.0, -8.0, 1.2])).any()   # slope, near the hull
    assert not g.blocked(np.array([4.0]), np.array([1.0]))[0]                 # under the roof
    assert g.seen_free(np.array([4.0]), np.array([4.0]))[0]
    vp = centerline(_open_road(), (0.0, 0.0, 0.0), None, obstacles=g.without_hull((0, 0, 0), 1.29, 0.79))
    assert vp.end == "length" and len(vp.points) > 20                        # it drives, round the post


def _open_road():
    mem = RoadMemory()
    _paint(mem, lambda X, Y: (np.abs(Y) < 4.0, np.zeros_like(X)))
    return mem



def test_mirror_points_off_wet_ground_are_not_the_ground():
    """Wet concrete: beams bounce off the water and return a tree's mirror image BELOW the surface."""
    flat = _ground(-10, 10, -10, 10, step=0.05)                                     # ~16 returns a cell
    mirror = np.array([[5.0 + 0.05 * k, 1.0, -0.05 - 0.15 * k] for k in range(20)])  # from the surface down
    g = scan_obstacles(np.vstack([flat, mirror]), (0.0, 0.0, 0.0))
    assert not g.blocked(np.array([5.2, 5.5]), np.array([1.0, 1.0])).any()         # the open ground: free
    slope = _ground(-10, 10, -10, 10, z=lambda X, Y: -0.1 * np.maximum(X, 0))       # a real 10 % slope down
    assert not scan_obstacles(slope, (0.0, 0.0, 0.0)).blocked(np.array([8.0]), np.array([0.0]))[0]



def test_sam_teaches_the_colour_model_which_finds_the_road_in_the_next_frame():
    """SAM's mask (1 Hz) teaches; the model finds the road in every frame. Grey road, green grass, sky."""
    rng = np.random.default_rng(0)

    def frame(road_cols):
        hsv = np.zeros((120, 160, 3), np.uint8)
        hsv[:40] = (105, 40, 220)                                         # sky
        hsv[40:] = (60, 150, 110)                                         # grass
        hsv[40:, road_cols] = (20, 25, 120)                               # grey road (wherever it is now)
        noise = rng.integers(-6, 7, hsv.shape)
        return np.clip(hsv.astype(int) + noise, 0, 255).astype(np.uint8)
    teach = frame(slice(50, 110))
    road = np.zeros(teach.shape[:2], bool)
    road[40:, 50:110] = True
    m = RoadColorModel()
    assert m.learn(teach, road) and m.ready
    later = frame(slice(70, 130))                                         # the road has moved in the image
    p = m.prob(later)
    assert p[60:, 75:125].mean() > 0.9                                    # found where it is now
    assert p[60:, 10:60].mean() < 0.1 and p[:35].mean() < 0.1            # not the grass, not the sky



def _planner(plan_w=96):
    R = _cam(5.5)
    return ImagePlanner(395.0, 395.0, 320.0, 240.5, (481, 640), R, (-0.85, 0.0, 2.03), plan_w=plan_w), R


def test_pixel_to_ground_inverts_ground_to_pixel():
    R = _cam(5.5)
    pts = np.array([[4.0, 0.0], [8.0, -2.0], [13.0, 3.5]])
    uv, front = ground_to_pixel(pts, 395.0, 395.0, 320.0, 240.5, R, (-0.85, 0.0, 2.03))
    back, ok = pixel_to_ground(uv, 395.0, 395.0, 320.0, 240.5, R, (-0.85, 0.0, 2.03))
    assert front.all() and ok.all() and np.allclose(back, pts, atol=1e-6)


def _road_image(pl, on_road):
    """The planner grid's preferred image of a road on the ground (on_road(x, y) -> bool)."""
    with np.errstate(invalid="ignore"):
        return (pl.ground & on_road(np.nan_to_num(pl.gx), np.nan_to_num(pl.gy))).astype(np.float32)


def test_image_path_follows_a_bending_road_like_roam():
    """Planned in the image (cost from preferred), the path stays on a road that bends left and reaches far."""
    pl, _ = _planner()
    centre = lambda x: 0.04 * np.maximum(x - 4.0, 0.0) ** 2                       # noqa: E731
    pref = _road_image(pl, lambda x, y: np.abs(y - centre(x)) < 2.0)
    plan = pl.plan(pref, goal=(30.0, 10.0))
    g = plan.ground
    assert len(g) > 10 and math.hypot(*g[-1]) > 9.0
    far = g[g[:, 0] > 4.5]
    assert np.all(np.abs(far[:, 1] - centre(far[:, 0])) < 1.3)   # its sides on the road (clear_m 1.0, a cell)
    assert g[-1, 1] > 1.5                                                         # and round the bend


def test_image_path_goes_round_a_lidar_obstacle_on_the_road():
    pl, _ = _planner()
    pref = _road_image(pl, lambda x, y: np.abs(y) < 3.5)
    with np.errstate(invalid="ignore"):
        box = pl.ground & (np.abs(np.nan_to_num(pl.gx) - 8.0) < 0.8) & (np.nan_to_num(pl.gy) > -2.5) \
            & (np.nan_to_num(pl.gy) < 1.2)
    plan = pl.plan(pref, lethal=box, goal=(30.0, 0.0))
    g = plan.ground
    near = g[np.abs(g[:, 0] - 8.0) < 0.8]
    assert len(near) and np.all(near[:, 1] > 1.2 - 0.15)       # left of the box (to a grid cell, ~0.15 m here)
    assert g[-1, 0] > 10.0


def test_image_path_takes_the_fork_towards_the_goal():
    pl, _ = _planner()
    def fork(x, y):
        stem = (x < 7.0) & (np.abs(y) < 2.0)
        left = (x >= 5.0) & (np.abs(y - 0.8 * (x - 5.0)) < 1.6)
        right = (x >= 5.0) & (np.abs(y + 0.8 * (x - 5.0)) < 1.6)
        return stem | left | right
    pref = _road_image(pl, fork)
    assert pl.plan(pref, goal=(20.0, -15.0)).ground[-1, 1] < -2.0
    assert pl.plan(pref, goal=(20.0, 15.0)).ground[-1, 1] > 2.0


def test_image_plan_is_empty_when_the_way_ahead_is_blocked():
    pl, _ = _planner()
    pref = _road_image(pl, lambda x, y: np.abs(y) < 3.0)
    plan = pl.plan(pref, lethal=pl.ground.copy())
    assert plan.end == "blocked ahead" and len(plan.ground) == 0


def test_drivable_mask_keeps_the_road_that_reaches_the_vehicle_only():
    p = np.zeros((100, 120), np.float32)
    p[60:, 40:80] = 1.0                       # the road in front, to the bottom of the image
    p[10:30, 90:118] = 1.0                    # road-coloured, not connected (a wall, the sky)
    m = drivable_mask(p)
    assert m[90, 60] and m[65, 45] and not m[20, 100]



def test_across_a_wide_road_the_path_goes_straight_for_the_gps_waypoint_not_the_middle():
    """2026-12-14: "jangan langsung ambil tengah kalau di jalan luas": a 20 m wide yard, the waypoint 20 deg left."""
    pl, _ = _planner()
    pref = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    b = math.radians(20)
    g = pl.plan(pref, goal=(30 * math.cos(b), 30 * math.sin(b))).ground
    assert abs(math.degrees(math.atan2(g[-1, 1], g[-1, 0])) - 20) < 6       # towards the waypoint
    chord = g[-1] / np.linalg.norm(g[-1])
    off = np.abs(g[:, 0] * chord[1] - g[:, 1] * chord[0])
    assert off.max() < 0.6                                                    # straight, not weaving to the middle


def test_corridor_trapezoid_points_at_the_waypoint_on_a_wide_road_and_bends_on_a_narrow_one():
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    wide = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    best = corridors(pl, wide, goal=(20.0, 6.0))[0]
    assert best.end == "length" and best.length_m > 13 and best.goal_off_deg < 8
    assert best.curvature > 0                                                 # bending left, to the waypoint
    straight = corridors(pl, wide, goal=None)[0]
    assert abs(straight.heading_deg) < 1e-6 and straight.length_m > 13        # no route: straight on
    # a LiDAR obstacle straight ahead on the wide road: the corridor goes past it, not into it
    hit = lambda pts: (np.abs(pts[:, 0] - 8.0) < 0.5) & (np.abs(pts[:, 1]) < 0.5)   # noqa: E731
    past = corridors(pl, wide, goal=(30.0, 0.0), blocked=hit)[0]
    assert past.length_m > 13 and abs(past.heading_deg) > 5 and past.goal_off_deg < 25
    # a narrow road bending left (no room for a straight band): the arc that follows it
    bend = _road_image(pl, lambda x, y: np.abs(y - 0.06 * x ** 2) < 1.6)
    best = corridors(pl, bend, goal=(10.0, 10.0))[0]
    assert best.length_m >= 6 and best.curvature > 0



def test_lidar_split_tells_ground_from_a_parked_vehicle_on_a_slope():
    from ugv_mission.vision_path import lidar_ground_split
    xs, ys = np.meshgrid(np.arange(2.0, 15.0, 0.2), np.arange(-5.0, 5.0, 0.2))
    ground = np.column_stack([xs.ravel(), ys.ravel(), 0.05 * xs.ravel()])          # 5 % uphill
    car = np.array([[8.0 + a, 1.0 + b, 0.4 + 0.05 * 8 + c] for a in np.arange(0, 2, 0.2)
                    for b in np.arange(0, 1.6, 0.2) for c in (0.0, 0.5, 1.0)])
    g, o = lidar_ground_split(np.vstack([ground, car]))
    assert g[:len(ground)].mean() > 0.95 and o[len(ground):].mean() > 0.6 and not o[:len(ground)].any()


def test_the_lidar_teaches_the_road_when_sam_finds_none():
    """2026-12-14: SAM found the road in a third of the frames; the LiDAR's ground points teach it in every one."""
    from ugv_mission.vision_path import RoadColorModel, above_horizon
    rng = np.random.default_rng(1)
    hsv = np.zeros((120, 160, 3), np.uint8)
    hsv[:50] = (100, 30, 230)                    # sky
    hsv[45:60] = (55, 170, 80)                   # trees on the horizon
    hsv[60:] = (15, 40, 110)                     # grey-brown concrete
    hsv = np.clip(hsv.astype(int) + rng.integers(-5, 6, hsv.shape), 0, 255).astype(np.uint8)
    ground_uv = np.column_stack([rng.integers(10, 150, 400), rng.integers(70, 118, 400)])
    tree_uv = np.column_stack([rng.integers(10, 150, 60), rng.integers(46, 58, 60)])
    R = _cam(5.5)
    above = above_horizon(100.0, 100.0, 80.0, 60.0, (120, 160), R)
    m = RoadColorModel()
    assert m.learn_pixels(hsv, ground_uv, tree_uv, other_mask=above) and m.ready
    p = m.prob(hsv)
    assert p[70:].mean() > 0.9 and p[46:58].mean() < 0.2 and p[:30].mean() < 0.2



def test_one_frames_patch_does_not_flip_the_corridor_when_memory_and_lidar_know_the_ground():
    """2026-12-14 "masih ga stabil": a dirt patch across the straight corridor in one frame's mask turned it hard
    left. The road memory / the LiDAR's free ground (many frames) decide where they know."""
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    patchy = _road_image(pl, lambda x, y: (np.abs(y) < 10.0) & ~((x > 7.0) & (x < 8.5) & (np.abs(y) < 1.5)))
    flipped = corridors(pl, patchy, goal=None)[0]
    assert abs(flipped.heading_deg) > 1 or flipped.length_m < 8            # the image alone: it swerves / stops
    known = lambda q: np.where(np.abs(q[:, 1]) < 10.0, 1.0, np.nan)          # noqa: E731  memory: all road
    steady = corridors(pl, patchy, goal=None, ground_road=known)[0]
    assert abs(steady.heading_deg) < 1e-6 and steady.length_m > 13


def test_the_corridor_keeps_its_heading_unless_another_is_clearly_better():
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    wide = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    goal = (20.0, 20.0 * math.tan(math.radians(12)))                         # 12 deg left: 10 and 15 near-equal
    first = corridors(pl, wide, goal=goal)[0]
    again = corridors(pl, wide, goal=(20.0, 20.0 * math.tan(math.radians(13))), prev_heading_deg=first.heading_deg)[0]
    assert again.heading_deg == first.heading_deg


def test_camera_vets_lidar_obstacles_grass_goes_a_concrete_step_and_a_pole_stay():
    """2026-12-14: tall grass on the verge cut the camera's road (dismissed when the camera sees low-risk ground);
    then a raised concrete slab's edge was dismissed too and the path went onto it: only GRASS is dismissed."""
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    R = _cam(5.5)
    geo = (395.0, 395.0, 320.0, 240.5, R, (-0.85, 0.0, 2.03), False)
    hsv = np.zeros((481, 640, 3), np.uint8)
    hsv[:] = (20, 20, 120)                                   # grey concrete everywhere ...
    hsv[:, :320] = (60, 160, 120)                            # ... but grass on the left half of the image
    node = types.SimpleNamespace(
        confirm=True, risk=(0, np.full((481, 640), 0.2, np.float32)), t_risk=mod.time.monotonic(), sam_risk_age=1.5,
        cam_frame="cam", ground_z=0.0, obs_min_h=0.22, obs_max_h=2.05, confirm_risk=0.5, confirm_tall=1.2, vetted=0,
        frames=[(0, hsv)], _geometry=lambda f, h, w: geo)
    xs, ys = np.meshgrid(np.arange(3.0, 12.0, 0.05), np.arange(-4.0, 4.0, 0.05))
    ground = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    grass = np.array([[6.0 + a, 2.0 + b, 0.4] for a in (0, 0.3, 0.6) for b in (0, 0.3, 0.6)])     # left: tufts
    step = np.array([[6.0 + a, -2.0 + b, 0.3] for a in (0, 0.1, 0.2) for b in (0, 0.1, 0.2)])     # right: concrete
    pole = np.array([[7.0, 1.0, z] for z in np.arange(0.4, 2.0, 0.1)])
    behind = np.array([[-5.0, 0.0, 0.6], [-5.0, 0.1, 0.7]])
    bx, by = np.meshgrid(np.arange(9.0, 10.5, 0.05), np.arange(1.5, 3.5, 0.05))           # a grass BANK (left)
    bank = np.column_stack([bx.ravel(), by.ravel(), 0.5 * (by.ravel() - 1.5)])
    P = np.vstack([ground, grass, step, pole, behind, bank])
    kept = {tuple(np.round(p, 2)) for p in mod.VisionPathNode._camera_vetted(node, P, (0.0, 0.0, 0.0))}
    assert not any(tuple(np.round(g, 2)) in kept for g in grass)                     # grass tufts: dismissed
    assert all(tuple(np.round(q, 2)) in kept for q in step)                            # a concrete step: kept
    assert all(tuple(np.round(q, 2)) in kept for q in pole if q[2] >= 1.2)             # tall: always
    assert all(tuple(np.round(q, 2)) in kept for q in behind)                          # the camera can't see it
    high_bank = bank[bank[:, 2] > 0.4]
    assert np.mean([tuple(np.round(q, 2)) in kept for q in high_bank]) > 0.9           # a grass bank: kept


def test_route_direction_ignores_a_sideways_gps_offset_but_turns_before_a_junction():
    """2026-12-14: the bearing from the raw GPS fix to a route point 15 m on said 15-24 deg left on a straight
    road; the route's own direction says straight on."""
    from ugv_mission.vision_path import goal_along, route_direction_goal
    straight = [(float(x), 0.0) for x in range(-10, 60, 5)]
    here = (0.0, -4.0)                                                   # 4 m to the right of the line
    old = goal_along(straight, here, 15.0)
    assert math.degrees(math.atan2(old[1] - here[1], old[0] - here[0])) > 10     # the old: off to the left
    g = route_direction_goal(straight, here, 15.0)
    assert abs(math.degrees(math.atan2(g[1] - here[1], g[0] - here[0]))) < 0.5  # the new: straight on
    turn = [(float(x), 0.0) for x in range(-10, 11, 5)] + [(10.0, float(y)) for y in range(5, 40, 5)]
    g2 = route_direction_goal(turn, (0.0, -3.0), 15.0)
    b2 = math.degrees(math.atan2(g2[1] + 3.0, g2[0]))
    assert 15 < b2 < 40                                                  # a junction ahead: towards it


def test_corridor_keeps_to_the_road_inside_the_goal_deadband():
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    wide = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    b = math.radians(12)
    goal = (20 * math.cos(b), 20 * math.sin(b))
    assert abs(corridors(pl, wide, goal=goal, goal_deadband_deg=15.0)[0].heading_deg) < 1e-6   # straight on
    assert corridors(pl, wide, goal=goal, goal_deadband_deg=0.0)[0].heading_deg > 5              # without: turns


def test_lidar_ignores_its_own_side_mount_and_branches_above_the_vehicle():
    """2026-12-14: a dense return 0.9-1.1 m right of the middle every scan (mounted / a rider), and low branches
    2.0-2.4 m up over a tree-lined road, both marked red; the LiDAR on the hoop is the top at ~1.85 m."""
    xs, ys = np.meshgrid(np.arange(-6.0, 12.0, 0.15), np.arange(-6.0, 6.0, 0.15))
    ground = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    mount = np.array([[x, -1.0, z] for x in np.arange(-0.5, 0.8, 0.05) for z in np.arange(0.4, 1.4, 0.1)])
    branch = np.array([[6.0 + a, b, 2.2] for a in np.arange(0, 1.0, 0.05) for b in np.arange(-1.0, 1.0, 0.05)])
    post = np.array([[7.0, 2.5, z] for z in np.arange(0.3, 1.8, 0.05)])
    P = np.vstack([ground, mount, branch, post])
    old = scan_obstacles(P, (0.0, 0.0, 0.0), max_h=2.4)
    new = scan_obstacles(P, (0.0, 0.0, 0.0), max_h=2.05, side_pad=0.35)
    hit = lambda g, x, y: bool(g._look(g.hit, np.array([x]), np.array([y]))[0])   # noqa: E731
    assert hit(old, 0.0, -1.0) and not hit(new, 0.0, -1.0)            # the side mount: self now
    assert hit(old, 6.5, 0.0) and not hit(new, 6.5, 0.0)              # the branch over the road: above the vehicle
    assert hit(new, 7.0, 2.5)                                          # a real post still is


def test_the_road_is_the_preferred_surface_not_the_low_risk_lawn_beside_it():
    """2026-12-14: grass (risk 0.2) read as road and the vehicle left the paved road ("tidak dapat membedakan
    lajur"). Taught by SAN's preferred mask, the lawn is "not road" though its risk is low."""
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_teach", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    from ugv_mission.vision_path import RoadColorModel
    rng = np.random.default_rng(3)
    hsv = np.zeros((120, 160, 3), np.uint8)
    hsv[:40] = (100, 30, 230)                    # sky
    hsv[40:] = (45, 140, 120)                    # the lawn
    hsv[40:, 60:110] = (15, 25, 115)             # the paved road through it
    hsv = np.clip(hsv.astype(int) + rng.integers(-5, 6, hsv.shape), 0, 255).astype(np.uint8)
    pref = np.zeros((481, 640), np.uint8)
    pref[160:, 240:440] = 255                    # SAN: the road (at its own size)
    risk = np.full((481, 640), 0.5, np.float32)
    risk[160:] = 0.2                             # grass: low risk, labelled
    risk[160:, 240:440] = 0.0                    # road
    risk[:150] = 1.0                             # trees / sky region labelled as a hazard
    for road_from, lawn_is_road in (("preferred", False), ("low_risk", True)):
        node = types.SimpleNamespace(frames=[(5, hsv)], teach_dt=0.2, prior_risk=0.5, road_from=road_from,
                                     drive_risk=0.4, hazard_risk=0.7, model=RoadColorModel(),
                                     _veg=lambda hsv_: None)
        mod.VisionPathNode._teach(node, 5, pref, risk)
        p = node.model.prob(hsv)
        assert p[60:, 70:100].mean() > 0.8                                   # the road: road
        assert (p[60:, 5:50].mean() > 0.5) == lawn_is_road                    # the lawn: only with low_risk


def test_lidar_way_out_may_not_leave_the_road_the_camera_knows():
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_onroad", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    from ugv_mission.vision_path import straight_path
    mem = RoadMemory(res=0.25, size_m=40.0, alpha=1.0)
    _paint(mem, lambda x, y: (np.where(np.abs(y) < 2.0, 1.0, 0.0), np.zeros_like(x)))   # a road, lawn beside it
    node = types.SimpleNamespace(way_out_on_road=0.6, mem=mem)
    along = straight_path((0.0, 0.0, 0.0), 0.0, 8.0)
    onto_lawn = straight_path((0.0, 0.0, 0.0), math.radians(-60), 8.0)
    assert mod.VisionPathNode._on_road(node, along)
    assert not mod.VisionPathNode._on_road(node, onto_lawn)


def test_without_a_route_the_corridor_follows_a_bending_road_not_straight_onto_the_verge():
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    bend = _road_image(pl, lambda x, y: np.abs(y - 0.02 * np.maximum(x - 3.0, 0.0) ** 2) < 2.0)   # bends left
    best = corridors(pl, bend, goal=None)[0]
    assert best.heading_deg > 5 and best.length_m >= 10           # along the bend, far


def test_grass_is_not_the_paved_road_even_where_the_segmentation_says_so():
    from ugv_mission.vision_path import road_is_paved, vegetation_mask
    hsv = np.zeros((60, 80, 3), np.uint8)
    hsv[:, :40] = (60, 160, 120)                 # grass verge: saturated green
    hsv[:, 40:] = (40, 25, 110)                  # wet concrete with a green tint: low saturation
    veg = vegetation_mask(hsv)
    assert veg[:, :40].all() and not veg[:, 40:].any()
    assert road_is_paved(["paved road"]) and road_is_paved(["dirt road"])
    assert not road_is_paved(["grass field"]) and not road_is_paved([])


def test_flat_first_the_corridor_avoids_a_berm_the_lidar_sees():
    """2026-12-14 "naik-naik": the straight corridor put one track on a raised berm; the way at the vehicle's own
    level wins (a smooth cost, not an obstacle)."""
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    wide = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    berm = lambda q: np.where((q[:, 1] > 0.3) & (q[:, 1] < 2.5) & (q[:, 0] > 2.0), 0.3, 0.0)   # noqa: E731
    flat = lambda q: np.zeros(len(q))                                                          # noqa: E731
    on_flat = corridors(pl, wide, goal=None, height=flat)[0]
    assert abs(on_flat.heading_deg) < 1e-6 and on_flat.rough_m < 0.01          # level ground: as before
    cs = corridors(pl, wide, goal=None, height=berm)
    best, straight = cs[0], [c for c in cs if abs(c.heading_deg) < 1e-6][0]
    assert best.heading_deg < -1                                                # away from the berm, to the right
    assert best.rough_m < straight.rough_m and straight.rough_m > 0.05          # the straight one runs over it


def test_lidar_grid_keeps_the_ground_height_where_it_is_free():
    xs, ys = np.meshgrid(np.arange(2.0, 10.0, 0.1), np.arange(-3.0, 3.0, 0.1))
    z = np.where(ys.ravel() > 1.0, 0.25, 0.0)                                   # a 25 cm berm on the left
    P = np.column_stack([xs.ravel(), ys.ravel(), z])
    g = scan_obstacles(P, (0.0, 0.0, 0.0))
    hl = g.height_at(np.array([5.0, 5.0, 30.0]), np.array([-1.0, 2.0, 0.0]))
    assert abs(hl[0]) < 0.05 and abs(hl[1] - 0.25) < 0.05 and np.isnan(hl[2])


def test_a_corridor_whose_track_rides_up_a_bank_moves_to_the_level_side():
    """2026-12-14 "ini ada tanjakan, harusnya pilih ke kanan": the left of the corridor climbed a bank; a bank
    that only starts beyond the vehicle's side is not in its way (it stays on its own level)."""
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    wide = _road_image(pl, lambda x, y: np.abs(y) < 10.0)
    on_it = lambda q: np.where(q[:, 1] > 0.6, 0.35 * np.minimum((q[:, 1] - 0.6) / 1.0, 1.0), 0.0)    # noqa: E731
    beyond = lambda q: np.where(q[:, 1] > 2.2, 0.35 * np.minimum((q[:, 1] - 2.2) / 1.0, 1.0), 0.0)   # noqa: E731
    assert corridors(pl, wide, goal=None, height=on_it)[0].heading_deg < -1       # off the bank, right
    assert abs(corridors(pl, wide, goal=None, height=beyond)[0].heading_deg) < 1e-6   # not in its way: straight


def test_a_straight_road_with_small_bumps_stays_straight():
    """2026-12-14 "kenapa ga lurus aja": a few cm of unevenness (noise, crown, grass) must not steer it off."""
    from ugv_mission.vision_path import corridors
    pl, _ = _planner()
    road = _road_image(pl, lambda x, y: np.abs(y) < 4.0)
    rng = np.random.default_rng(7)
    bumpy = lambda q: 0.03 * np.sin(3.1 * q[:, 0]) + 0.02 * np.cos(4.7 * q[:, 1]) + rng.normal(0, 0.01, len(q))  # noqa
    crown = lambda q: -0.03 * np.abs(q[:, 1])                                   # noqa: E731  a road's crown
    for h in (bumpy, crown):
        assert abs(corridors(pl, road, goal=None, height=h)[0].heading_deg) < 1e-6


def test_lidar_reads_the_ground_as_height_off_the_vehicles_level():
    """2026-12-15 LoNG's height grid ("bukan diskrit obstacle atau bukan"): a road climbing evenly is the
    vehicle's own level; a bank beside it is terrain whose cost rises with its height (not an obstacle); only
    what is steeper than the vehicle can climb is hard."""
    from ugv_mission.vision_path import height_cost
    xs, ys = np.meshgrid(np.arange(-6.0, 12.0, 0.1), np.arange(-6.0, 6.0, 0.1))
    X, Y = xs.ravel(), ys.ravel()
    Z = 0.10 * X + np.where(Y < -2.0, 0.24 * np.minimum(-2.0 - Y, 3.0), 0.0) \
        + np.where(Y > 2.5, 0.60 * np.minimum(Y - 2.5, 2.0), 0.0)        # road +10 %; 24 % bank right; 60 % left
    g = scan_obstacles(np.column_stack([X, Y, Z]), (0.0, 0.0, 0.0), max_h=2.05, min_h=0.22)
    look = lambda grid, x, y: bool(g._look(grid, np.array([x]), np.array([y]))[0])   # noqa: E731
    dz = lambda x, y: float(g.dz_at(np.array([x]), np.array([y]))[0])               # noqa: E731
    assert abs(g.plane[1] - 0.10) < 0.02                       # the vehicle's contour: the road's own climb
    assert abs(dz(8.0, 0.0)) < 0.03 and abs(dz(-4.0, 0.0)) < 0.03   # the climbing road: level for the vehicle
    assert not look(g.hit, 6.0, -3.5) and dz(6.0, -3.5) > 0.25     # the gentle bank: terrain, well above
    assert height_cost(dz(6.0, -4.5)) > height_cost(dz(6.0, -3.0)) > height_cost(dz(6.0, 0.0))   # rising
    assert look(g.hit, 6.0, 3.5) and look(g.steep, 6.0, 3.5)       # steeper than it can climb: hard


def test_height_contours_are_drawn_on_the_camera_picture_dense_on_a_bank():
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_contours", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    xs, ys = np.meshgrid(np.arange(-6.0, 14.0, 0.1), np.arange(-6.0, 6.0, 0.1))
    X, Y = xs.ravel(), ys.ravel()
    Z = np.where(Y > 2.0, 0.24 * np.minimum(Y - 2.0, 3.0), 0.0)                 # flat road, a bank on the left
    g = scan_obstacles(np.column_stack([X, Y, Z]), (0.0, 0.0, 0.0), max_h=2.05, min_h=0.22)
    node = types.SimpleNamespace(pose=(0.0, 0.0, 0.0), ground_z=0.0)
    node._odom_to_ground = lambda xy: mod.VisionPathNode._odom_to_ground(node, xy)
    view = np.zeros((481, 640, 3), np.uint8)
    R = _cam(5.5)
    mod.VisionPathNode._draw_contours(node, view, g, (395.0, 395.0, 320.0, 240.5), R, (-0.85, 0.0, 2.03))
    drawn = view.any(axis=2)
    assert drawn[:, :280].sum() > 20 * drawn[:, 360:].sum() + 50              # the bank (left): many lines


def test_no_road_seen_the_gps_route_from_where_the_vehicle_is_cut_at_the_lidar():
    """2026-12-14 "ga continuous": the mission's own route fallback went through the terrain costmap and aborted;
    now the vision node gives the route itself, joined gently from the vehicle, cut at the LiDAR's obstacles."""
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_route", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    node = types.SimpleNamespace(route=[(float(x), 0.0) for x in range(-5, 40, 5)], prm=PathParams())
    node._cut_at_obstacles = lambda pts, obs: mod.VisionPathNode._cut_at_obstacles(node, pts, obs)
    pts = mod.VisionPathNode._route_path(node, (0.0, -2.0), 0.0, None)
    assert abs(pts[0][0]) < 1e-6 and abs(pts[0][1] + 2.0) < 1e-6           # starts where the vehicle is
    assert abs(pts[-1][1]) < 0.3 and 12 < pts[-1][0] < 15                   # on the route line by its end
    wall = _lidar(lambda X, Y: (np.abs(X - 7.0) < 0.3) & (np.abs(Y) < 3.0))
    cut = mod.VisionPathNode._route_path(node, (0.0, -2.0), 0.0, wall)
    assert len(cut) < len(pts) and max(q[0] for q in cut) < 7.0             # stops before the wall


def test_someone_behind_the_vehicle_does_not_cut_the_path_ahead():
    import importlib.util
    import types
    path = os.path.join(os.path.dirname(__file__), "..", "scripts", "vision_path_node.py")
    spec = importlib.util.spec_from_file_location("vision_path_node_rear", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    node = types.SimpleNamespace(prm=PathParams())
    pts = [(0.5 * i, 0.0, 0.0) for i in range(29)]                          # 14 m straight ahead
    behind = _lidar(lambda X, Y: (np.abs(X + 1.0) < 0.2) & (np.abs(Y) < 0.3))  # a person 1 m behind the centre
    cut, hit = mod.VisionPathNode._cut_at_obstacles(node, pts, behind)
    assert not hit and len(cut) == len(pts)
    ahead = _lidar(lambda X, Y: (np.abs(X - 6.0) < 0.2) & (np.abs(Y) < 0.3))   # one 6 m ahead still cuts
    cut, hit = mod.VisionPathNode._cut_at_obstacles(node, pts, ahead)
    assert hit and max(q[0] for q in cut) < 6.0



def test_objects_stay_hard_raised_ground_is_terrain():
    """Something standing in a cell (a post, a step's face) is an object; a slab's top, a berm: terrain with its
    height off the vehicle's level; branches over the road with no ground seen under them: neither."""
    xs, ys = np.meshgrid(np.arange(-6.0, 12.0, 0.05), np.arange(-6.0, 6.0, 0.05))
    X, Y = xs.ravel(), ys.ravel()
    slab = (X > 5.0) & (X < 8.0) & (Y > 1.0) & (Y < 4.0)
    Z = np.where(slab, 0.30, 0.0)
    face = np.array([[5.0, y, z] for y in np.arange(1.0, 4.0, 0.05) for z in np.arange(0.0, 0.30, 0.03)])
    post = np.array([[7.0, -2.0, z] for z in np.arange(0.0, 1.6, 0.05)] * 3)
    canopy = np.array([[9.0 + a, -3.0 + b, 2.6] for a in np.arange(0, 1.0, 0.1) for b in np.arange(0, 1.0, 0.1)])
    P = np.vstack([np.column_stack([X, Y, Z]), face, post, canopy])
    P = P[~((np.abs(P[:, 0] - 9.5) < 0.6) & (np.abs(P[:, 1] + 2.5) < 0.6) & (P[:, 2] < 1.0))]   # canopy hides ground
    g = scan_obstacles(P, (0.0, 0.0, 0.0), max_h=2.05, min_h=0.22)
    look = lambda grid, x, y: bool(g._look(grid, np.array([x]), np.array([y]))[0])   # noqa: E731
    dz = lambda x, y: float(g.dz_at(np.array([x]), np.array([y]))[0])               # noqa: E731
    assert look(g.hit, 7.0, -2.0)                                  # the post: an object
    assert look(g.hit, 5.0, 2.5)                                   # the slab's face: an object (a 30 cm step)
    assert not look(g.hit, 6.5, 2.5) and abs(dz(6.5, 2.5) - 0.30) < 0.05   # its top: terrain, 30 cm up
    assert not look(g.hit, 9.5, -2.5)                              # branches above: not in the way


def test_the_top_down_picture_is_a_height_grid_grey_level_green_higher_blue_lower():
    xs, ys = np.meshgrid(np.arange(-4.0, 16.0, 0.1), np.arange(-8.0, 8.0, 0.1))
    X, Y = xs.ravel(), ys.ravel()
    Z = np.where(Y > 3.0, 0.40, np.where(Y < -3.0, -0.40, 0.0))
    g = scan_obstacles(np.column_stack([X, Y, Z]), (0.0, 0.0, 0.0), max_h=2.05, min_h=0.22, max_slope=0)
    img, to_px = render_bev(RoadMemory(), g, (0.0, 0.0, 0.0))
    px = lambda x, y: img[int(round(to_px(x, y)[1])), int(round(to_px(x, y)[0]))].astype(int)   # noqa: E731
    lv, up, dn = px(8.0, 0.0), px(8.0, 5.0), px(8.0, -5.0)
    assert abs(lv[0] - lv[1]) < 10 and abs(lv[1] - lv[2]) < 10          # level: grey
    assert up[1] > up[0] + 40 and up[1] > up[2] + 40                     # higher: green
    assert dn[2] > dn[0] + 40 and dn[2] > dn[1] + 20                     # lower: blue


def test_the_lidar_way_out_keeps_to_the_vehicles_level():
    """The way out (LiDAR only) does not go up a bank because nothing STANDS there any more."""
    xs, ys = np.meshgrid(np.arange(-10.0, 10.0, 0.1), np.arange(-10.0, 10.0, 0.1))
    X, Y = xs.ravel(), ys.ravel()
    Z = np.where(X > 2.5, 0.45 * np.minimum(X - 2.5, 3.0), 0.0)                # a bank straight ahead
    g = scan_obstacles(np.column_stack([X, Y, Z]), (0.0, 0.0, 0.0), max_h=2.05, min_h=0.22)
    g = g.without_hull((0.0, 0.0, 0.0), 1.29, 0.79)
    fw = free_way(g, (0.0, 0.0, 0.0), (20.0, 0.0), PathParams())
    assert fw is not None and abs(math.degrees(fw.yaw)) > 30                  # not up the bank, though the goal is


def test_the_image_path_keeps_to_the_vehicles_level_when_the_ground_rises():
    pl, _ = _planner()
    pref = _road_image(pl, lambda x, y: np.abs(y) < 5.0)
    with np.errstate(invalid="ignore"):
        rise = np.where(pl.ground & (np.nan_to_num(pl.gy) > -0.5), 1.0, 0.0)  # all ground left of -0.5 m: off level
    plan = pl.plan(pref, goal=(20.0, 0.0), height=rise, w_height=30.0)
    g = plan.ground
    assert len(g) > 5 and np.mean(g[3:, 1] < -0.3) > 0.7                      # it keeps to the level (right) side


# ── keeping to the camera's road through a bad moment (2026-12-15 "tidak tiba-tiba ganti ke GPS mode") ─────

def test_a_bad_moment_keeps_the_cameras_road_and_the_route_comes_only_after_a_while():
    from ugv_mission.vision_path import PathArbiter
    arb = PathArbiter(hold_s=3.0, fallback_after_s=2.0, return_s=0.6)
    road = [(float(x), 0.0, 0.0) for x in range(15)]
    t = 0.0
    while t < 1.0:                                   # the camera's road, every tick
        assert arb.step(t, True, road, t) == "camera"
        arb.src = "camera"
        t += 0.1
    # one bad frame, then a whole second of them: its last road is kept (no GPS route, no LiDAR way out)
    for k in range(10):
        assert arb.step(t, False) == "held"
        arb.src = "held"
        t += 0.1
    # the kept road ends (cut short / the vehicle left it): wait, the route only fallback_after_s after the last
    assert arb.held_failed(t) == "wait"
    assert arb.held_failed(arb.t_ok + 2.05) == "fallback"
    # past hold_s without the camera's road: the fallback (the GPS route)
    t = arb.good[0] + 3.2
    assert arb.step(t, False) == "fallback"
    arb.src = "route"
    # the road again: one good frame is not the way back; return_s of them in a row is
    assert arb.step(t + 0.1, True, road, t + 0.1) == "fallback"
    arb.src = "route"
    assert arb.step(t + 0.2, False) == "fallback"        # the streak broke: the route still
    arb.src = "route"
    for k in range(6):
        d = arb.step(t + 0.3 + 0.1 * k, True, road, t + 0.3 + 0.1 * k)
        arb.src = "route" if d == "fallback" else "camera"
    assert d == "fallback"                               # 0.5 s of road
    assert arb.step(t + 0.95, True, road, t + 0.95) == "camera"


def test_the_kept_road_starts_at_the_vehicle_and_is_dropped_once_it_left_it():
    from ugv_mission.vision_path import trim_to_vehicle
    road = [(0.5 * i, 0.0, 0.0) for i in range(29)]                    # 14 m straight on, odom
    kept = trim_to_vehicle(road, (3.1, 0.2, 0.05))
    assert kept is not None and abs(kept[0][0] - 3.0) < 1e-9 and kept[-1][0] == 14.0
    assert trim_to_vehicle(road, (3.0, 2.0, 0.0)) is None                # 2 m beside it: took another way
    assert trim_to_vehicle(road, (3.0, 0.0, math.radians(80))) is None   # turned on the spot
    assert trim_to_vehicle(road, (14.2, 0.0, 0.0)) is None               # at its end: nothing left


def test_a_frame_whose_road_suddenly_shrinks_is_left_out_but_a_lasting_change_is_taken():
    from ugv_mission.vision_path import ShareWatch, band_share
    m = np.zeros((60, 80), bool)
    m[30:, 20:60] = True                                                 # the road ahead
    usual = band_share(m)
    assert usual > 0.7
    w = ShareWatch(drop=0.4, max_skip=2)
    for _ in range(5):
        assert w.ok(usual)
    assert not w.ok(0.1)                                                 # a shadow, the sun: one bad frame
    assert w.ok(usual * 0.9)                                             # the road back: taken
    assert w.ok(usual * 0.6)                                             # less road, gradually: the scene
    assert not w.ok(0.05) and not w.ok(0.05)                             # it lasts...
    assert w.ok(0.05) and w.ok(0.05)                                     # ...it is the scene (a turn): taken
    assert w.ignored == 3
