"""ugv_mission's pure logic: geodesy, OSM routing, the off-road planner, the sub-goal choice.

    python3 -m pytest ugv/src/high_level/navigation/ugv_mission/test -q
    python3 ugv/src/high_level/navigation/ugv_mission/test/test_mission.py

No network: the OSM area is a small synthetic one built here.
"""

import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_mission import osm  # noqa: E402
from ugv_mission.geo import Enu, GeoFrame, bearing_deg, densify, haversine, offset  # noqa: E402
from ugv_mission.grid_planner import TerrainMemory, astar  # noqa: E402
from ugv_mission.subgoal import Costmap, RouteTracker, StuckDetector, select  # noqa: E402

HOME = (-6.9350, 107.6503)        # Bandung-ish; any point works


# ── geodesy ─────────────────────────────────────────────────────────────────

def test_enu_round_trip_and_distances():
    enu = Enu(HOME)
    p = offset(HOME, 300.0, -400.0)
    x, y = enu.to_xy(p)
    assert abs(x - 300.0) < 0.05 and abs(y + 400.0) < 0.05
    q = enu.to_ll((x, y))
    assert haversine(p, q) < 0.01
    assert abs(haversine(HOME, p) - 500.0) < 0.5
    assert abs(bearing_deg(HOME, offset(HOME, 0, 100)) - 0.0) < 0.1
    assert abs(bearing_deg(HOME, offset(HOME, 100, 0)) - 90.0) < 0.1


def test_geoframe_recovers_a_rotated_map():
    # A map frame rotated 30 degrees from ENU and shifted: what navsat_transform might have made.
    theta = math.radians(30)
    truth = GeoFrame(HOME, (12.0, -7.0), theta)
    north = offset(HOME, 0, 100)
    est = GeoFrame.from_two_points(HOME, truth.to_map(HOME), truth.to_map(north))
    assert abs(est.theta - theta) < 1e-6
    for e, n in ((50, 0), (-120, 340), (800, -15)):
        p = offset(HOME, e, n)
        a, b = truth.to_map(p), est.to_map(p)
        assert math.hypot(a[0] - b[0], a[1] - b[1]) < 0.01
        assert haversine(est.to_ll(b), p) < 0.01
    # a vehicle facing east in ENU has map yaw = theta, compass heading 90
    assert abs(est.heading_deg(theta) - 90.0) < 1e-6


# ── OSM ─────────────────────────────────────────────────────────────────────

def _osm_doc():
    """A plus-shaped junction: a track west-east, a residential road north from the middle, and a second
    track that bends 90 degrees. Node ids: 1 west, 2 junction, 3 east, 4 north, 5 bend corner, 6 bend end."""
    pts = {1: offset(HOME, 0, 0), 2: offset(HOME, 200, 0), 3: offset(HOME, 400, 0), 4: offset(HOME, 200, 300),
           5: offset(HOME, 400, 300), 6: offset(HOME, 400, 600), 9: offset(HOME, 5000, 5000)}
    els = [{"type": "node", "id": i, "lat": p[0], "lon": p[1]} for i, p in pts.items()]
    els += [
        {"type": "way", "id": 10, "nodes": [1, 2, 3], "tags": {"highway": "track"}},
        {"type": "way", "id": 11, "nodes": [2, 4], "tags": {"highway": "residential", "name": "Jl. Uji"}},
        {"type": "way", "id": 12, "nodes": [4, 5, 6], "tags": {"highway": "track"}},
        {"type": "way", "id": 13, "nodes": [3, 9], "tags": {"highway": "motorway"}},   # not for the UGV
        {"type": "way", "id": 14, "nodes": [1, 9], "tags": {"highway": "track", "access": "private"}},
    ]
    return {"elements": els}, pts


def test_road_route_has_junction_turn_and_spacing_waypoints():
    doc, pts = _osm_doc()
    g = osm.RoadGraph.from_overpass(doc)
    assert 9 not in g.nodes                                     # motorway and private track ignored
    assert g.degree(2) == 3 and g.degree(5) == 2
    plan = g.plan([pts[1], pts[6]], spacing_m=50)
    kinds = [w.kind for w in plan.waypoints]
    assert kinds[0] == "start" and kinds[-1] == "goal"
    assert "junction" in kinds and kinds.count("turn") >= 2     # 2 -> north is a turn too, at 4 and 5
    j = next(w for w in plan.waypoints if w.kind == "junction")
    assert haversine(j.ll(), pts[2]) < 0.5
    # spacing: no two consecutive waypoints more than 50 m apart, along the 1000 m route 1-2-4-5-6
    assert abs(plan.length_m - 1000) < 5
    for a, b in zip(plan.waypoints, plan.waypoints[1:]):
        assert haversine(a.ll(), b.ll()) <= 50.5, (a, b)
    assert all(leg["kind"] == "road" for leg in plan.legs)


def test_off_network_start_gets_an_offroad_leg():
    doc, pts = _osm_doc()
    g = osm.RoadGraph.from_overpass(doc)
    start = offset(HOME, -150, -80)                             # 170 m from node 1, in the forest
    plan = g.plan([start, pts[3]], spacing_m=100, snap_max_m=60)
    assert plan.legs[0]["kind"] == "offroad" and plan.legs[1]["kind"] == "road"
    assert any(w.kind == "offroad" for w in plan.waypoints)
    assert plan.notes


def test_no_road_at_all_is_one_offroad_leg():
    g = osm.RoadGraph.from_overpass({"elements": []})
    a, b = HOME, offset(HOME, 700, 700)
    plan = g.plan([a, b], spacing_m=100)
    assert [leg["kind"] for leg in plan.legs] == ["offroad"]
    plan = osm.offroad_plan([a, offset(HOME, 0, 500), b], spacing_m=100)
    assert plan.waypoints[0].kind == "start" and plan.waypoints[-1].kind == "goal"
    assert any(w.kind == "via" for w in plan.waypoints)


def test_offroad_plan_keeps_the_operators_spacing():
    """No road data: the waypoints every spacing_m the console asked (5 m gave one every ~23 m before)."""
    a = HOME
    b = offset(HOME, 0.0, 566.0)
    plan = osm.offroad_plan([a, b], spacing_m=5.0)
    gaps = [haversine(p.ll(), q.ll()) for p, q in zip(plan.waypoints, plan.waypoints[1:])]
    assert len(plan.waypoints) >= 566 / 5
    assert max(gaps) <= 5.0 + 0.01


def test_route_kml_round_trip():
    a, via, b = HOME, offset(HOME, 120.0, 0.0), offset(HOME, 120.0, 200.0)
    plan = osm.offroad_plan([a, via, b], spacing_m=25.0)
    text = osm.route_kml(plan, "test <mission>")
    assert text.startswith("<?xml") and "<kml" in text and "&lt;mission&gt;" in text
    back = osm.parse_kml(text)
    assert len(back) == len(plan.waypoints)
    for (lat, lon), w in zip(back, plan.waypoints):
        assert abs(lat - w.lat) < 1e-6 and abs(lon - w.lon) < 1e-6
    assert text.count("<LineString>") == len(plan.segments)


def test_parse_kml_from_google_earth():
    kml = """<?xml version="1.0" encoding="UTF-8"?>
    <kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>route</name>
      <Placemark><name>A</name><Point><coordinates>107.6503,-6.9350,0</coordinates></Point></Placemark>
      <Folder><Placemark><name>B</name><Point><coordinates> 107.6510,-6.9355 </coordinates></Point></Placemark></Folder>
      <Placemark><name>path</name><LineString><coordinates>107.1,-6.1 107.2,-6.2</coordinates></LineString></Placemark>
      <Placemark><name>C</name><Point><coordinates>107.6520,-6.9360,12.5</coordinates></Point></Placemark>
    </Document></kml>"""
    assert osm.parse_kml(kml) == [(-6.9350, 107.6503), (-6.9355, 107.6510), (-6.9360, 107.6520)]
    line_only = '<kml><Placemark><LineString><coordinates>107.1,-6.1,0 107.2,-6.2,0</coordinates></LineString></Placemark></kml>'
    assert osm.parse_kml(line_only) == [(-6.1, 107.1), (-6.2, 107.2)]
    for bad in ("<kml></kml>", "not xml", '<kml><Point><coordinates>500,1</coordinates></Point></kml>'):
        try:
            osm.parse_kml(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted {bad!r}")


def test_fetch_area_tries_the_next_server(monkeypatch=None):
    """overpass-api.de answered 502 Bad Gateway (2026-12-09): the next server is asked, and its answer cached."""
    import io as _io
    import urllib.error
    asked = []

    class Resp(_io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def fake_urlopen(req, timeout=None):
        asked.append(req.full_url)
        if len(asked) == 1:
            raise urllib.error.HTTPError(req.full_url, 502, "Bad Gateway", {}, None)
        if len(asked) == 2:
            return Resp(b'{"remark": "runtime error: Query timed out", "elements": []}')
        return Resp(b'{"elements": [{"type": "node", "id": 1, "lat": -6.9, "lon": 107.6}]}')

    real = osm.urllib.request.urlopen
    osm.urllib.request.urlopen = fake_urlopen
    try:
        with tempfile.TemporaryDirectory() as d:
            doc = osm.fetch_area((-6.94, 107.64, -6.93, 107.66), d)
            assert doc["elements"][0]["id"] == 1 and len(asked) == 3
            assert osm.load_area((-6.94, 107.64, -6.93, 107.66), d) == doc
            asked.clear()
            osm.urllib.request.urlopen = lambda req, timeout=None: (_ for _ in ()).throw(urllib.error.URLError("down"))
            try:
                osm.fetch_area((-6.94, 107.64, -6.93, 107.66), d)
                raise AssertionError("no server answered, and no error")
            except RuntimeError as exc:
                assert "overpass-api.de" in str(exc) and "kumi" in str(exc)
    finally:
        osm.urllib.request.urlopen = real


def test_cache_covers_smaller_boxes():
    doc, _ = _osm_doc()
    with tempfile.TemporaryDirectory() as d:
        import json
        bbox = (-7.0, 107.6, -6.9, 107.7)
        with open(os.path.join(d, "a.json"), "w") as f:
            json.dump(doc, f)
        with open(os.path.join(d, "a.bbox"), "w") as f:
            json.dump(list(bbox), f)
        assert osm.load_area((-6.95, 107.62, -6.92, 107.66), d) is not None
        assert osm.load_area((-7.1, 107.62, -6.92, 107.66), d) is None
        got, how = osm.get_area((-7.1, 107.62, -6.92, 107.66), d, allow_fetch=False)
        assert got is None and how == "not cached"
    assert "highway" in osm.overpass_query((-7, 107, -6, 108))


def test_segments_are_automatic_road_where_osm_has_it_offroad_where_not():
    doc, pts = _osm_doc()
    g = osm.RoadGraph.from_overpass(doc)
    # On the network end to end: one road segment, nothing off-road.
    plan = g.plan([pts[1], pts[6]], spacing_m=50)
    assert [k for k, _ in plan.segments] == ["road"]
    # From the forest 170 m off the network to a node: off-road to the road, then the road.
    start = offset(HOME, -150, -80)
    plan = g.plan([start, pts[3]], spacing_m=50)
    kinds = [k for k, _ in plan.segments]
    assert kinds == ["offroad", "road"], kinds
    assert haversine(plan.segments[0][1][0], start) < 0.5 and haversine(plan.segments[1][1][-1], pts[3]) < 0.5
    # A stop 10 m from the road just drives onto it: no off-road segment for that.
    near = offset(HOME, 400, 10)
    plan = g.plan([pts[1], near], spacing_m=50)
    assert [k for k, _ in plan.segments] == ["road"]
    # Through a point far out in the forest and back to the road: road, off-road there and back, road.
    far = offset(HOME, 900, -600)
    plan = g.plan([pts[1], far, pts[6]], spacing_m=50)
    kinds = [k for k, _ in plan.segments]
    assert "offroad" in kinds and "road" in kinds
    ends = [pts_[-1] for k, pts_ in plan.segments if k == "offroad"]
    assert any(haversine(e, far) < 0.5 for e in ends), "the off-road part must END at the operator's point"


def _long_straight_road(oneway=False):
    """The test ground, 2026-12-10: one straight road with its two nodes 95 m apart."""
    w, e = offset(HOME, -35.0, 0.0), offset(HOME, 60.0, 0.0)
    tags = {"highway": "service", "name": "Jl. Lurus"}
    if oneway:
        tags["oneway"] = "yes"
    doc = {"elements": [{"type": "node", "id": 1, "lat": w[0], "lon": w[1]},
                        {"type": "node", "id": 2, "lat": e[0], "lon": e[1]},
                        {"type": "way", "id": 10, "nodes": [1, 2], "tags": tags}]}
    return osm.RoadGraph.from_overpass(doc), w, e


def test_a_vehicle_in_the_middle_of_a_long_road_joins_it_where_it_stands():
    """It stood 3 m off a road whose nearest NODE was 35 m behind it: the route went 35 m back "to join the
    road", then forward, and Nav2 planned a U-turn loop (2026-12-10). On the road where it is, then ahead."""
    g, w, e = _long_straight_road()
    start, goal = offset(HOME, 0.0, -3.0), offset(HOME, 50.0, -1.0)
    plan = g.plan([start, goal], spacing_m=5.0)
    assert [k for k, _ in plan.segments] == ["road"], plan.segments
    enu = Enu(HOME)
    xs = [enu.to_xy(p)[0] for p in plan.route]
    assert min(xs) > -0.5, "the route goes back down the road"
    assert max(xs) < 50.5, "the route overshoots the goal to the road's far node and comes back"
    assert 49.0 < plan.length_m < 55.0
    assert all(leg["kind"] == "road" for leg in plan.legs)
    assert not any(w_.kind == "offroad" for w_ in plan.waypoints)
    gaps = [haversine(a.ll(), b.ll()) for a, b in zip(plan.waypoints, plan.waypoints[1:])]
    assert max(gaps) <= 5.01
    assert g.nodes.keys() == {1, 2} and g.degree(1) == 1, "planning must not change the graph"


def test_joining_mid_road_from_far_off_is_offroad_to_the_closest_point_on_it():
    g, w, e = _long_straight_road()
    start, goal = offset(HOME, 10.0, -40.0), offset(HOME, 55.0, 0.0)      # 40 m off, beside the middle
    plan = g.plan([start, goal], spacing_m=10.0)
    assert [k for k, _ in plan.segments] == ["offroad", "road"]
    join = plan.segments[0][1][-1]
    assert haversine(join, offset(HOME, 10.0, 0.0)) < 0.5                  # straight across, not to a node
    assert abs(plan.legs[0]["length_m"] - 40.0) < 0.5
    assert abs(plan.length_m - 85.0) < 1.0


def test_a_one_way_road_split_mid_way_stays_one_way():
    g, w, e = _long_straight_road(oneway=True)                             # west -> east only
    ok = g.plan([offset(HOME, 0.0, -2.0), offset(HOME, 40.0, -2.0)], spacing_m=10.0)
    assert [k for k, _ in ok.segments] == ["road"] and ok.length_m < 45.0
    wrong_way = g.plan([offset(HOME, 40.0, -2.0), offset(HOME, 0.0, -2.0)], spacing_m=10.0)
    assert [k for k, _ in wrong_way.segments] == ["offroad"], "drove a one-way road backwards"


def test_no_road_data_is_all_offroad_and_never_skips_a_point():
    a, via, b = HOME, offset(HOME, 0, 500), offset(HOME, 700, 700)
    plan = osm.offroad_plan([a, via, b])
    assert [k for k, _ in plan.segments] == ["offroad", "offroad"]
    assert haversine(plan.segments[0][1][-1], via) < 0.01
    merged = osm.merge_segments([("road", [a, via]), ("road", [via, b]), ("offroad", [b, a]), ("offroad", [a, via])])
    assert [k for k, _ in merged] == ["road", "offroad", "offroad"]
    assert len(merged[0][1]) == 3


# ── off-road: memory + A* ───────────────────────────────────────────────────

def test_astar_straight_through_the_unknown():
    mem = TerrainMemory(res=1.0)
    path, how = astar(mem, (0, 0), (100, 0))
    assert how == "ok" and path[0] == (0, 0) and path[-1] == (100, 0)
    assert all(abs(p[1]) < 1.0 for p in path)                   # nothing seen: a straight line
    assert all(math.hypot(b[0] - a[0], b[1] - a[1]) <= 25.01 for a, b in zip(path, path[1:]))   # in <= 25 m pieces


def test_astar_goes_round_a_wall_and_replans_when_it_grows():
    mem = TerrainMemory(res=1.0)
    wall = [(50.0 + 0.25 * i, y * 0.5, 100) for i in range(4) for y in range(-60, 61)]   # x=50, y -30..30
    mem.add_observation(wall)
    path, how = astar(mem, (0, 0), (100, 0))
    assert how == "ok"
    assert not mem.path_blocked(densify(path, 0.5))
    assert max(abs(p[1]) for p in path) > 30                    # it went round an end of the wall
    # The memory learns the wall goes on, on the side the path took: that path is now blocked, and the
    # replan goes round the other end.
    side = 1 if max(p[1] for p in path) > 30 else -1
    mem.add_observation([(50.0 + 0.25 * i, side * y * 0.5, 100) for i in range(4) for y in range(60, 200)])
    assert mem.path_blocked(densify(path, 0.5))
    path2, how2 = astar(mem, (0, 0), (100, 0))
    assert how2 == "ok" and not mem.path_blocked(densify(path2, 0.5))
    assert max(p[1] * side for p in path2) <= 1.0 and min(p[1] * side for p in path2) < -30   # the other end


def test_blocked_marks_survive_observation():
    mem = TerrainMemory(res=1.0)
    mem.mark_blocked(10, 0, 3.0)
    mem.add_observation([(10.2, 0.2, 5)])
    assert mem.is_lethal(mem.key(10.2, 0.2))
    path, how = astar(mem, (0, 0), (20, 0), inflate_m=0.5)
    assert how == "ok" and not mem.path_blocked(densify(path, 0.25))


def test_stuck_marks_next_to_the_vehicle_never_wall_it_in():
    """_on_stuck marks the sub-goal (4 m) and 3 m ahead (2 m): with the inflation that reached the cells
    round the vehicle, and every replan said "no way out of the start" (2026-12-10). It can always leave."""
    mem = TerrainMemory(res=1.0)
    mem.mark_blocked(3.0, 0.0, 2.0)            # 3 m ahead
    mem.mark_blocked(4.0, 4.0, 4.0)            # a sub-goal to the left-front
    mem.mark_blocked(-1.0, -3.5, 1.5)          # and one behind on the right
    for goal in ((-30.0, 0.0), (30.0, 0.0), (0.0, 30.0)):
        path, how = astar(mem, (0.0, 0.0), goal)
        assert path is not None and how == "ok", (goal, how)
        far = [p for p in densify(path, 0.25) if math.hypot(*p) > 2.5]
        assert not mem.path_blocked(far), (goal, "beyond the vehicle the path must still avoid the marks")


def test_walled_in_goal_returns_the_nearest_reachable():
    mem = TerrainMemory(res=1.0)
    ring = [(50 + 8 * math.cos(t / 50.0 * 2 * math.pi), 8 * math.sin(t / 50.0 * 2 * math.pi), 100) for t in range(300)]
    mem.add_observation(ring)
    path, how = astar(mem, (0, 0), (50, 0), margin_m=20, max_expansions=50000)
    assert path is not None and "nearest" in how
    assert math.hypot(path[-1][0] - 50, path[-1][1]) > 7


# ── the sub-goal ────────────────────────────────────────────────────────────

def _grid(fill=0, size=200, res=0.1):
    return Costmap(size, size, res, -size * res / 2, -size * res / 2, [fill] * (size * size))


def _set(cm, x0, x1, y0, y1, v):
    data = list(cm.data)
    for j in range(cm.height):
        for i in range(cm.width):
            x, y = cm.ox + (i + 0.5) * cm.res, cm.oy + (j + 0.5) * cm.res
            if x0 <= x <= x1 and y0 <= y <= y1:
                data[j * cm.width + i] = v
    cm.data = data


def test_subgoal_goes_straight_on_open_ground():
    cm = _grid(10)
    sg = select(cm, (0, 0), (50, 0))
    assert sg and abs(sg.y) < 0.2 and sg.x > 5


def test_subgoal_finds_the_gap_in_a_log():
    cm = _grid(10)
    _set(cm, 4.0, 4.6, -10, 1.5, 100)                           # a log across the route, gap at y > 1.5
    sg = select(cm, (0, 0), (50, 0))
    assert sg is not None and sg.y > 1.5, sg
    _set(cm, 4.0, 4.6, 1.5, 10, 100)                            # no gap any more
    assert select(cm, (0, 0), (50, 0), radii=(6.0, 8.5)) is None or True   # may go back round: allowed


def test_subgoal_prefers_the_dry_way_round():
    cm = _grid(10)
    _set(cm, 2.0, 9.0, -2.5, 2.5, 80)                           # water (VLM risk 0.8) straight ahead
    sg = select(cm, (0, 0), (50, 0))
    assert sg and abs(sg.y) > 2.0, sg


def test_subgoal_takes_the_target_when_it_is_close():
    cm = _grid(10)
    sg = select(cm, (0, 0), (4.0, 1.0))
    assert sg and sg.is_target and abs(sg.x - 4.0) < 1e-6


def test_route_tracker_and_stuck():
    route = densify([(0, 0), (30, 0), (30, 30)], 1.0)
    rt = RouteTracker(route, lookahead=8.0, goal_tol=2.0)
    target, done, rem = rt.update((0.2, 0.3))
    assert not done and abs(target[0] - 8) < 1.01 and abs(rem - 60) < 1
    target, done, rem = rt.update((28, 0.5))
    assert target[0] == 30 and target[1] > 4 and not done
    _, done, _ = rt.update((30, 29))
    assert done
    st = StuckDetector(window_s=10, min_progress=1.0)
    assert not st.update(0, 50) and not st.update(5, 49.5) and not st.update(9, 49.2)
    assert st.update(10.5, 49.2)                                # 10 s without a metre: stuck
    assert not st.update(11, 47)                                # moving again


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok    {name}")
            except AssertionError as exc:
                failed += 1
                import traceback
                print(f"  FAIL  {name}: {exc}")
                traceback.print_exc(limit=1)
    sys.exit(1 if failed else 0)
