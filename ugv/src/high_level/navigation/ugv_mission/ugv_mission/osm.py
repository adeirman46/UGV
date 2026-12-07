"""Road routing on OpenStreetMap, offline once the area is fetched. Pure Python, stdlib only.

    graph = RoadGraph.from_overpass(load_area(bbox, cache_dir))        # or fetch_area() with internet
    plan = graph.plan([start, via..., goal], spacing_m=10)
    plan.route        dense polyline, lat/lon
    plan.waypoints    every junction and turn on the way, plus one every spacing_m

Why OSM and not QGroundControl's waypoints: OSM knows where the roads, tracks
and paths are, so a route follows them and its waypoints land on the junctions
and bends where the vehicle has to choose — not on a straight line across a
ravine.

It is AUTOMATIC per stretch, nothing to choose: every stretch between the
operator's points that OSM can route is a "road" segment; whatever it cannot
(a point off the network, no road between two points, no data at all) is an
"offroad" segment, which the mission node drives with its own planner
(grid_planner.py). Plan.segments lists them in order.

The data: the Overpass API, every `highway=*` way in a bounding box, cached as
JSON under ~/.cache/ugv/osm so a fetched area works with no signal at all.
Fetch before you go: ./scripts/run/operate/mission.sh --fetch-osm ...
"""

from __future__ import annotations

import hashlib
import heapq
import json
import math
import os
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from ugv_mission.geo import Enu, LatLon, bearing_deg, densify_ll, haversine

OVERPASS_URL = "https://overpass-api.de/api/interpreter"
CACHE_DIR = os.path.expanduser("~/.cache/ugv/osm")

# Cost per metre by road type, for a tracked vehicle: tracks and small roads are
# what it is for; big roads are allowed but avoided (traffic, and they rarely go
# into the forest anyway). Not listed = not used (steps, motorways).
HIGHWAY_COST = {
    "track": 1.0, "unclassified": 1.0, "service": 1.1, "residential": 1.1, "living_street": 1.2,
    "tertiary": 1.2, "tertiary_link": 1.2, "secondary": 1.4, "secondary_link": 1.4,
    "primary": 1.8, "primary_link": 1.8, "trunk": 3.0, "trunk_link": 3.0,
    "road": 1.2, "path": 1.3, "bridleway": 1.3, "cycleway": 1.5, "footway": 1.6, "pedestrian": 1.6,
}


@dataclass
class Waypoint:
    lat: float
    lon: float
    kind: str            # start | goal | via | junction | turn | spacing | offroad
    note: str = ""

    def ll(self) -> LatLon:
        return (self.lat, self.lon)

    def to_dict(self) -> dict:
        return {"lat": round(self.lat, 7), "lon": round(self.lon, 7), "kind": self.kind, "note": self.note}


@dataclass
class Plan:
    route: List[LatLon] = field(default_factory=list)       # dense polyline
    waypoints: List[Waypoint] = field(default_factory=list)
    legs: List[dict] = field(default_factory=list)          # {"kind": "road"|"offroad", "length_m", "why"}
    segments: List[Tuple[str, List[LatLon]]] = field(default_factory=list)   # ("road"|"offroad", polyline), in order
    length_m: float = 0.0
    notes: List[str] = field(default_factory=list)


# ── fetching ────────────────────────────────────────────────────────────────

def bbox_around(points: Sequence[LatLon], margin_m: float = 500.0) -> Tuple[float, float, float, float]:
    """(south, west, north, east) covering the points plus a margin."""
    lats = [p[0] for p in points]
    lons = [p[1] for p in points]
    dlat = math.degrees(margin_m / 6371008.8)
    dlon = dlat / max(0.1, math.cos(math.radians(sum(lats) / len(lats))))
    return (min(lats) - dlat, min(lons) - dlon, max(lats) + dlat, max(lons) + dlon)


def overpass_query(bbox) -> str:
    s, w, n, e = bbox
    return (f'[out:json][timeout:90];way["highway"]({s:.6f},{w:.6f},{n:.6f},{e:.6f});'
            "(._;>;);out body qt;")


def _cache_key(bbox) -> str:
    return hashlib.sha1(("%.4f,%.4f,%.4f,%.4f" % tuple(bbox)).encode()).hexdigest()[:16]


def _covers(outer, inner) -> bool:
    return outer[0] <= inner[0] and outer[1] <= inner[1] and outer[2] >= inner[2] and outer[3] >= inner[3]


def load_area(bbox, cache_dir: str = CACHE_DIR) -> Optional[dict]:
    """A cached area that covers bbox, or None."""
    if not os.path.isdir(cache_dir):
        return None
    for name in sorted(os.listdir(cache_dir)):
        if not name.endswith(".json"):
            continue
        meta_path = os.path.join(cache_dir, name[:-5] + ".bbox")
        try:
            with open(meta_path) as f:
                cached = tuple(json.load(f))
            if _covers(cached, bbox):
                with open(os.path.join(cache_dir, name)) as f:
                    return json.load(f)
        except (OSError, ValueError):
            continue
    return None


def fetch_area(bbox, cache_dir: str = CACHE_DIR, url: str = OVERPASS_URL, timeout_s: float = 120.0) -> dict:
    """Download every highway in bbox from Overpass, cache it, return it. Needs internet."""
    data = urllib.parse.urlencode({"data": overpass_query(bbox)}).encode()
    req = urllib.request.Request(url, data=data, headers={"User-Agent": "ugv-mission/1.0"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        doc = json.loads(resp.read().decode("utf-8"))
    os.makedirs(cache_dir, exist_ok=True)
    key = _cache_key(bbox)
    with open(os.path.join(cache_dir, key + ".json"), "w") as f:
        json.dump(doc, f)
    with open(os.path.join(cache_dir, key + ".bbox"), "w") as f:
        json.dump(list(bbox), f)
    return doc


def get_area(bbox, cache_dir: str = CACHE_DIR, allow_fetch: bool = True) -> Tuple[Optional[dict], str]:
    doc = load_area(bbox, cache_dir)
    if doc is not None:
        return doc, "cache"
    if not allow_fetch:
        return None, "not cached"
    try:
        return fetch_area(bbox, cache_dir), "overpass"
    except Exception as exc:  # noqa: BLE001 — no signal is the normal case in the field
        return None, f"no OSM data: {exc}"


# ── the graph ───────────────────────────────────────────────────────────────

class RoadGraph:
    def __init__(self):
        self.nodes: Dict[int, LatLon] = {}
        self.adj: Dict[int, List[Tuple[int, float, float, str]]] = {}   # node -> [(other, metres, cost, highway)]
        self.names: Dict[Tuple[int, int], str] = {}
        self.nbrs: Dict[int, set] = {}     # undirected, for counting the roads that meet at a node

    @staticmethod
    def from_overpass(doc: dict, costs: Dict[str, float] = None) -> "RoadGraph":
        costs = costs or HIGHWAY_COST
        g = RoadGraph()
        coords = {el["id"]: (el["lat"], el["lon"]) for el in doc.get("elements", []) if el.get("type") == "node"}
        for el in doc.get("elements", []):
            if el.get("type") != "way":
                continue
            tags = el.get("tags", {})
            hw = tags.get("highway", "")
            if hw not in costs or tags.get("access") in ("private", "no"):
                continue
            k = costs[hw]
            name = tags.get("name", tags.get("ref", ""))
            nds = [n for n in el.get("nodes", []) if n in coords]
            oneway = tags.get("oneway") in ("yes", "1", "true") and hw not in ("track", "path")
            for a, b in zip(nds, nds[1:]):
                d = haversine(coords[a], coords[b])
                g.nodes[a], g.nodes[b] = coords[a], coords[b]
                g.adj.setdefault(a, []).append((b, d, d * k, hw))
                g.adj.setdefault(b, [])
                g.nbrs.setdefault(a, set()).add(b)
                g.nbrs.setdefault(b, set()).add(a)
                if not oneway:
                    g.adj[b].append((a, d, d * k, hw))
                if name:
                    g.names[(a, b)] = g.names[(b, a)] = name
        return g

    def degree(self, n: int) -> int:
        """How many road segments meet here: 3 or more is a junction."""
        return len(self.nbrs.get(n, ()))

    def nearest(self, p: LatLon) -> Tuple[Optional[int], float]:
        best, best_d = None, float("inf")
        for n, q in self.nodes.items():
            d = haversine(p, q)
            if d < best_d:
                best, best_d = n, d
        return best, best_d

    def astar(self, a: int, b: int) -> Optional[List[int]]:
        goal = self.nodes[b]
        best_k = min(HIGHWAY_COST.values())
        open_ = [(0.0, 0.0, a)]
        came: Dict[int, int] = {}
        g = {a: 0.0}
        while open_:
            _, cost, n = heapq.heappop(open_)
            if n == b:
                path = [n]
                while n in came:
                    n = came[n]
                    path.append(n)
                return path[::-1]
            if cost > g.get(n, float("inf")):
                continue
            for m, _d, c, _hw in self.adj.get(n, []):
                nc = cost + c
                if nc < g.get(m, float("inf")):
                    g[m], came[m] = nc, n
                    heapq.heappush(open_, (nc + best_k * haversine(self.nodes[m], goal), nc, m))
        return None

    # ── planning ────────────────────────────────────────────────────────────

    def plan(self, stops: Sequence[LatLon], spacing_m: float = 10.0, snap_max_m: float = 60.0,
             turn_deg: float = 30.0, join_m: float = 15.0) -> Plan:
        """Through every stop in order. A stop within join_m of a road just drives onto it; further away it gets
        an off-road segment to the nearest road node; a pair of stops with no sensible road between them is one
        off-road segment."""
        plan = Plan()
        pts: List[Tuple[LatLon, str, str]] = []          # (point, kind, note) along the route, in order
        for i, (s0, s1) in enumerate(zip(stops, stops[1:])):
            leg_pts = self._leg(s0, s1, snap_max_m, turn_deg, join_m, plan)
            if i == 0:
                pts.append((s0, "start", ""))
            pts.extend(leg_pts)
            pts.append((s1, "goal" if i == len(stops) - 2 else "via", ""))
        plan.route = densify_ll([p for p, _, _ in pts], 2.0)
        plan.length_m = sum(haversine(a, b) for a, b in zip(plan.route, plan.route[1:]))
        plan.waypoints = self._waypoints(pts, spacing_m, turn_deg)
        plan.segments = merge_segments(plan.segments)
        return plan

    def _leg(self, a: LatLon, b: LatLon, snap_max_m: float, turn_deg: float, join_m: float, plan: Plan):
        if not self.nodes:
            plan.legs.append({"kind": "offroad", "length_m": round(haversine(a, b), 1), "why": "no roads in the area"})
            return []
        na, da = self.nearest(a)
        nb, db = self.nearest(b)
        path = self.astar(na, nb) if na is not None and nb is not None else None
        road_len = sum(haversine(self.nodes[x], self.nodes[y]) for x, y in zip(path, path[1:])) if path else 0.0
        direct = haversine(a, b)
        # No connection, or the road is absurd next to going straight (and both ends are far from it).
        if path is None or len(path) < 2 or (da > snap_max_m and db > snap_max_m and road_len + da + db > 3.0 * direct):
            plan.legs.append({"kind": "offroad", "length_m": round(direct, 1),
                              "why": "no road connects them" if path is None or len(path) < 2
                              else "the road goes the long way"})
            plan.segments.append(("offroad", [a, b]))
            return []
        road_pts = [self.nodes[n] for n in path]
        if da > join_m:
            plan.segments.append(("offroad", [a, road_pts[0]]))
        else:
            road_pts = [a] + road_pts
        if db > join_m:
            plan.segments.append(("road", road_pts))
            plan.segments.append(("offroad", [road_pts[-1], b]))
        else:
            plan.segments.append(("road", road_pts + [b]))
        out = []
        if da > 1.0:
            plan.legs.append({"kind": "offroad", "length_m": round(da, 1), "why": "start is off the road"})
            if da > snap_max_m:
                plan.notes.append(f"start is {da:.0f} m from the nearest road: off-road to it")
        plan.legs.append({"kind": "road", "length_m": round(road_len, 1)})
        for i, n in enumerate(path):
            kind, note = "road", ""
            if 0 < i < len(path) - 1:
                if self.degree(n) >= 3:
                    kind = "junction"
                else:
                    h1 = bearing_deg(self.nodes[path[i - 1]], self.nodes[n])
                    h2 = bearing_deg(self.nodes[n], self.nodes[path[i + 1]])
                    if abs((h2 - h1 + 180) % 360 - 180) >= turn_deg:
                        kind = "turn"
            if i == 0 and da > 1.0:
                kind, note = "offroad", "joins the road"
            if i == len(path) - 1 and db > 1.0:
                kind, note = "offroad", "leaves the road"
            name = self.names.get((n, path[i + 1])) if i + 1 < len(path) else ""
            out.append((self.nodes[n], kind, note or (name or "")))
        if db > 1.0:
            plan.legs.append({"kind": "offroad", "length_m": round(db, 1), "why": "goal is off the road"})
        return out

    @staticmethod
    def _waypoints(pts, spacing_m: float, turn_deg: float) -> List[Waypoint]:
        """Keep start / goal / via / junctions / turns / off-road joins, and add one every spacing_m between."""
        wps: List[Waypoint] = []
        since = 0.0          # metres from the last waypoint to `prev`
        prev = None
        for p, kind, note in pts:
            if prev is not None:
                d = haversine(prev, p)
                if spacing_m > 0 and d > 0:
                    enu = Enu(prev)
                    x, y = enu.to_xy(p)
                    s = spacing_m - since          # where in this segment the next one falls
                    while s < d - 0.5:             # (not right on top of the segment's end)
                        q = enu.to_ll((x * s / d, y * s / d))
                        wps.append(Waypoint(q[0], q[1], "spacing"))
                        s += spacing_m
                    since = d - (s - spacing_m)
                else:
                    since += d
            if kind != "road":
                if not wps or haversine(wps[-1].ll(), p) > 0.5:
                    wps.append(Waypoint(p[0], p[1], kind, note))
                    since = 0.0
            prev = p
        return wps


def merge_segments(segs):
    """Join a road segment into the next road segment (they meet at a via point on the road). Off-road
    segments are never joined: the off-road planner aims at a segment's END, so joining two would skip the
    operator's point between them."""
    out = []
    for kind, pts in segs:
        if out and kind == "road" and out[-1][0] == "road" and haversine(out[-1][1][-1], pts[0]) < 1.0:
            out[-1] = (kind, out[-1][1] + list(pts[1:]))
        else:
            out.append((kind, list(pts)))
    return out


def offroad_plan(stops: Sequence[LatLon], spacing_m: float = 25.0) -> Plan:
    """No roads: straight lines through the stops, as a preview. The mission node replaces each leg, as it
    drives, by its own planner over what the LiDAR has seen (grid_planner.py)."""
    plan = Plan()
    plan.segments = [("offroad", [a, b]) for a, b in zip(stops, stops[1:])]
    plan.route = densify_ll(list(stops), 2.0)
    plan.length_m = sum(haversine(a, b) for a, b in zip(stops, stops[1:]))
    plan.legs = [{"kind": "offroad", "length_m": round(haversine(a, b), 1)} for a, b in zip(stops, stops[1:])]
    pts = [(stops[0], "start", "")] + [(s, "via", "") for s in stops[1:-1]] + [(stops[-1], "goal", "")]
    plan.waypoints = RoadGraph._waypoints(pts, spacing_m, 0.0)
    return plan
