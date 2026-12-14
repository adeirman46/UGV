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
import re
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from xml.sax.saxutils import escape
from typing import Dict, List, Optional, Sequence, Tuple

from ugv_mission.geo import Enu, LatLon, bearing_deg, densify_ll, haversine

# The public Overpass servers, tried in this order: a busy one answers 429 / 502 / 503 / 504 (overpass-api.de
# gave 502 Bad Gateway on 2026-12-09, and the whole route went off-road), or 200 with a "remark" about a timeout.
# 2026-12-13: overpass-api.de "permanently banned" the 4G's shared (CGNAT) address, kumi and private.coffee had
# lost their database, mail.ru timed out; overpass.openstreetmap.fr answered (the whole planet, not only France).
OVERPASS_URLS = (
    "https://overpass-api.de/api/interpreter",
    "https://overpass.openstreetmap.fr/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
)
OVERPASS_URL = OVERPASS_URLS[0]
# When no Overpass server answers: the OpenStreetMap API itself (map.json: everything in a box, the same JSON
# elements as Overpass). For a small box only (0.25 deg², 50 000 nodes): a bigger area goes in tiles. The
# result is cached like an Overpass answer, so it is asked once per area.
OSM_API_MAP = "https://api.openstreetmap.org/api/0.6/map.json"
OSM_API_TILE_DEG = 0.02          # ~2.2 km: a city tile stays under the node limit (a 600 m box: ~1 000 nodes)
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


# Joining a road the stop is near (join_m): merge this far along it, x the distance off it, at least MERGE_MIN_M.
MERGE_PER_M = 2.5
MERGE_MIN_M = 8.0


def _along(pts: Sequence[LatLon], cum: Sequence[float], s: float) -> LatLon:
    """The point s metres along the polyline pts (cum: its cumulative lengths)."""
    for j in range(len(pts) - 1):
        if cum[j + 1] >= s:
            f = 0.0 if cum[j + 1] == cum[j] else (s - cum[j]) / (cum[j + 1] - cum[j])
            return (pts[j][0] + f * (pts[j + 1][0] - pts[j][0]), pts[j][1] + f * (pts[j + 1][1] - pts[j][1]))
    return pts[-1]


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


def fetch_area(bbox, cache_dir: str = CACHE_DIR, url: Optional[str] = None, timeout_s: float = 45.0) -> dict:
    """Download every highway in bbox from Overpass, cache it, return it. Needs internet. Each server in
    OVERPASS_URLS in turn (or only `url`) until one answers; RuntimeError naming what each said if none does."""
    data = urllib.parse.urlencode({"data": overpass_query(bbox)}).encode()
    errors, doc = [], None
    for u in ([url] if url else OVERPASS_URLS):
        host = urllib.parse.urlsplit(u).hostname
        try:
            req = urllib.request.Request(u, data=data, headers={"User-Agent": "ugv-mission/1.0"})
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                body = resp.read().decode("utf-8", "replace")
            try:
                doc = json.loads(body)
            except ValueError:
                # A broken server answers 200 with an HTML page: "Error: runtime error: open64: ... osm3s_osm_base"
                # (overpass.kumi.systems and overpass.private.coffee on 2026-12-09).
                said = re.search(r"Error\s*:\s*([^<]+)", body)
                raise ValueError(f"error page: {said.group(1).strip()[:90]}" if said else
                                 f"not JSON ({len(body)} bytes)") from None
            remark = str(doc.get("remark", "")) if isinstance(doc, dict) else "not JSON"
            if isinstance(doc, dict) and doc.get("error"):      # {"error": "Your queries are permanently banned ..."}
                raise ValueError(f"refused: {str(doc['error'])[:80]}")
            if not isinstance(doc, dict) or "elements" not in doc or "error" in remark.lower():
                raise ValueError(f"no data ({remark[:80] or 'no elements'})")
            break
        except (urllib.error.URLError, OSError, ValueError) as exc:    # HTTPError is a URLError
            errors.append(f"{host}: {getattr(exc, 'reason', None) or exc}")
            doc = None
    if doc is None and not url:
        try:
            doc = fetch_osm_api(bbox, timeout_s=timeout_s)
        except (urllib.error.URLError, OSError, ValueError, RuntimeError) as exc:
            errors.append(f"api.openstreetmap.org: {getattr(exc, 'reason', None) or exc}")
    if doc is None:
        raise RuntimeError("; ".join(errors))
    _save(bbox, doc, cache_dir)
    return doc


def _tiles(bbox, step: float):
    s, w, n, e = bbox
    lat = s
    while lat < n:
        lon = w
        while lon < e:
            yield (lat, lon, min(n, lat + step), min(e, lon + step))
            lon += step
        lat += step


def roads_only(elements) -> dict:
    """The highway ways and the nodes they use (map.json also has every building, shop, tree ...)."""
    ways = {el["id"]: el for el in elements if el.get("type") == "way" and "highway" in el.get("tags", {})}
    used = {nid for w in ways.values() for nid in w.get("nodes", [])}
    nodes = {el["id"]: el for el in elements if el.get("type") == "node" and el["id"] in used}
    return {"version": 0.6, "generator": "ugv-mission from " + OSM_API_MAP,
            "elements": list(nodes.values()) + list(ways.values())}


def fetch_osm_api(bbox, timeout_s: float = 45.0, tile_deg: float = OSM_API_TILE_DEG, depth: int = 0) -> dict:
    """Every highway in bbox from the OpenStreetMap API (map.json), tile by tile; a tile the API refuses as too
    big (HTTP 400: too many nodes) is split in four. The same document as an Overpass answer."""
    elements: Dict[Tuple[str, int], dict] = {}
    for t in _tiles(bbox, tile_deg):
        s, w, n, e = t
        u = f"{OSM_API_MAP}?bbox={w:.6f},{s:.6f},{e:.6f},{n:.6f}"
        try:
            req = urllib.request.Request(u, headers={"User-Agent": "ugv-mission/1.0", "Accept": "application/json"})
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                part = json.loads(resp.read().decode("utf-8", "replace"))
        except urllib.error.HTTPError as exc:
            if exc.code == 400 and depth < 3:
                part = fetch_osm_api(t, timeout_s, tile_deg=max(n - s, e - w) / 2.0, depth=depth + 1)
            else:
                raise
        except ValueError:
            raise ValueError("not JSON") from None
        for el in part.get("elements", []):
            elements[(el.get("type"), el.get("id"))] = el
    return roads_only(elements.values())


def _save(bbox, doc: dict, cache_dir: str) -> None:
    os.makedirs(cache_dir, exist_ok=True)
    key = _cache_key(bbox)
    with open(os.path.join(cache_dir, key + ".json"), "w") as f:
        json.dump(doc, f)
    with open(os.path.join(cache_dir, key + ".bbox"), "w") as f:
        json.dump(list(bbox), f)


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

    def nearest_on_road(self, p: LatLon) -> Tuple[Optional[Tuple[int, int]], float, float, Optional[LatLon]]:
        """The closest point ON a road, anywhere along a segment, not only at a node. A straight road has its
        nodes far apart (90 m on the test ground): snapping to the nearest node sent a vehicle standing in the
        middle of the road 35 m back down it to "join the road", then forward again (2026-12-10).
        Returns ((a, b) the segment, metres from p, t 0..1 along a -> b, the point)."""
        enu = Enu(p)
        xy: Dict[int, Tuple[float, float]] = {}
        best: Tuple[Optional[Tuple[int, int]], float, float, Tuple[float, float]] = (None, math.inf, 0.0, (0.0, 0.0))
        for a, out in self.adj.items():
            for b, _d, _c, _hw in out:          # a two-way segment is looked at from both ends: same answer
                for n in (a, b):
                    if n not in xy:
                        xy[n] = enu.to_xy(self.nodes[n])
                (ax, ay), (bx, by) = xy[a], xy[b]
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 < 1e-9 else min(1.0, max(0.0, -(ax * dx + ay * dy) / L2))
                qx, qy = ax + t * dx, ay + t * dy
                dist = math.hypot(qx, qy)
                if dist < best[1]:
                    best = ((a, b), dist, t, (qx, qy))
        if best[0] is None:
            return None, math.inf, 0.0, None
        return best[0], best[1], best[2], enu.to_ll(best[3])

    def _copy(self) -> "RoadGraph":
        g = RoadGraph()
        g.nodes = dict(self.nodes)
        g.adj = {k: list(v) for k, v in self.adj.items()}
        g.names = dict(self.names)
        g.nbrs = {k: set(v) for k, v in self.nbrs.items()}
        return g

    def _attach(self, p: LatLon, vid: int) -> Tuple[Optional[int], float]:
        """Put p onto the road network where it is closest to it: at a node if that point is within 1 m of one,
        else at a new node `vid` that splits the segment there (keeping its one-way-ness, cost and name).
        Returns (the node, metres from p). Changes the graph: call it on a _copy()."""
        edge, dist, _t, foot = self.nearest_on_road(p)
        if edge is None:
            return None, math.inf
        a, b = edge
        for n in (a, b):
            if haversine(foot, self.nodes[n]) < 1.0:
                return n, haversine(p, self.nodes[n])
        self.nodes[vid] = foot
        self.adj[vid] = []
        for u, w in ((a, b), (b, a)):
            out = [e for e in self.adj.get(u, []) if e[0] == w]
            if not out:
                continue                                    # one-way: no u -> w
            _, d, c, hw = out[0]
            per_m = c / d if d > 0 else 1.0
            du, dw = haversine(self.nodes[u], foot), haversine(foot, self.nodes[w])
            self.adj[u] = [e for e in self.adj[u] if e[0] != w] + [(vid, du, du * per_m, hw)]
            self.adj[vid].append((w, dw, dw * per_m, hw))
        name = self.names.get((a, b), "")
        if name:
            for k in ((a, vid), (vid, a), (vid, b), (b, vid)):
                self.names[k] = name
        for u, w in ((a, b), (b, a)):
            self.nbrs.setdefault(u, set()).discard(w)
            self.nbrs[u].add(vid)
        self.nbrs[vid] = {a, b}
        return vid, dist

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
        an off-road segment to the nearest point on a road (anywhere along it, not only at a node); a pair of
        stops with no sensible road between them is one off-road segment."""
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
        g = self._copy()                    # the stops' points on the road go into a copy: two temporary nodes
        na, da = g._attach(a, -1)
        nb, db = g._attach(b, -2)
        path = g.astar(na, nb) if na is not None and nb is not None else None
        road_len = sum(haversine(g.nodes[x], g.nodes[y]) for x, y in zip(path, path[1:])) if path else 0.0
        direct = haversine(a, b)
        # No connection, or the road is absurd next to going straight (and both ends are far from it).
        if path is None or len(path) < 2 or (da > snap_max_m and db > snap_max_m and road_len + da + db > 3.0 * direct):
            plan.legs.append({"kind": "offroad", "length_m": round(direct, 1),
                              "why": "no road connects them" if path is None or len(path) < 2
                              else "the road goes the long way"})
            plan.segments.append(("offroad", [a, b]))
            return []
        # Near a road (within join_m) the vehicle is ON it as far as anyone can tell: an OSM line is a road's
        # centre drawn by hand, the GPS is a metre or two off. Routed to the foot of the perpendicular, the route
        # began with a sideways jog to that line; the point 8 m ahead lay to the side, the vehicle turned on the
        # spot to face it, and so off the road it was on (2026-12-10). It merges instead: from the vehicle to the
        # road MERGE_PER_M x its distance further along (at least MERGE_MIN_M), and leaves it the same way.
        nodes_ll = [g.nodes[n] for n in path]
        cum = [0.0]
        for p_, q_ in zip(nodes_ll, nodes_ll[1:]):
            cum.append(cum[-1] + haversine(p_, q_))
        total = cum[-1]
        s0 = 0.0 if (da > join_m or da <= 0.5) else min(max(MERGE_MIN_M, MERGE_PER_M * da), total / 2)
        s1 = total if (db > join_m or db <= 0.5) else max(s0, total - min(max(MERGE_MIN_M, MERGE_PER_M * db), total / 2))
        keep = [i for i in range(len(path))
                if (s0 < cum[i] < s1) or (i == 0 and s0 == 0.0) or (i == len(path) - 1 and s1 == total)]
        p0 = _along(nodes_ll, cum, s0) if s0 > 0.0 else None
        p1 = _along(nodes_ll, cum, s1) if s1 < total else None
        road_pts = ([p0] if p0 else []) + [nodes_ll[i] for i in keep] + ([p1] if p1 else [])
        if not road_pts:
            road_pts = [nodes_ll[0]]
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
        # Within join_m it just drives onto the road (part of the road segment above); further, off-road to it.
        if da > join_m:
            plan.legs.append({"kind": "offroad", "length_m": round(da, 1), "why": "start is off the road"})
            if da > snap_max_m:
                plan.notes.append(f"start is {da:.0f} m from the nearest road: off-road to it")
        plan.legs.append({"kind": "road", "length_m": round(road_len + (da if da <= join_m else 0.0)
                                                            + (db if db <= join_m else 0.0), 1)})
        if p0:
            out.append((p0, "road", ""))
        for i in keep:
            n = path[i]
            kind, note = "road", ""
            if 0 < i < len(path) - 1:
                if g.degree(n) >= 3:
                    kind = "junction"
                else:
                    h1 = bearing_deg(g.nodes[path[i - 1]], g.nodes[n])
                    h2 = bearing_deg(g.nodes[n], g.nodes[path[i + 1]])
                    if abs((h2 - h1 + 180) % 360 - 180) >= turn_deg:
                        kind = "turn"
            if i == 0 and da > join_m:
                kind, note = "offroad", "joins the road"
            if i == len(path) - 1 and db > join_m:
                kind, note = "offroad", "leaves the road"
            name = g.names.get((n, path[i + 1])) if i + 1 < len(path) else ""
            out.append((g.nodes[n], kind, note or (name or "")))
        if p1:
            out.append((p1, "road", ""))
        if db > join_m:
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


# ── KML ─────────────────────────────────────────────────────────────────────
# The route as KML for whatever else drives from waypoints (and to look at in Google Earth), and the points of a
# KML file (Google Earth, Google My Maps, a GCS) as a mission's stops. KML coordinates are lon,lat[,alt].

_KML_COLORS = {"road": "ffffa34d", "offroad": "ff47b5ff"}      # aabbggrr: the console's blue and amber


def route_kml(plan: Plan, title: str = "UGV mission") -> str:
    """The plan as a KML document: Waypoints (in driving order, named WP1.., described by their kind: start,
    via, goal, junction, turn, spacing, offroad) and the Route (one line per road / off-road stretch). The only
    Points are the waypoints, so reading it back (parse_kml) gives them in order."""
    def coords(pts) -> str:
        return " ".join(f"{lon:.7f},{lat:.7f},0" for lat, lon in pts)

    road = sum(leg.get("length_m", 0.0) for leg in plan.legs if leg.get("kind") == "road")
    off = sum(leg.get("length_m", 0.0) for leg in plan.legs if leg.get("kind") == "offroad")
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<kml xmlns="http://www.opengis.net/kml/2.2">', "<Document>",
           f"<name>{escape(title)}</name>",
           f"<description>{plan.length_m / 1000:.2f} km ({road / 1000:.2f} on roads, {off / 1000:.2f} off-road), "
           f"{len(plan.waypoints)} waypoints</description>",
           '<Style id="wp"><IconStyle><scale>0.7</scale><Icon><href>'
           "http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle></Style>",
           ]
    for kind, color in _KML_COLORS.items():
        out.append(f'<Style id="{kind}"><LineStyle><color>{color}</color><width>4</width></LineStyle></Style>')
    out.append("<Folder><name>Waypoints</name>")
    for i, w in enumerate(plan.waypoints, 1):
        out.append(f"<Placemark><name>WP{i}</name><description>{escape(w.kind)}{(': ' + escape(w.note)) if w.note else ''}"
                   f'</description><styleUrl>#wp</styleUrl><Point><coordinates>{coords([w.ll()])}</coordinates>'
                   "</Point></Placemark>")
    out.append("</Folder>")
    out.append("<Folder><name>Route</name>")
    for i, (kind, pts) in enumerate(plan.segments or [("road", plan.route)], 1):
        if len(pts) >= 2:
            out.append(f"<Placemark><name>{i}: {kind}</name><styleUrl>#{kind if kind in _KML_COLORS else 'road'}"
                       f"</styleUrl><LineString><tessellate>1</tessellate><coordinates>{coords(pts)}</coordinates>"
                       "</LineString></Placemark>")
    out += ["</Folder>", "</Document>", "</kml>", ""]
    return "\n".join(out)


def parse_kml(text: str) -> List[LatLon]:
    """A KML document's points as (lat, lon), in document order: every Placemark Point; if it has none, the
    first LineString's vertices (a path drawn as one line). Any namespace. ValueError if there are none."""
    try:
        root = ET.fromstring(text.encode("utf-8") if isinstance(text, str) else text)
    except ET.ParseError as exc:
        raise ValueError(f"not KML: {exc}") from None

    def local(el) -> str:
        return el.tag.rsplit("}", 1)[-1]

    def parse(coord_text: str) -> List[LatLon]:
        pts = []
        for tup in (coord_text or "").split():
            f = tup.split(",")
            if len(f) >= 2:
                lon, lat = float(f[0]), float(f[1])
                if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                    raise ValueError(f"not a coordinate: {tup}")
                pts.append((lat, lon))
        return pts

    points, line = [], []
    for el in root.iter():
        if local(el) == "Point":
            for c in el.iter():
                if local(c) == "coordinates":
                    points += parse(c.text)[:1]
        elif local(el) == "LineString" and not line:
            for c in el.iter():
                if local(c) == "coordinates":
                    line = parse(c.text)
    pts = points or line
    if not pts:
        raise ValueError("no points in the KML (Placemark Points, or a LineString)")
    return pts
