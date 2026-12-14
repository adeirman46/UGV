#!/usr/bin/env python3
"""Download the roads of an area from OpenStreetMap for offline routing (needs internet once).

    osm_fetch.py --center -6.935 107.650 --radius-km 5
    osm_fetch.py --bbox -6.98 107.60 -6.90 107.70          # south west north east

Cached where --cache says (mission.sh passes outputs/osm, which the mission node reads). Only a
bounding box goes to the Overpass API; nothing about the vehicle does.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugv_mission import osm  # noqa: E402
from ugv_mission.geo import offset  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--center", nargs=2, type=float, metavar=("LAT", "LON"))
    ap.add_argument("--radius-km", type=float, default=3.0)
    ap.add_argument("--bbox", nargs=4, type=float, metavar=("S", "W", "N", "E"))
    ap.add_argument("--cache", default=osm.CACHE_DIR)
    a = ap.parse_args()
    if a.bbox:
        bbox = tuple(a.bbox)
    elif a.center:
        r = a.radius_km * 1000.0
        bbox = osm.bbox_around([offset(tuple(a.center), -r, -r), offset(tuple(a.center), r, r)], 0.0)
    else:
        ap.error("give --center or --bbox")
    print(f"fetching roads in {bbox[0]:.4f},{bbox[1]:.4f} .. {bbox[2]:.4f},{bbox[3]:.4f} ...")
    doc = osm.fetch_area(bbox, a.cache)
    g = osm.RoadGraph.from_overpass(doc)
    ways = sum(1 for e in doc.get("elements", []) if e.get("type") == "way")
    print(f"cached in {a.cache}: {ways} ways, {len(g.nodes)} drivable nodes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
