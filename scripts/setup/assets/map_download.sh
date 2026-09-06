#!/usr/bin/env bash
# Download map tiles for offline use.
#
#   ./scripts/setup/assets/map_download.sh "Bandung"
#   ./scripts/setup/assets/map_download.sh "Jawa Barat" --zoom 10-15
#   ./scripts/setup/assets/map_download.sh "Cimahi" --layer satellite
#   ./scripts/setup/assets/map_download.sh --bbox -6.99,107.55,-6.87,107.72 --zoom 12-17
#
# Names are resolved by Nominatim, which returns the place's bounding box; every
# tile inside it, for each zoom in the range, is fetched into the same cache
# ~/.cache/ugv/tiles that gps.sh reads. After this the map works with no
# network at all:
#
#   ./scripts/run/module/gps.sh --offline
#
# ── Read this before downloading a province ─────────────────────────────────
#
# Tile count QUADRUPLES with every zoom level. A city at z10-16 is a few thousand
# tiles and a couple of minutes; the same city to z19 is most of a million and
# will take hours. This script COUNTS FIRST and asks, because the alternative is
# discovering the size after the download has been running for an hour.
#
# Rules of thumb, for a city-sized box:
#
#   z10-14   ~1 500 tiles     ~30 MB   seconds     enough to see where you are
#   z10-16   ~25 000 tiles   ~400 MB   minutes     streets legible — USUALLY THIS
#   z10-18   ~400 000 tiles     ~6 GB  hours       individual buildings
#
# ── Be a good citizen ───────────────────────────────────────────────────────
#
# OpenStreetMap's tile servers are donated. Their policy forbids bulk downloading
# and this script is deliberately slow and single-threaded because of it: it is
# for the area your vehicle operates in, not for mirroring a country. For
# anything larger, run your own tile server from a Geofabrik extract.
#
#   https://operations.osmfoundation.org/policies/tiles/
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

not_root
need_cmd curl "install curl"

PLACE=""; BBOX=""; ZOOM="10-16"; LAYER="map"; ASSUME_YES=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --bbox)   BBOX="${2:?--bbox needs south,west,north,east}"; shift ;;
    --zoom)   ZOOM="${2:?--zoom needs MIN-MAX, e.g. 10-16}"; shift ;;
    --layer)  LAYER="${2:?--layer needs map or satellite}"; shift ;;
    -y|--yes) ASSUME_YES=1 ;;
    -h|--help) sed -n '2,40p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    -*)       die "unknown option: ${1}" ;;
    *)        PLACE="${1}" ;;
  esac
  shift
done

case "${LAYER}" in
  map|satellite) ;;
  *) die "--layer must be 'map' or 'satellite'" ;;
esac
[ -n "${PLACE}${BBOX}" ] || die "name a place, or give --bbox south,west,north,east
       ./scripts/setup/assets/map_download.sh \"Bandung\""

PY="$(find_python urllib.request)" || die "no usable python3"

heading "offline map: ${PLACE:-${BBOX}}  ·  z${ZOOM}  ·  ${LAYER}"

# Everything below is one python program: the geocoding, the tile arithmetic and
# the fetching all need the same numbers, and splitting them across a pipe would
# mean parsing them back out of text.
exec "${PY}" - "${PLACE}" "${BBOX}" "${ZOOM}" "${LAYER}" "${ASSUME_YES}" <<'PYEOF'
import json
import math
import os
import sys
import time
import urllib.parse
import urllib.request

place, bbox_arg, zoom_arg, layer, assume_yes = sys.argv[1:6]

CACHE = os.path.expanduser("~/.cache/ugv/tiles")
UA = "ugv-map-download/1.0 (+https://github.com/adeirman46/UGV)"
LAYERS = {
    "map": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
    "satellite": ("https://server.arcgisonline.com/ArcGIS/rest/services/"
                  "World_Imagery/MapServer/tile/{z}/{y}/{x}"),
}


def deg2num(lat, lon, z):
    lat = max(-85.05112878, min(85.05112878, lat))
    n = 2.0 ** z
    x = int((lon + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n)
    return x, y


def geocode_bbox(name):
    params = {"q": name, "format": "jsonv2", "limit": "1", "polygon_geojson": "0"}
    url = "https://nominatim.openstreetmap.org/search?" + urllib.parse.urlencode(params)
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=15) as r:
        data = json.loads(r.read().decode("utf-8"))
    if not data:
        sys.exit(f"   ✗ no place called {name!r}")
    bb = data[0]["boundingbox"]          # [south, north, west, east], strings
    return (float(bb[0]), float(bb[2]), float(bb[1]), float(bb[3])), \
        data[0].get("display_name", name)


if bbox_arg:
    parts = [float(v) for v in bbox_arg.split(",")]
    if len(parts) != 4:
        sys.exit("   ✗ --bbox wants south,west,north,east")
    south, west, north, east = parts
    label = bbox_arg
else:
    (south, west, north, east), label = geocode_bbox(place)

try:
    zmin, zmax = (int(v) for v in zoom_arg.split("-"))
except ValueError:
    sys.exit("   ✗ --zoom wants MIN-MAX, e.g. 10-16")
if not (0 <= zmin <= zmax <= 19):
    sys.exit("   ✗ zoom must be within 0..19 and MIN <= MAX")

print(f"   • {label}")
print(f"   • bbox  {south:.4f},{west:.4f}  to  {north:.4f},{east:.4f}")

# Count first. This is the whole point: a province to z18 is millions of tiles,
# and finding that out an hour in is the failure this avoids.
jobs = []
for z in range(zmin, zmax + 1):
    x0, y0 = deg2num(north, west, z)
    x1, y1 = deg2num(south, east, z)
    for x in range(min(x0, x1), max(x0, x1) + 1):
        for y in range(min(y0, y1), max(y0, y1) + 1):
            jobs.append((z, x, y))

have = sum(1 for z, x, y in jobs
           if os.path.exists(os.path.join(CACHE, layer, str(z), str(x), f"{y}.png")))
todo = len(jobs) - have

print(f"   • {len(jobs):,} tiles in range, {have:,} already cached, "
      f"{todo:,} to fetch")
print(f"   • roughly {todo * 18 / 1024:.0f} MB and "
      f"{todo * 0.12 / 60:.0f} min at the rate this script uses")

if todo == 0:
    print("   ✓ nothing to do — already cached")
    sys.exit(0)

if todo > 200000:
    print()
    print("   ! that is a bulk download. OpenStreetMap's tile policy forbids it,")
    print("     and it would take many hours. Lower --zoom, or run your own tile")
    print("     server from a Geofabrik extract for an area this size.")
    sys.exit(1)

if assume_yes != "1":
    try:
        if input("   proceed? [y/N] ").strip().lower() not in ("y", "yes"):
            sys.exit("   aborted")
    except EOFError:
        sys.exit("   aborted (no terminal; pass -y to skip this prompt)")

ok = skipped = failed = 0
started = time.monotonic()
for i, (z, x, y) in enumerate(jobs, 1):
    path = os.path.join(CACHE, layer, str(z), str(x), f"{y}.png")
    if os.path.exists(path):
        skipped += 1
        continue
    try:
        url = LAYERS[layer].format(z=z, x=x, y=y)
        req = urllib.request.Request(url, headers={"User-Agent": UA})
        with urllib.request.urlopen(req, timeout=20) as r:
            data = r.read()
        os.makedirs(os.path.dirname(path), exist_ok=True)
        # Write then rename: an interrupted fetch must not leave a truncated PNG
        # that every later run loads and fails on.
        tmp = path + ".part"
        with open(tmp, "wb") as f:
            f.write(data)
        os.replace(tmp, path)
        ok += 1
    except Exception:
        failed += 1

    # ONE REQUEST AT A TIME, with a pause. Their servers are donated; this is the
    # difference between using them and abusing them.
    time.sleep(0.1)

    if i % 100 == 0 or i == len(jobs):
        el = time.monotonic() - started
        rate = ok / el if el > 0 else 0
        print(f"\r   • {i:,}/{len(jobs):,}  fetched {ok:,}  cached {skipped:,}"
              f"  failed {failed:,}  {rate:.1f}/s", end="", flush=True)

print()
print(f"   ✓ {ok:,} tiles fetched into {os.path.join(CACHE, layer)}")
if failed:
    print(f"   ! {failed:,} failed — rerun to fill the gaps; cached ones are skipped")
print()
print("   use it with no network:")
print("       ./scripts/run/module/gps.sh --offline")
PYEOF
