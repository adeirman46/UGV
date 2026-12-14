#!/usr/bin/env bash
# GPS missions from the operator console: OSM roads, or off-road with only a start and a goal.
#
#   ./scripts/run/operate/mission.sh                        the mission node + rosbridge (:9090)
#   ./scripts/run/operate/mission.sh --fetch-osm LAT LON KM  cache the roads around a point, for no-signal use
#
# autonomy.sh starts both of these too; this is for bringing them up alone
# (with localization.sh, navigation.sh and drive.sh in other terminals).
#
# The console (ugv/tools/gcs, scripts/run/operate/gcs.sh) connects to ws://<this machine>:9090 and
# sends missions on /ugv/mission/command. A mission runs ON THE VEHICLE: a
# dropped Starlink link does not stop it; the e-stop and the remote always do.
#
# --fetch-osm needs internet once; only the bounding box goes to the Overpass
# API. The roads are cached in outputs/osm (the mission node reads them there).
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
if [ "${1:-}" = "--fetch-osm" ]; then
  [ $# -ge 3 ] || die "usage: mission.sh --fetch-osm LAT LON [KM]"
  mkdir -p "${UGV_REPO}/outputs/osm"            # the folder the mission node reads (/workspace/outputs/osm)
  exec python3 "${UGV_PROJECT}/src/high_level/navigation/ugv_mission/scripts/osm_fetch.py" \
    --center "${2}" "${3}" --radius-km "${4:-3}" --cache "${UGV_REPO}/outputs/osm"
fi
case "${1:-}" in
  "") ;;
  -h|--help) sed -n '2,16p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
  *) die "unknown option: ${1}" ;;
esac

if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi
source_ros
ros2 pkg prefix ugv_mission >/dev/null 2>&1 || die "ugv_mission is not built. Run: ./scripts/ugv.sh build ugv_mission"
ros2 pkg prefix rosbridge_server >/dev/null 2>&1 || die "rosbridge is not in this image. Rebuild it: ./scripts/ugv.sh image"

heading "missions + the console link"
# Position and heading for the mission and the console: the CUAV V6X + NEO 3 Pro.
UGV_FCU_PID=""
ensure_fcu || warn "no V6X: the console will show no position or heading"
ip="$(ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1 || true)"
step "console: ws://${ip:-<this machine>}:9090"
ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
RB=$!
trap 'kill ${RB} ${UGV_FCU_PID:-} 2>/dev/null' EXIT INT TERM
ros2 launch ugv_mission mission.launch.py
