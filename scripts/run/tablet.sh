#!/usr/bin/env bash
# The operator's screen, served to a tablet over the mesh.
#
#   ./scripts/run/tablet.sh                camera 2, port 8080
#   ./scripts/run/tablet.sh --camera 0
#   ./scripts/run/tablet.sh --port 8081
#
# --camera only picks which topic this script CHECKS for you at startup. The
# view is chosen on the device, from the bar at the bottom of the console:
#
#   raw     /ugv/cam/index_<n>/image_raw/compressed   — per camera, 0/1/2/4
#   seg     /ugv/segmentation/overlay/compressed      — 150 ADE20K classes
#   drive   /ugv/segmentation/drivable/compressed     — green go, red stop
#
# seg and drive are NOT per-camera. One engine segments one stream at a time,
# so they follow whichever camera camera_segmentation.sh was pointed at.
#
# Starts two things: rosbridge on 9090, which is the actual link to the vehicle,
# and a static file server for the app itself. Open the printed URL in the
# tablet's browser and add it to the home screen — it runs fullscreen from
# there, with no address bar, and reconnects on its own.
#
# The app is plain files. No build, no node_modules, no npm: React arrives
# through htm, and every library is vendored in ugv/tools/tablet/vendor. Editing
# app.js and pulling down to reload is the whole development loop.
#
# ── What crosses which link ─────────────────────────────────────────────────
#
#   video + telemetry    vehicle -> tablet, over rosbridge, ~1.9 Mbit/s
#   joystick + e-stop    tablet -> vehicle, over the same socket, ~2 kbit/s
#   map tiles            openstreetmap -> tablet, over the tablet's OWN 4G
#
# The tiles deliberately do not come through here. Routing them over Starlink
# would spend the uplink the video needs on pictures of roads.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

mesh_ip() {
  ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1
}

CAMERA=2; PORT=8080
while [ $# -gt 0 ]; do
  case "${1}" in
    --camera) CAMERA="${2:?--camera needs an index}"; shift ;;
    --port)   PORT="${2:?--port needs a number}"; shift ;;
    -h|--help) sed -n '2,28p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
APP="${UGV_REPO}/ugv/tools/tablet"
[ -f "${APP}/index.html" ] || die "the app is missing: ${APP}/index.html"
[ -f "${APP}/vendor/roslib.js" ] || die "vendored libraries are missing from ${APP}/vendor"

ros2 pkg prefix rosbridge_server >/dev/null 2>&1 \
  || die "rosbridge is not in this image. Rebuild it: ./scripts/ugv.sh image"

heading "operator console"

IP="$(mesh_ip)"
if [ -n "${IP}" ]; then
  ok "open on the tablet:  http://${IP}:${PORT}"
  step "then enter ${IP} as the vehicle address, camera ${CAMERA}"
else
  warn "not on the mesh — only reachable over the LAN"
  step "join it:  ./scripts/setup/starlink.sh"
fi

TOPIC="/ugv/cam/index_${CAMERA}/image_raw/compressed"
if out_matches 'Publisher count: [1-9]' timeout 10 ros2 topic info "${TOPIC}"; then
  ok "video: ${TOPIC}"
else
  warn "nothing is publishing ${TOPIC}"
  step "start it:  ./scripts/run/camera_segmentation.sh --devices ${CAMERA}"
fi

# Everything this starts must die with it, including on Ctrl-C — a rosbridge
# left listening after the console closes is an open socket onto the vehicle's
# throttle.
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for p in "${PIDS[@]}"; do kill "${p}" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

python3 -m http.server "${PORT}" --directory "${APP}" >/dev/null 2>&1 &
PIDS+=("$!")

ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
PIDS+=("$!")

step "Ctrl-C stops both"
wait
