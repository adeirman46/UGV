#!/usr/bin/env bash
# Teleoperation from a phone or tablet: the cameras, the segmentation, the
# bridge and the console, from ONE command.
#
#   ./scripts/run/operate/tablet_teleop.sh                   cameras 0,2
#   ./scripts/run/operate/tablet_teleop.sh --devices 0       just one
#   ./scripts/run/operate/tablet_teleop.sh --no-camera       vision already running
#   ./scripts/run/operate/tablet_teleop.sh --port 8081
#
# It starts camera_segmentation.sh itself. Nothing else has to be running first,
# and there is no second terminal — one Ctrl-C stops the cameras, the model, the
# bridge and the page together.
#
# ── What the operator picks on the device ───────────────────────────────────
#
#   raw     /ugv/cam/index_<n>/image_raw/compressed   per camera
#   seg     /ugv/segmentation/overlay/compressed      150 ADE20K classes
#   drive   /ugv/segmentation/drivable/compressed     green go, red stop
#
# Six combinations, one live at a time. seg and drive come from a single engine,
# so choosing a camera under either REPOINTS it rather than starting a second —
# the console does that by setting input_topic on segmentation_node.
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
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

mesh_ip() {
  ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1
}

DEVICES="0,2"; PORT=8080; CAMERA=""; START_CAM=1
while [ $# -gt 0 ]; do
  case "${1}" in
    --devices)   DEVICES="${2:?--devices needs a list, e.g. 0,2}"; shift ;;
    --camera)    CAMERA="${2:?--camera needs an index}"; shift ;;
    --no-camera) START_CAM=0 ;;
    --port)      PORT="${2:?--port needs a number}"; shift ;;
    -h|--help)   sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

# --camera is the console's starting view; the cameras themselves come from
# --devices. Naming one without the other almost always means both.
[ -n "${CAMERA}" ] || CAMERA="$(echo "${DEVICES}" | cut -d, -f1)"

# ── The mesh, before anything else ──────────────────────────────────────────
#
# starlink.sh does the JOINING: it authenticates this machine against a Tailscale
# account, once, and that step needs a browser and a human. This does the
# BRINGING UP, which needs neither — the identity lives on a named volume, so a
# machine that has joined before rejoins by starting a container.
#
# Splitting it that way is the point. The thing that needs a person happens once,
# on a desk; the thing that happens every time, in a field, happens by itself.
# Merging them would put a login URL in front of an operator who is trying to
# start a vehicle.
if ! in_container && command -v docker >/dev/null 2>&1; then
  if ! ip -4 -o addr show tailscale0 >/dev/null 2>&1; then
    if [ "$(docker inspect -f '{{.State.Running}}' ugv-tailscale 2>/dev/null)" != "true" ]; then
      step "bringing the mesh up"
      ( cd "${UGV_REPO}/docker" && docker compose up -d tailscale ) >/dev/null 2>&1 || true
      for _ in $(seq 1 15); do
        ip -4 -o addr show tailscale0 >/dev/null 2>&1 && break
        sleep 1
      done
    fi
  fi
fi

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
  warn "no mesh address — reachable over the LAN only"
  step "this machine has never been signed in. Once, with a browser:"
  step "   ./scripts/setup/machine/starlink.sh"
  step "after that it comes up on its own, here, every time."
fi

# Everything this starts must die with it, including on Ctrl-C — cameras left
# drawing power, and a rosbridge left listening, are an open socket onto the
# vehicle's throttle.
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  # Reverse order: the bridge first, the cameras last, so nothing is reading a
  # topic whose publisher has already gone.
  for (( i=${#PIDS[@]}-1 ; i>=0 ; i-- )); do
    kill "${PIDS[i]}" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

# ── The cameras and the model ───────────────────────────────────────────────
#
# camera_segmentation.sh re-invoked rather than reimplemented. HOST=1 stops it
# relaying into a container of its own — it is already in one — and everything
# it knows about releasing devices, choosing a backend and pointing the engine
# stays in the one place that owns it.
TOPIC="/ugv/cam/index_${CAMERA}/image_raw/compressed"
if [ "${START_CAM}" = "1" ]; then
  if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info "${TOPIC}"; then
    ok "cameras already running — leaving them alone"
  else
    step "starting cameras ${DEVICES} and the segmentation engine"
    HOST=1 "${UGV_REPO}/scripts/run/module/camera_segmentation.sh" \
      --devices "${DEVICES}" --no-gui &
    PIDS+=("$!")

    # Wait for a frame rather than a fixed sleep. The first one costs a camera
    # open and a model load, and how long that takes is a property of the
    # machine — a guess is either too short on the Jetson or wasted here.
    for _ in $(seq 1 40); do
      out_matches 'Publisher count: [1-9]' timeout 2 ros2 topic info "${TOPIC}" && break
      sleep 1
    done
  fi
fi

if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info "${TOPIC}"; then
  ok "video: ${TOPIC}"
else
  warn "no video on ${TOPIC} — is camera ${CAMERA} plugged in?"
  step "which ones can capture:  ./scripts/run/module/camera_segmentation.sh --list"
fi

# ── The bridge and the page ─────────────────────────────────────────────────
python3 -m http.server "${PORT}" --directory "${APP}" >/dev/null 2>&1 &
PIDS+=("$!")

ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
PIDS+=("$!")

step "Ctrl-C stops all of it"
wait
