#!/usr/bin/env bash
# Teleoperation from a phone or tablet: the cameras, SAM 3.1's terrain risk, the
# bridge and the console, from ONE command.
#
#   ./scripts/run/operate/tablet_teleop.sh                   every camera found
#   ./scripts/run/operate/tablet_teleop.sh --devices 3       just one
#   ./scripts/run/operate/tablet_teleop.sh --no-camera       vision already running
#   ./scripts/run/operate/tablet_teleop.sh --no-semantics    raw video only, no SAM 3.1
#   ./scripts/run/operate/tablet_teleop.sh --no-board        no V6X / Nucleo attached
#
# IMU and GNSS (the map) come from the CUAV V6X on the current vehicle, or the
# old STM32 Nucleo if that is what is plugged in. The JOYSTICK drives the Teensy
# only through ugv_gcs_bridge with accept_cmd_vel: true and its two speed scales
# measured — see docs/howto.md. Until then the console shows, it does not drive.
#   ./scripts/run/operate/tablet_teleop.sh --port 8081
#
# It starts camera.sh and the semantic nodes itself. Nothing else has to be
# running first, and there is no second terminal — one Ctrl-C stops the
# cameras, SAM 3.1, the bridge and the page together.
#
# ── What the operator picks on the device ───────────────────────────────────
#
#   raw     /ugv/cam/index_<n>/image_raw/compressed   per camera
#   risk    /ugv/semantics/overlay/compressed         the VLM's terrain labels, segmented by
#                                                     SAM 3.1, green -> red by risk
#
# risk is the FIRST camera (--camera), the one the semantic nodes read. Its
# labels come from the VLM when its server is up (./scripts/run/module/vlm.sh),
# and from the fixed list in semantics.yaml until then.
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

DEVICES=""; PORT=8080; CAMERA=""; START_CAM=1; START_BOARD=1; SEMANTICS=1
while [ $# -gt 0 ]; do
  case "${1}" in
    --devices)   DEVICES="${2:?--devices needs a list, e.g. 0,2}"; shift ;;
    --camera)    CAMERA="${2:?--camera needs an index}"; shift ;;
    --no-camera) START_CAM=0 ;;
    --no-board)  START_BOARD=0 ;;
    --no-semantics) SEMANTICS=0 ;;
    --port)      PORT="${2:?--port needs a number}"; shift ;;
    -h|--help)   sed -n '2,34p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

# ── Which cameras ───────────────────────────────────────────────────────────
#
# Detected, not assumed. This used to default to "0,2", and on a machine where
# /dev/video2 does not exist the capture node retries it forever — a screenful
# of "can't open camera by index" per second, from a script the operator ran
# with no arguments at all. The C920 on this vehicle is video3; on the next one
# it will be something else, because /dev/videoN is assigned in the order the
# kernel enumerated, which is not a property of the vehicle.
#
# camera.sh already does exactly this. The list is worked out here
# too rather than left to it because the console needs to know WHICH camera to
# open first, and "the first one that can capture" is only knowable by asking.
if [ -z "${DEVICES}" ]; then
  PY_LIST="$(find_python sys 2>/dev/null || true)"
  if [ -n "${PY_LIST}" ]; then
    # A UVC webcam registers two nodes and only one of them yields frames;
    # v4l2_devices.py marks that one YES. Its index is what --devices wants.
    DEVICES="$("${PY_LIST}" \
      "${UGV_PROJECT}/src/high_level/sensing/ugv_camera/scripts/v4l2_devices.py" \
      2>/dev/null | awk '$1 ~ /^\/dev\/video[0-9]+$/ && $2 == "YES" {
        gsub(/[^0-9]/, "", $1); print $1 }' | paste -sd, -)"
  fi
  [ -n "${DEVICES}" ] || DEVICES="0"
fi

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
if ! in_container && command -v docker >/dev/null 2>&1 && ensure_docker; then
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

# ── The board ───────────────────────────────────────────────────────────────
#
# The micro-ROS agent, started here for exactly the reason the cameras are: the
# console is not usable without it, and running it in a second terminal is the
# thing this script exists to remove.
#
# What crosses this link is not a detail. The STM32 publishes gnss/fix,
# imu/data, odom and odom/fused, and it SUBSCRIBES to /cmd_vel. With no agent,
# the board is plugged in, powered, flashed — and absent from the ROS graph. The
# map has no position and the joystick moves nothing.
#
# Both halves fail SILENTLY, which is why this went unnoticed: the console
# subscribing to a topic creates it, so the names are all present and the
# counters are the only tell. Measured on this vehicle before the block below
# existed, with the Nucleo connected the whole time:
#
#   /ugv/gnss/fix   Publisher count: 0   Subscription count: 1
#   /cmd_vel        Publisher count: 1   Subscription count: 0
#
# imu/data is the liveness test rather than gnss/fix, deliberately: the IMU
# publishes from the moment the board boots, while GNSS needs a sky view and a
# fix, so a missing GPS must not be reported as a missing board.
#
# Not fatal without a board. Video and the risk view are worth having on their
# own, and a vehicle on the bench with no MCU is a normal thing to look at.
if [ "${START_BOARD}" = "1" ]; then
  if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /ugv/imu/data; then
    ok "the board is already on the graph"
  elif find_fcu >/dev/null 2>&1; then
    FCU_BOARD=1
    ensure_fcu || true
    [ -n "${UGV_FCU_PID}" ] && PIDS+=("${UGV_FCU_PID}")
  elif MCU="$(find_mcu 2>/dev/null)" && [ -n "${MCU}" ]; then
    step "starting the micro-ROS agent on ${MCU}"
    HOST=1 "${UGV_REPO}/scripts/run/module/uros.sh" "${MCU}" >/dev/null 2>&1 &
    PIDS+=("$!")
    # The board announces its entities on connect, which takes a moment and is
    # not instant on a cold boot. Wait for the IMU rather than sleeping.
    for _ in $(seq 1 20); do
      out_matches 'Publisher count: [1-9]' timeout 2 ros2 topic info /ugv/imu/data && break
      sleep 1
    done
  else
    MCU=""
  fi

  if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /ugv/imu/data; then
    if [ "${FCU_BOARD:-0}" = "1" ]; then
      ok "V6X: telemetry in"
      step "the joystick drives only via ugv_gcs_bridge with accept_cmd_vel (docs/howto.md)"
    else
      ok "board: telemetry in, /cmd_vel out"
    fi
    # Said separately from the board, because they fail separately. A board on
    # the graph with no GNSS fix is a working vehicle under a roof.
    if out_matches 'Publisher count: [1-9]' timeout 4 ros2 topic info /ugv/gnss/fix; then
      ok "gnss: /ugv/gnss/fix"
    else
      warn "no GNSS fix yet — the map will follow the tablet's own position"
      step "the receiver needs a sky view; check it:  ./scripts/run/inspect/dashboard.sh"
    fi
  elif [ -n "${MCU:-}" ]; then
    warn "the agent started on ${MCU} but the board never appeared"
    step "is it flashed?  ./scripts/ugv.sh flash sensor_hub"
    step "watch the link:  ./scripts/run/module/uros.sh --verbose"
  else
    warn "no V6X (or STM32) on USB — no position on the map"
    step "plug the V6X in, then restart this. Or --no-board to say you meant it."
  fi
fi

# ── The cameras and SAM 3.1 ─────────────────────────────────────────────────
#
# camera.sh re-invoked rather than reimplemented. --host stops it relaying into
# a container of its own — it is already in one — and everything it knows about
# finding and releasing devices stays in the one place that owns it.
TOPIC="/ugv/cam/index_${CAMERA}/image_raw/compressed"
if [ "${START_CAM}" = "1" ]; then
  if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info "${TOPIC}"; then
    ok "cameras already running — leaving them alone"
  else
    step "starting cameras ${DEVICES}"
    "${UGV_REPO}/scripts/run/module/camera.sh" --host --devices "${DEVICES}" --no-gui &
    PIDS+=("$!")

    # Wait for a frame rather than a fixed sleep. The first one costs a camera
    # open, and how long that takes is a property of the machine — a guess is
    # either too short on the Jetson or wasted here.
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
  step "which ones can capture:  ./scripts/run/module/camera.sh --list"
fi

# The risk view: the VLM + SAM 3.1 nodes on the chosen camera. Skipped if they
# already run (semantic_terrain.sh), so the vehicle never has two SAMs on one GPU.
if [ "${SEMANTICS}" = "1" ]; then
  if out_matches 'risk_segmentation_node' timeout 5 ros2 node list; then
    ok "SAM 3.1 already running — the risk view is its overlay"
  elif ros2 pkg prefix ugv_semantics >/dev/null 2>&1; then
    step "SAM 3.1 on camera ${CAMERA} (ready in ~15 s; the VLM's labels if its server is up)"
    HF_HUB_OFFLINE=1 ros2 launch ugv_semantics semantics.launch.py \
      image_topic:="/ugv/cam/index_${CAMERA}/image_raw/compressed" >/dev/null 2>&1 &
    PIDS+=("$!")
  else
    warn "ugv_semantics is not built — no risk view (./scripts/ugv.sh build)"
  fi
fi

# ── The bridge and the page ─────────────────────────────────────────────────
python3 -m http.server "${PORT}" --directory "${APP}" >/dev/null 2>&1 &
PIDS+=("$!")

ros2 launch rosbridge_server rosbridge_websocket_launch.xml &
PIDS+=("$!")

step "Ctrl-C stops all of it"
wait
