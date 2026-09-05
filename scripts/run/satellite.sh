#!/usr/bin/env bash
# The link to whoever is watching. Over Starlink, over 4G, over anything.
#
#   ./scripts/run/satellite.sh                 rosbridge, for a phone or tablet
#   ./scripts/run/satellite.sh --camera 2      stream that camera (default 2)
#   ./scripts/run/satellite.sh --status        who is on the mesh, and how far
#   ./scripts/run/satellite.sh --topics        what crosses, and what does not
#
# ── Two clients, two protocols ──────────────────────────────────────────────
#
#   A TABLET OR PHONE speaks WebSocket. ROS Mobile and Foxglove have no DDS at
#   all, so they connect to rosbridge_server on port 9090. That is what this
#   script starts, and it is the path that works today.
#
#   ANOTHER ROS 2 MACHINE would use zenoh-bridge-ros2dds. It is NOT installed:
#   every prebuilt binary Eclipse ship needs glibc 2.38 and ROS 2 Humble is
#   pinned to Ubuntu 22.04, which has 2.35. See docker/deps/install_link.sh.
#
# ── On the tablet ───────────────────────────────────────────────────────────
#
#   1. Tailscale: log in with the SAME account as this machine.
#   2. ROS Mobile: Robot IP = this machine's 100.x address (--status prints it)
#                  Robot port = 9090
#   3. Add a Camera widget, topic:  /ugv/cam/index_<n>/image_raw/compressed
#
# The topic is COMPRESSED, and that is not optional. image_raw is 640x480x3 at
# 30 fps — 220 Mbit/s — against a Starlink uplink of 1.5-2.5 Mbit/s. Measured
# here, the compressed stream is 1.46 Mbit/s: it fits, with room for telemetry.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

# The mesh address, read off the interface rather than asked of the CLI.
#
# `tailscale ip` talks to tailscaled over a unix socket, and that socket lives
# in the ugv-tailscale container's filesystem — which this container does not
# share. It shares the NETWORK namespace, though, so tailscale0 itself is right
# here. Reading the interface works from the host and from every container, and
# it does not hang for half a minute waiting on a socket that will never answer.
mesh_ip() {
  ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1
}


CAMERA=2; MODE=serve
while [ $# -gt 0 ]; do
  case "${1}" in
    --camera)  CAMERA="${2:?--camera needs an index}"; shift ;;
    --status)  MODE=status ;;
    --topics)  MODE=topics ;;
    -h|--help) sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

if [ "${MODE}" = "topics" ]; then
  heading "what a tablet can subscribe to"
  step "video    /ugv/cam/index_<n>/image_raw/compressed"
  step "position /gps/filtered   ·   /odometry/filtered"
  step "attitude /ugv/imu/data"
  step "health   /diagnostics"
  step "control  /cmd_vel   ·   /ugv/estop"
  echo
  step "NOT the point cloud and NOT image_raw: both are orders of magnitude"
  step "larger than the uplink, and sending them starves the estop."
  exit 0
fi

if [ "${MODE}" = "status" ]; then
  heading "the mesh"
  IP="$(mesh_ip)"
  [ -n "${IP}" ] || die "not on the mesh — run ./scripts/setup/starlink.sh"
  ok "this machine is ${IP}"
  echo
  step "on the tablet — ROS Mobile:"
  step "   Robot IP   = the address above"
  step "   Robot port = 9090"
  exit 0
fi

if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros

ros2 pkg prefix rosbridge_server >/dev/null 2>&1 \
  || die "rosbridge is not in this image. Rebuild it: ./scripts/ugv.sh image"

TOPIC="/ugv/cam/index_${CAMERA}/image_raw/compressed"

heading "rosbridge on 9090"
IP="$(mesh_ip)"
if [ -n "${IP}" ]; then
  ok "reachable at ws://${IP}:9090"
else
  warn "no Tailscale address — the tablet can only reach this over the LAN"
  step "join the mesh:  ./scripts/setup/starlink.sh"
fi

# Say whether the video is actually there, before the tablet asks for it. A
# widget subscribed to a topic nobody publishes shows a grey rectangle and no
# reason for it.
if out_matches 'Publisher count: [1-9]' timeout 10 ros2 topic info "${TOPIC}"; then
  ok "video: ${TOPIC}"
else
  warn "nothing is publishing ${TOPIC}"
  step "start the camera:  ./scripts/run/camera_segmentation.sh --devices ${CAMERA}"
fi

step "on the tablet: ROS Mobile -> Robot IP ${IP:-<this machine>}, port 9090"
step "then add a Camera widget on ${TOPIC}"
exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml
