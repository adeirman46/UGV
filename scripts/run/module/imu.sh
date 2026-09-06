#!/usr/bin/env bash
# The IMU: the numbers, and a picture of the attitude.
#
#   ./scripts/run/module/imu.sh            readings in the terminal AND the 3-D view
#   ./scripts/run/module/imu.sh --no-gui   readings only, for ssh
#   ./scripts/run/module/imu.sh --gui-only just the window
#
# THE TEN-SECOND CHECK: run this and TURN THE MODULE IN YOUR HAND. The aircraft
# must follow, immediately and in the right direction. That one test covers the
# wiring, the baud rate, the framing, the scale factors and the module's own
# fusion — everything that has to be true before the IMU is worth fusing with
# anything.
#
# Watch `gravity |a|`: at rest it must read 9.81. Anything else is a scale-factor
# error, which is invisible in every other reading and silently scales every
# acceleration the filter integrates.
#
# It flashes the flight firmware if the board is running something else, and it
# starts the micro-ROS agent itself. There is nothing to run first.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# The relay re-runs this script inside the container, so it needs the arguments
# EXACTLY as they arrived. Option parsing shifts them away, and a relay placed
# after it hands the container an empty command line — which surfaced as
# `malformed launch argument 'engine:='` rather than as a lost flag.
UGV_ARGV=("$@")

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim agent
trap ugv_release EXIT INT TERM

case "${1:-}" in
  -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

GUI=1; TEXT=1
for a in "$@"; do
  case "${a}" in
    --no-gui)   GUI=0 ;;
    --gui-only) TEXT=0 ;;
    *)          die "unknown option: ${a}" ;;
  esac
done

# A window needs a screen. Over ssh, fall back to the numbers rather than fail.
if [ "${GUI}" = "1" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  warn "no display — showing the readings only"
  GUI=0; TEXT=1
fi

# ── Run beside the agent, not across from it ────────────────────────────────
# The micro-ROS agent is not an rclpy node. It is built on Fast DDS directly,
# ignores ROS_LOCALHOST_ONLY, and announces its unicast locators on whatever
# interfaces the machine has — on this one, the docker bridges:
#
#     0.0.0.0:7400  172.21.0.1:34363  172.19.0.1:39686  172.27.74.78:32776
#
# There is no 127.0.0.1 in that list, so a viewer on the host receives the
# announcement and cannot reach what it announces. It sees the topic names and
# no data, or nothing at all, and says the board never appeared.
#
# Running the viewer in the same container as the agent removes the boundary
# instead of trying to tunnel through it — and it is what "everything in Docker"
# meant in the first place. UGV_HOST=1 opts out for a machine with a full ROS
# install and no container.
if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
DEVICE="$(find_mcu)" || die "no board found. Plugged in?  lsusb | grep -i st-link"

heading "IMU on ${DEVICE}"
ensure_agent "${DEVICE}" || die "could not get the board onto the ROS 2 graph"
step "turn the module in your hand — the attitude must follow"

if [ "${GUI}" = "1" ]; then
  PY="$(find_python PyQt5)" || die "no python3 here can import PyQt5"
  "${PY}" "${UGV_PROJECT}/tools/gui/imu_gui.py" &
  GUI_PID=$!
  # The window and the numbers are one command; closing either ends both.
  # ugv_release LAST, always. A later `trap` REPLACES an earlier one — it does
# not add to it — so every trap in this file has to carry it, or the module
# this script powered up keeps drawing current after the program is gone.
trap 'kill ${GUI_PID} 2>/dev/null; stop_agent; ugv_release' EXIT INT TERM
fi

if [ "${TEXT}" = "1" ]; then
  # The same readings the old bring-up firmware printed, from the ROS topic —
  # so no reflashing, and the vehicle's own firmware stays on the board.
  exec "$(find_python rclpy)" "${UGV_PROJECT}/tools/monitor/imu_monitor.py"
fi

wait "${GUI_PID}" 2>/dev/null
