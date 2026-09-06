#!/usr/bin/env bash
# The micro-ROS agent: the host half of the ROS 2 link.
#
#   ./scripts/run/module/uros.sh                 the board, whatever port it is on
#   ./scripts/run/module/uros.sh /dev/ttyACM1
#   ./scripts/run/module/uros.sh --verbose       full XRCE-DDS session logging
#
# ONE USB CABLE from the Nucleo to the laptop/Jetson/DGX carries everything: the
# ST-LINK does SWD flashing and the virtual COM port at the same time, and the
# firmware speaks micro-ROS over that port. There is no second adapter and no
# second wire.
#
#   ./scripts/ugv.sh flash sensor_hub     # once
#   ./scripts/run/module/uros.sh                 # this
#   ros2 topic list
#
# Everything else — dashboard, imu_gui, gps_gui, rviz — then subscribes to the
# topics like any other ROS 2 node. If they show nothing, this is the first
# thing to check.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


VERBOSE=0
DEV=""
for a in "$@"; do
  case "${a}" in
    --verbose) VERBOSE=1 ;;
    -*)        die "unknown option: ${a}" ;;
    *)         DEV="${a}" ;;
  esac
done

source_ros

ros2 pkg prefix micro_ros_agent >/dev/null 2>&1 \
  || die "micro_ros_agent is not in this image. Rebuild it: ./scripts/ugv.sh image"

if [ -z "${DEV}" ]; then
  DEV="$(find_mcu)" || die "no board found. Plugged in?  lsusb | grep -i st-link"
fi

[ -r "${DEV}" ] || die "cannot read ${DEV}. Are you in the 'dialout' group?"

heading "micro-ROS agent on ${DEV}"
step "topics appear under /ugv once the board connects"
step "then: ros2 topic list  ·  ./scripts/run/inspect/dashboard.sh  ·  ./scripts/run/inspect/rviz.sh"

args=(serial --dev "${DEV}" -b "${UGV_UROS_BAUD:-115200}")
[ "${VERBOSE}" = "1" ] && args+=(-v6) || true

exec ros2 run micro_ros_agent micro_ros_agent "${args[@]}"
