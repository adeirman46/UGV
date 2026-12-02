#!/usr/bin/env bash
# The chassis CAN bus, on the ROS 2 graph. RECEIVE ONLY.
#
#   ./scripts/run/module/can.sh
#   ./scripts/run/module/can.sh --interface can1
#   ./scripts/run/module/can.sh --up          bring the interface up first (needs sudo)
#
# The vehicle broadcasts its own state continuously — battery, motor speed,
# current, temperatures, faults — and none of it reaches ROS 2 without something
# listening.
#
#   /ugv/battery      sensor_msgs/BatteryState
#   /ugv/odom/wheel   nav_msgs/Odometry   from the sprocket speeds
#   /diagnostics      the fault levels, in words
#
# MOTOR COMMANDS DO NOT GO THROUGH HERE. The tracks are driven through the
# CUAV V6X -> S.Bus -> Teensy path, which owns the failsafes. A second thing
# writing to this bus would be a second thing that can move the vehicle, with
# none of those rules.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

IFACE="can0"; BRING_UP=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --interface) IFACE="${2:?--interface needs a name}"; shift ;;
    --up)        BRING_UP=1 ;;
    -h|--help)   sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           die "unknown option: ${1}" ;;
  esac
  shift
done

if [ "${BRING_UP}" = "1" ]; then
  heading "bringing ${IFACE} up at 250 kbps"
  sudo ip link set "${IFACE}" down 2>/dev/null || true
  sudo ip link set "${IFACE}" type can bitrate 250000 || die "could not configure ${IFACE}"
  sudo ip link set "${IFACE}" up || die "could not bring ${IFACE} up"
  ok "${IFACE} is up"
fi

ip link show "${IFACE}" >/dev/null 2>&1 || die "no interface called ${IFACE}.
       A USB-CAN adapter appears as can0 once plugged in; an MCP2515 needs a
       device-tree overlay. Bring it up with:  ./scripts/run/module/can.sh --up
       The bus itself: docs/reference/can-communication-protocol.pdf"

# An interface that is DOWN reads exactly like a silent bus.
state="$(ip -details link show "${IFACE}" 2>/dev/null | grep -oE 'state [A-Z-]+' | head -1)"
case "${state}" in
  *UP*) ok "${IFACE} is ${state}" ;;
  *)    warn "${IFACE} is ${state:-DOWN} — no frames will arrive"
        step "bring it up:  ./scripts/run/module/can.sh --up --interface ${IFACE}" ;;
esac

source_ros
ros2 pkg prefix ugv_can_driver >/dev/null 2>&1 \
  || die "ugv_can_driver is not built. Run: ./scripts/ugv.sh build"

heading "chassis CAN on ${IFACE}"
step "battery: /ugv/battery   ·   health: ros2 topic echo /diagnostics"
exec ros2 launch ugv_can_driver can.launch.py interface:="${IFACE}"
