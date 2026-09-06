#!/usr/bin/env bash
# Bring the vehicle up: flash the flight firmware if needed, then start the ROS 2
# bridge. This is the one to run.
#
#   ./scripts/run/operate/vehicle.sh              flash if needed, then bringup
#   ./scripts/run/operate/vehicle.sh --no-flash   bringup only
#   ./scripts/run/operate/vehicle.sh --raw        skip ROS, watch the sentences
#
# With a board flashed and plugged in this publishes inertial data, satellite
# fixes and a fused odometry, and accepts /cmd_vel. Everything else in the stack
# is built on top of it.
#
# Note the firmware brakes to a stop if /cmd_vel stops arriving for 300 ms — so
# closing this window stops the vehicle. That is deliberate.
# ── Load the shared library ─────────────────────────────────────────────────
# Resolved ABSOLUTELY, so this works from any working directory, and FATAL on
# failure — because `set -euo pipefail` lives inside common.sh. A source that
# quietly fails therefore leaves the script running with no error handling AND no
# helpers, which is how one missing file turns into a cascade of "command not
# found" and finally an stty on an empty device name. Fail here, loudly, once.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim agent
trap ugv_release EXIT INT TERM

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


flash=1; raw=0; args=()
for a in "$@"; do
  case "${a}" in
    --no-flash) flash=0 ;;
    --raw)      raw=1 ;;
    *)          args+=("${a}") ;;
  esac
done

DEVICE="$(find_mcu)" || die "no board at /dev/ugv_mcu or /dev/ttyACM*.
   plugged in?    lsusb | grep -i st-link
   stable name?   sudo ./scripts/setup/machine/udev.sh"

heading "vehicle bringup on ${DEVICE}"
[ "${DEVICE}" = "/dev/ugv_mcu" ] || \
  warn "using ${DEVICE}; for a name that survives a reboot run install_udev_rules.sh"

if [ "${flash}" = "1" ]; then
  ensure_firmware sensor_hub uros "${DEVICE}"
fi

if [ "${raw}" = "1" ]; then
  step "raw sentences — ctrl-c to leave"
  stty -F "${DEVICE}" 115200 raw -echo
  exec cat "${DEVICE}"
fi

source_ros

# The ASCII bridge package this used to launch is gone: the firmware speaks
# micro-ROS now, so the "bridge" is the agent and nothing else is needed to put
# the board's topics on the graph.
ensure_agent "${DEVICE}" || die "could not get the board onto the ROS 2 graph"

heading "the board is up"
step "topics:"
ros2 topic list 2>/dev/null | grep -E '^/(ugv|cmd_vel|diagnostics)' | sed 's/^/       /'
echo
step "watch it:      ./scripts/run/inspect/dashboard.sh"
step "attitude:      ./scripts/run/module/imu.sh"
step "position:      ./scripts/run/module/gps.sh"
step "drive it:      ./scripts/run/operate/teleop.sh"
echo
step "Ctrl-C stops the agent and takes the topics down with it."

# Hold the agent open. Without this the trap fires the moment the script ends
# and the topics vanish the instant they appeared.
while kill -0 "${UGV_AGENT_PID:-0}" 2>/dev/null; do sleep 2; done
wait 2>/dev/null || true
