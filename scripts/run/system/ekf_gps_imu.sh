#!/usr/bin/env bash
# Where we are: the GNSS and the board's IMU, fused, on a map.
#
#   ./scripts/run/system/ekf_gps_imu.sh              the map, with the fused position
#   ./scripts/run/system/ekf_gps_imu.sh --no-gui     the estimate only, for a vehicle
#   ./scripts/run/system/ekf_gps_imu.sh --offline    the map from the tile cache
#   ./scripts/run/system/ekf_gps_imu.sh --host       run outside the container
#
# TWO SENSORS, AND NO LIDAR. The GNSS says where on the earth, absolutely, but
# slowly and in steps. The IMU says which way it is pointing and how fast that
# is changing. Together they give a position you can plot and a heading you can
# steer by.
#
# This replaced a script that started FAST-LIO2 to answer the same question.
# LiDAR-inertial odometry is a different estimator for a different problem, and
# pulling it in here meant spinning up a laser to show where the GPS says you
# are.
#
# ── What you get ────────────────────────────────────────────────────────────
#
#   /odometry/filtered   the fused estimate, metres in the odom frame
#   /gps/filtered        the same estimate back in latitude and longitude
#   odom -> base_link    the transform, from this filter
#   map -> odom          from navsat_transform, once the datum settles
#
# The map window plots BOTH the raw fixes and the fused track, because the
# comparison is the whole point: a fused track that wanders away from the fixes
# is a filter problem; one that follows every jump is a filter doing nothing.
#
# ── What it cannot do yet ───────────────────────────────────────────────────
#
# Without wheel odometry there is nothing to dead-reckon with. Between fixes the
# estimate holds its heading and coasts — good enough to watch, not good enough
# to navigate on. ekf_gps_imu_odom.sh is where that changes, once the track
# odometry is reverse-engineered.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

# The board is the only thing this powers up, so it is the only thing to put
# back. ugv_release runs from the trap below.
ugv_claim agent
trap ugv_release EXIT INT TERM

case "${1:-}" in
  -h|--help) sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

GUI=1; HOST=0; GUI_ARGS=()
for a in "$@"; do
  case "${a}" in
    --no-gui) GUI=0 ;;
    --host)   HOST=1 ;;
    --*)      GUI_ARGS+=("${a}") ;;   # --offline and friends belong to the map
    *)        die "unknown option: ${a}" ;;
  esac
done

if [ "${GUI}" = "1" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  warn "no display — running without the map"
  GUI=0
fi

if [ "${HOST}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros

ros2 pkg prefix robot_localization >/dev/null 2>&1 || die \
  "robot_localization is not available here.
       It ships in the image — drop --host, or:
           sudo apt install ros-\${ROS_DISTRO}-robot-localization"
ros2 pkg prefix ugv_localization >/dev/null 2>&1 \
  || die "ugv_localization is not built. Run: ./scripts/ugv.sh build"

# IMU + GNSS: the CUAV V6X (ugv_fcu) on the current vehicle; the STM32 board,
# through its micro-ROS agent, if that is what is plugged in. Same topics either way.
UGV_FCU_PID=""
if DEVICE="$(find_mcu)"; then
  heading "GNSS + IMU on ${DEVICE} (STM32)"
  ensure_agent "${DEVICE}" || die "could not get the board onto the ROS 2 graph"
else
  heading "GNSS + IMU from the CUAV V6X"
  ensure_fcu || die "no IMU/GNSS source: no V6X on USB (and no STM32 either)"
fi

step "fusing /ugv/gnss/fix and /ugv/imu/data"
step "out: /odometry/filtered  ·  /gps/filtered  ·  odom -> base_link"

ros2 launch ugv_localization ekf_gps_imu.launch.py &
EKF_PID=$!
# ugv_release LAST: a later trap replaces an earlier one rather than adding to
# it, so this one has to carry it.
trap 'kill ${EKF_PID} ${UGV_FCU_PID} 2>/dev/null || true; ugv_release' EXIT INT TERM

if [ "${GUI}" = "0" ]; then
  wait "${EKF_PID}"
  exit 0
fi

# The datum takes a few fixes to settle; opening the map before it does shows a
# vehicle at the origin of the world, which reads as a broken fix.
step "waiting for the first fused position"
for _ in $(seq 1 30); do
  sleep 1
  out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /gps/filtered && break
done

PY="$(find_python PyQt5)" || die "no python3 here can import PyQt5"
step "close the window to stop"
"${PY}" "${UGV_PROJECT}/tools/gui/gps_gui.py" "${GUI_ARGS[@]}"
