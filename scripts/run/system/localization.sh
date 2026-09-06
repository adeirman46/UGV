#!/usr/bin/env bash
# Node 1 and Node 2 — odometry, and where that odometry is on the earth.
#
#   ./scripts/run/system/localization.sh
#   ./scripts/run/system/localization.sh --no-gnss     indoors: odom only, no map frame
#   ./scripts/run/system/localization.sh --no-fastlio  odom comes from somewhere else
#   ./scripts/run/system/localization.sh --decimate 1  keep every point (default)
#   ./scripts/run/system/localization.sh --voxel 0.2   map resolution, metres
#
# ── Density ─────────────────────────────────────────────────────────────────
#
# Two knobs, and they do different things:
#
#   --decimate N   keep 1 point in N from each scan, BEFORE anything else.
#                  1 keeps all ~20 000; 3 throws away two thirds. The MID-360 is
#                  already sparse per frame by design, so decimating it again is
#                  usually the wrong economy — raise this only when the CPU
#                  cannot keep up.
#   --voxel M      the voxel edge the map is downsampled to, in metres. 0.2 is
#                  fine indoors and outdoors both; 0.5 is coarse enough to erase
#                  a kerb.
#
# Measured on this vehicle: decimate 3 + voxel 0.5 gave 667 points per
# registered scan and a stippled map; decimate 1 + voxel 0.2 gave 2 688 and a
# map you can see walls in.
#
# FAST-LIO2 gives odom -> base_link at 100 Hz from the LiDAR and ITS OWN IMU —
# 200 Hz, hardware-synchronised to the scan. robot_localization anchors that to
# the earth with the GNSS fix and publishes map -> odom.
#
# EXACTLY ONE PUBLISHER PER EDGE. Two is a TF conflict, and in rviz it looks like
# a vehicle vibrating in place rather than like a configuration error.
#
# WHAT IT NEEDS FIRST:
#   /livox/lidar and /livox/imu   ./scripts/run/module/lidar.sh
#   /ugv/gnss/fix                 ./scripts/run/module/uros.sh
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

FASTLIO=true; GNSS=true; DECIMATE=""; VOXEL=""
prev=""
for a in "$@"; do
  case "${prev}" in
    --decimate) DECIMATE="${a}"; prev=""; continue ;;
    --voxel)    VOXEL="${a}";    prev=""; continue ;;
  esac
  case "${a}" in
    --no-gnss)    GNSS=false ;;
    --no-fastlio) FASTLIO=false ;;
    --decimate)   prev="--decimate" ;;
    --voxel)      prev="--voxel" ;;
    -h|--help)    sed -n '2,40p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)            die "unknown option: ${a}" ;;
  esac
done
[ -n "${prev}" ] && die "${prev} needs a value"

# Passed to FAST-LIO2 as ros arguments, so the file stays the default and the
# command line is the override — not the other way round.
lio_overrides=()
[ -n "${DECIMATE}" ] && lio_overrides+=(-p "point_filter_num:=${DECIMATE}")
[ -n "${VOXEL}" ] && lio_overrides+=(-p "filter_size_surf:=${VOXEL}" \
                                     -p "filter_size_map:=${VOXEL}")

source_ros
ros2 pkg prefix ugv_localization >/dev/null 2>&1 \
  || die "ugv_localization is not built. Run: ./scripts/ugv.sh build"

if [ "${FASTLIO}" = "true" ] && ! ros2 pkg prefix fast_lio >/dev/null 2>&1; then
  die "FAST-LIO2 is not built.
       ./scripts/setup/assets/vendor_fastlio.sh   # once: clone and build it
       ./scripts/ugv.sh build
       or run without it:  ./scripts/run/system/localization.sh --no-fastlio"
fi

# A LiDAR that is not publishing is the commonest reason this comes up and does
# nothing, and FAST-LIO2 does not say so — it simply never emits an odometry.
if [ "${FASTLIO}" = "true" ]; then
  step "checking /livox/lidar is publishing"
  if ! timeout 6 ros2 topic echo /livox/lidar --once >/dev/null 2>&1; then
    warn "nothing on /livox/lidar — FAST-LIO2 will start and emit nothing"
    step "start the driver first:  ./scripts/run/module/lidar.sh --headless"
  else
    ok "point cloud is arriving"
  fi
fi

heading "localization"
step "TF: map -> odom -> base_link    ·    check it: ros2 run tf2_tools view_frames"
exec ros2 launch ugv_localization localization.launch.py \
  fastlio:="${FASTLIO}" gnss:="${GNSS}"
