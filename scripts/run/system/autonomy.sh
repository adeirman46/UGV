#!/usr/bin/env bash
# The whole vehicle. Eight stages, one command.
#
#   ./scripts/run/system/autonomy.sh
#   ./scripts/run/system/autonomy.sh --no-vlm         SAM 3.1 with the fixed labels
#   ./scripts/run/system/autonomy.sh --no-semantics   LiDAR geometry only
#   ./scripts/run/system/autonomy.sh --check          what is missing, and stop
#
#   1  FAST-LIO2            LiDAR + its own IMU  ->  odom -> base_link, 100 Hz
#   2  robot_localization   + GNSS + V6X yaw     ->  map -> odom
#   3  STVL voxel layer     LiDAR obstacles in 3-D
#   4  VLM + SAM 3.1        camera -> terrain labels and risk -> /ugv/semantics/risk
#   5  terrain map          elevation + that risk  ->  /ugv/terrain/costmap
#   6  Nav2 costmap 2-D     both layers, logical MAX
#   7  Smac Hybrid-A*       a path a skid-steer can drive
#   8  MPPI on the GPU      50 Hz, smooth v and omega
#
# The VLM server first, on the host: ./scripts/run/module/vlm.sh
#
# ── Do not start here on a new vehicle ──────────────────────────────────────
#
# Bring the stages up ONE AT A TIME first. A fault in an eight-node launch has
# eight suspects; the same fault in `./scripts/run/system/localization.sh` has one.
#
#   ./scripts/run/module/uros.sh            the board
#   ./scripts/run/module/lidar.sh           the LiDAR
#   ./scripts/run/system/localization.sh    nodes 1-2   ← does the TF tree resolve?
#   ./scripts/run/module/sam3.sh            stage 4     ← does the VLM name the terrain, SAM find it?
#   ./scripts/run/system/semantic_terrain.sh   4-5      ← is the terrain costmap sensible?
#   ./scripts/run/system/navigation.sh      nodes 3,6-8 ← does it plan?
#   ./scripts/run/system/autonomy.sh        all of it
#
# THE E-STOP IS ALWAYS AVAILABLE and does not go through any of this:
#   ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

CHECK=0
ARGS=(lidar:=true camera:=true localization:=true semantics:=true navigation:=true)
while [ $# -gt 0 ]; do
  case "${1}" in
    --no-lidar)        ARGS+=(lidar:=false) ;;
    --no-camera)       ARGS+=(camera:=false semantics:=false) ;;
    --no-localization) ARGS+=(localization:=false) ;;
    --no-semantics)    ARGS+=(semantics:=false) ;;
    --no-vlm)          ARGS+=(use_vlm:=false) ;;
    --no-navigation)   ARGS+=(navigation:=false) ;;
    --can)             ARGS+=(can:=true) ;;
    --check)           CHECK=1 ;;
    -h|--help)         sed -n '2,34p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)                 die "unknown option: ${1}" ;;
  esac
  shift
done

source_ros

# ── What is actually here? ──────────────────────────────────────────────────
#
# Every stage checked separately, and NOTHING is fatal on its own — the launch
# can run without the semantics, or without the LiDAR, and saying which parts are
# missing is more useful than refusing to start.
heading "what is available"
missing=0
check_pkg() {
  if ros2 pkg prefix "${1}" >/dev/null 2>&1; then
    ok "${1}"
  else
    warn "${1} — ${2}"
    missing=$((missing + 1))
  fi
}
check_pkg ugv_lidar        "./scripts/setup/assets/vendor_livox.sh && ./scripts/ugv.sh build"
check_pkg ugv_camera       "./scripts/ugv.sh build"
check_pkg ugv_localization "./scripts/ugv.sh build"
check_pkg fast_lio         "./scripts/setup/assets/vendor_fastlio.sh && ./scripts/ugv.sh build"
check_pkg ugv_semantics    "./scripts/ugv.sh build"
check_pkg ugv_terrain      "./scripts/ugv.sh build"
check_pkg ugv_navigation   "./scripts/ugv.sh build"
check_pkg nav2_mppi_controller "Nav2 — in the 'full' image: ./scripts/ugv.sh image"
check_pkg robot_localization   "apt install ros-\${ROS_DISTRO}-robot-localization"

echo
heading "what is publishing"
for t in /livox/lidar /ugv/imu/data /ugv/gnss/fix /ugv/cam/front/image_raw; do
  if timeout 4 ros2 topic echo "${t}" --once >/dev/null 2>&1; then
    ok "${t}"
  else
    warn "${t} — nothing yet"
  fi
done

if [ "${CHECK}" = "1" ]; then
  echo
  [ "${missing}" = "0" ] && ok "everything is built" \
    || warn "${missing} package(s) missing — the stages above say how"
  exit 0
fi

curl -sf http://127.0.0.1:8000/v1/models >/dev/null 2>&1 \
  || warn "no VLM server — SAM 3.1 will use the fixed labels (./scripts/run/module/vlm.sh starts it)"

echo
heading "autonomy — all eight stages"
step "goal:  ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \\"
step "         '{header: {frame_id: map}, pose: {position: {x: 10.0, y: 0.0}}}'"
step "stop:  ros2 topic pub --once /ugv/estop std_msgs/Bool \"{data: true}\""
step "watch: ./scripts/run/inspect/rviz.sh   on the laptop"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"      # SAM 3.1 from the cache, never a download
exec ros2 launch ugv_bringup autonomy.launch.py "${ARGS[@]}"
