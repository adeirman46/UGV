#!/usr/bin/env bash
# Stage E of the plan — costmaps, planner, controller.
#
#   ./scripts/run/system/navigation.sh
#   ./scripts/run/system/navigation.sh --no-autostart   bring the lifecycle up by hand
#
#   costmaps         /ugv/terrain/costmap (Stage D: elevation_mapping_cupy +
#                    the VLM/SAM 3.1 risk) + inflation
#   Smac Hybrid-A*   a path a skid-steer can drive (global)
#   MPPI on the GPU  50 Hz, DiffDrive, smooth v and omega (local)
#
# NAV2 DOES NOT TELL YOU CLEARLY when its inputs are missing: the lifecycle
# manager simply never reaches `active`, and the costmaps stay empty. So this
# checks the TF tree and the terrain costmap first, and says which one is absent.
#
# Send it somewhere:
#   ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \
#     '{header: {frame_id: map}, pose: {position: {x: 10.0, y: 0.0}}}'
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

AUTOSTART=true
for a in "$@"; do
  case "${a}" in
    --no-autostart) AUTOSTART=false ;;
    -h|--help)      sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)              die "unknown option: ${a}" ;;
  esac
done

source_ros
ros2 pkg prefix ugv_navigation >/dev/null 2>&1 \
  || die "ugv_navigation is not built. Run: ./scripts/ugv.sh build"
ros2 pkg prefix nav2_mppi_controller >/dev/null 2>&1 \
  || die "Nav2 is not installed. It is in the 'full' image profile:
       ./scripts/ugv.sh image"

# The two inputs Nav2 needs, named separately so the answer is one of them.
step "checking the transform tree"
if out_matches 'Translation' timeout 8 ros2 run tf2_ros tf2_echo map base_link; then
  ok "map -> base_link resolves"
else
  warn "map -> base_link does NOT resolve — Nav2 will never activate"
  step "start localization first:  ./scripts/run/system/localization.sh"
fi

step "checking /ugv/terrain/costmap"
timeout 6 ros2 topic echo /ugv/terrain/costmap --once >/dev/null 2>&1 \
  && ok "the terrain costmap is arriving" \
  || warn "nothing on /ugv/terrain/costmap — the costmaps will stay empty
       (start the map: ./scripts/run/system/terrain.sh)"

heading "navigation"
step "goal: ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped ..."
exec ros2 launch ugv_navigation navigation.launch.py autostart:="${AUTOSTART}"
