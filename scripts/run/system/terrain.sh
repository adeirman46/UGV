#!/usr/bin/env bash
# Stage D on its own: the semantic elevation map — elevation_mapping_cupy on the
# GPU, the LiDAR's elevation with the camera's risk in its semantic layer.
#
#   ./scripts/run/system/terrain.sh            the map (needs FAST-LIO2 up: fastlio2.sh)
#   ./scripts/run/system/terrain.sh --sim      on the simulator (forest.sh + fastlio2.sh --sim)
#   ./scripts/run/system/terrain.sh --check    NO HARDWARE: the node, fed the scan the
#                                              upside-down MID-360 on the rear hoop would
#                                              return and a risk image; PASS / FAIL
#   ./scripts/run/system/terrain.sh --test     the unit tests (GPU, the URDF)
#
#   in   /cloud_registered_body             FAST-LIO2's deskewed scan
#        /ugv/semantics/risk (+camera_info) SAM 3.1's per-pixel risk (sam3/semantic nodes)
#   out  /ugv/terrain/costmap               Nav2's StaticLayer: max(geometric, semantic)
#        /ugv/terrain/grid_map              every layer, for rviz (grid_map plugin)
#
# elevation_mapping_cupy is vendored at a pin
# (./scripts/setup/assets/vendor_elevation_mapping.sh) and used as a library:
# ugv/src/high_level/mapping/ugv_terrain/ugv_terrain/emc_map.py says what is
# its and what is ours, and why.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
MODE=run; SIM=false
for a in "$@"; do
  case "${a}" in
    --check)   MODE=check ;;
    --test)    MODE=test ;;
    --sim)     SIM=true ;;
    -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${a}" ;;
  esac
done

# CuPy, the GPU and ROS are in the container.
relay_to_container "${UGV_ARGV[@]}" || true

PKG="${UGV_PROJECT}/src/high_level/mapping/ugv_terrain"
[ -d "${UGV_PROJECT}/src/high_level/mapping/vendor/elevation_mapping_cupy" ] \
  || die "elevation_mapping_cupy is not vendored: ./scripts/setup/assets/vendor_elevation_mapping.sh"
python3 -c 'import cupy' 2>/dev/null \
  || die "no CuPy in this image: ./scripts/ugv.sh image   (docker/deps/install_elevation_mapping.sh)"

source_ros
ros2 pkg prefix ugv_terrain >/dev/null 2>&1 && ros2 pkg prefix elevation_mapping_cupy >/dev/null 2>&1 \
  || die "not built: ./scripts/ugv.sh build"

case "${MODE}" in
  test)
    heading "ugv_terrain tests"
    exec python3 -m pytest "${PKG}/test" -q -p no:cacheprovider ;;
  check)
    heading "the map, end to end, no hardware"
    step "a ray-cast scan from the URDF's MID-360 (upside down, rear hoop) + a risk image"
    exec python3 "${PKG}/test/e2e_rear_hoop.py" ;;
esac

heading "semantic elevation map (elevation_mapping_cupy)"
step "needs: FAST-LIO2 (./scripts/run/system/fastlio2.sh) — odom -> base_link and the scan"
step "risk:  ./scripts/run/system/semantic_terrain.sh starts the camera, VLM and SAM 3.1 with it"
step "watch: rviz, /ugv/terrain/grid_map (grid_map plugin) or /ugv/terrain/costmap"
exec ros2 launch ugv_terrain terrain.launch.py use_sim_time:="${SIM}"
