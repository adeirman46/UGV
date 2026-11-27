#!/usr/bin/env bash
# The VLM-guided terrain stack, in one command: V6X + LiDAR/FAST-LIO2 + camera + VLM/SAM 3.1 + terrain map + GCS bridge.
#
#   ./scripts/run/system/semantic_terrain.sh               all of it
#   ./scripts/run/system/semantic_terrain.sh --no-vlm      SAM 3.1 with the fixed labels (phase 3)
#   ./scripts/run/system/semantic_terrain.sh --geometry    LiDAR only, no camera semantics (phase 2)
#   ./scripts/run/system/semantic_terrain.sh --no-gcs      without the Android GCS -> Teensy bridge
#   ./scripts/run/system/semantic_terrain.sh --no-lio      FAST-LIO2 is not wanted (bench, no LiDAR)
#
#   out  /ugv/terrain/costmap    OccupancyGrid for Nav2 (0..99 graded, 100 lethal, -1 unknown)
#        /ugv/terrain/grid_map   every layer, for rviz (Add -> GridMap)
#        /ugv/semantics/overlay  what SAM 3.1 found, tinted by the VLM's risk
#        UDP to the Teensy       the GCS bridge: "stop" at 20 Hz until an operator drives
#
# What it starts, and what it leaves alone if it is already running:
#   FAST-LIO2   through fastlio2.sh: LiDAR in CustomMsg mode + odom -> body -> base_link
#   ugv_fcu     the V6X (skipped if /ugv/imu/data already has a publisher)
#   the rest    one launch: URDF, camera, VLM + SAM 3.1 nodes, terrain map, GCS bridge
# One Ctrl-C stops everything it started.
#
# Start the VLM SERVER first, on the host (./scripts/run/module/vlm.sh). Without
# it the stack still runs: SAM 3.1 keeps segmenting the fixed label set.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
case "${1:-}" in
  -h|--help) sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

LIO=1; launch_args=()
for a in "$@"; do
  case "${a}" in
    --no-vlm)    launch_args+=(use_vlm:=false) ;;
    --geometry)  launch_args+=(semantics:=false camera:=false) ;;
    --no-gcs)    launch_args+=(gcs:=false) ;;
    --no-camera) launch_args+=(camera:=false) ;;
    --no-lio)    LIO=0 ;;
    *)           die "unknown option: ${a}" ;;
  esac
done

if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi
source_ros
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"

for pkg in ugv_fcu ugv_semantics ugv_terrain ugv_gcs_bridge ugv_bringup; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || die "${pkg} is not built. Run: ./scripts/ugv.sh build"
done

heading "semantic terrain stack"

# ── 1. FAST-LIO2: odometry, the TF bridge, and the scan the map reads ───────
UGV_LIO_PID=""
if [ "${LIO}" = "1" ]; then
  ros2 pkg prefix fast_lio >/dev/null 2>&1 || die "FAST-LIO2 is not built.
       ./scripts/setup/assets/vendor_fastlio.sh && ./scripts/ugv.sh build
       or run without it:  $0 --no-lio"
  ensure_lio || warn "no odometry — the terrain map will stay empty until FAST-LIO2 runs"
fi

# ── 2. The V6X: IMU + GNSS, and MANUAL_CONTROL for the GCS bridge ──────────
UGV_FCU_PID=""
if ensure_fcu; then
  launch_args+=(fcu:=false)          # running now, here or elsewhere — not a second copy
else
  warn "no V6X: no IMU/GNSS, and the GCS bridge cannot reach the flight controller"
  launch_args+=(fcu:=false)
fi

# ── 3. One GCS bridge at a time: UDP 4210 has one owner ─────────────────────
if out_matches 'gcs_bridge_node' timeout 5 ros2 node list; then
  ok "a GCS bridge is already running — not starting another"
  launch_args+=(gcs:=false)
fi

# ── 4. Is the VLM server up? ────────────────────────────────────────────────
if curl -sf "http://127.0.0.1:${UGV_VLM_PORT:-8000}/v1/models" >/dev/null 2>&1; then
  ok "VLM server is answering"
else
  warn "no VLM server on :${UGV_VLM_PORT:-8000} — SAM 3.1 will use the fixed labels"
  step "start it on the host:  ./scripts/run/module/vlm.sh"
fi

trap 'kill ${UGV_FCU_PID:-} 2>/dev/null || true; stop_lio; stop_lidar' EXIT INT TERM
step "rviz: Fixed Frame odom; add Map /ugv/terrain/costmap and Image /ugv/semantics/overlay"
ros2 launch ugv_bringup semantic_terrain.launch.py "${launch_args[@]}"
