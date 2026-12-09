#!/usr/bin/env bash
# The VLM-guided terrain stack, in one command: V6X + LiDAR/FAST-LIO2 + camera + VLM/SAM 3.1 + terrain map + GCS bridge.
#
#   ./scripts/run/system/semantic_terrain.sh               all of it, and rviz
#   ./scripts/run/system/semantic_terrain.sh --no-vlm      SAM 3.1 with the fixed labels (phase 3)
#   ./scripts/run/system/semantic_terrain.sh --geometry    LiDAR only, no camera semantics (phase 2)
#   ./scripts/run/system/semantic_terrain.sh --no-gcs      without the Android GCS -> Teensy bridge
#   ./scripts/run/system/semantic_terrain.sh --no-lio      FAST-LIO2 is not wanted (bench, no LiDAR)
#   ./scripts/run/system/semantic_terrain.sh --device X    the front camera: an index or a path
#                                                          (default: the first, by its by-id name)
#   ./scripts/run/system/semantic_terrain.sh --no-gui      no rviz (on the vehicle, over ssh)
#
#   out  /ugv/terrain/costmap    OccupancyGrid for Nav2 (0..99 graded, 100 lethal, -1 unknown)
#        /ugv/terrain/grid_map   every layer; rviz draws elevation coloured by risk
#        /ugv/semantics/overlay  what SAM 3.1 found, tinted by the VLM's risk
#        UDP to the Teensy       the GCS bridge: "stop" at 20 Hz until an operator drives
#
# What it starts, and what it leaves alone if it is already running:
#   FAST-LIO2   through fastlio2.sh: LiDAR in CustomMsg mode + odom -> body -> base_link
#   ugv_fcu     the V6X (skipped if /ugv/imu/data already has a publisher)
#   the rest    one launch: URDF, camera, VLM + SAM 3.1 nodes, terrain map, GCS bridge,
#               and rviz on ugv_bringup/config/semantic_terrain.rviz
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
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

LIO=1; GUI=1; CAMERA=1; DEV=""; prev=""; launch_args=()
for a in "$@"; do
  if [ "${prev}" = "--device" ]; then DEV="${a}"; prev=""; continue; fi
  case "${a}" in
    --no-vlm)    launch_args+=(use_vlm:=false) ;;
    --geometry)  launch_args+=(semantics:=false camera:=false); CAMERA=0 ;;
    --no-gcs)    launch_args+=(gcs:=false) ;;
    --no-camera) launch_args+=(camera:=false); CAMERA=0 ;;
    --no-lio)    LIO=0 ;;
    --device)    prev="--device" ;;
    --no-gui)    GUI=0 ;;
    *)           die "unknown option: ${a}" ;;
  esac
done
[ -z "${prev}" ] || die "${prev} needs a value"

# One streamer per camera. If something on the host already holds it (sam3.sh
# --live, camera.sh), the stack's capture node can only retry until it is let
# go — say so now rather than leave an overlay that never comes.
if ! in_container && [ "${CAMERA}" = "1" ] && command -v fuser >/dev/null 2>&1; then
  _cam="$(camera_device "${DEV}" 2>/dev/null || true)"
  if [ -n "${_cam}" ] && fuser "$(readlink -f "${_cam}")" >/dev/null 2>&1; then
    warn "$(camera_label "${_cam}") is in use by another program"
    step "close it (sam3.sh --live, camera.sh, ...): the camera node takes it over when it is free"
  fi
fi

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
  # --no-gui: the rviz below shows FAST-LIO2's scan and path too. Its own
  # window would be a second one, and closing it would stop the odometry.
  ensure_lio --no-gui || warn "no odometry — the terrain map will stay empty until FAST-LIO2 runs"
fi

# ── 2. The V6X: IMU + GNSS (read only) ──────────────────────────────────────
UGV_FCU_PID=""
if ensure_fcu; then
  launch_args+=(fcu:=false)          # running now, here or elsewhere — not a second copy
else
  warn "no V6X: no IMU/GNSS"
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

# ── 5. The front camera, by a name that survives a replug ───────────────────
# /dev/v4l/by-id: a UVC camera that drops off USB (a marginal cable, a reset)
# comes back as ANOTHER /dev/videoN; the capture node reopens it by this name.
if [ "${CAMERA}" = "1" ]; then
  if CAM="$(camera_device "${DEV}")"; then
    ok "camera: $(camera_label "${CAM}")"
    launch_args+=(camera_device:="${CAM}")
  elif [ -n "${DEV}" ]; then
    die "no camera at ${DEV} (ls /dev/video* /dev/v4l/by-id)"
  else
    warn "no camera found — the semantic layer stays empty until one is plugged in"
  fi
fi

# ── 6. rviz: the terrain coloured by risk, the overlay in a corner ──────────
if [ "${GUI}" = "1" ] && { [ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ]; }; then
  ugv_gl_offload
  launch_args+=(rviz:=true)
  step "rviz: height = elevation (LiDAR), colour = risk (camera); tick Cost for the final cost"
else
  step "no rviz. Elsewhere: rviz2 -d \$(ros2 pkg prefix ugv_bringup)/share/ugv_bringup/config/semantic_terrain.rviz"
fi

trap 'kill ${UGV_FCU_PID:-} 2>/dev/null || true; stop_lio; stop_lidar' EXIT INT TERM
ros2 launch ugv_bringup semantic_terrain.launch.py "${launch_args[@]}"
