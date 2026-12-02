#!/usr/bin/env bash
# FAST-LIO2 — LiDAR-inertial odometry. Node 1.
#
#   ./scripts/run/system/fastlio2.sh                 odom -> base_link, and the map
#   ./scripts/run/system/fastlio2.sh --save-map      ...and write PCD/scans.pcd on exit
#   ./scripts/run/system/fastlio2.sh --decimate 2    keep 1 point in 2 (a Jetson budget)
#   ./scripts/run/system/fastlio2.sh --voxel 0.3     coarser map, less CPU
#   ./scripts/run/system/fastlio2.sh --no-gui        no rviz, for a vehicle  
#   ./scripts/run/system/fastlio2.sh --host          run outside the container
#   ./scripts/run/system/fastlio2.sh --sim           on ./scripts/run/sim/forest.sh's scans
#
# ── It needs CustomMsg ──────────────────────────────────────────────────────
#
# With lidar_type 1 (Livox) FAST-LIO2 accepts ONLY
# livox_ros_driver2/msg/CustomMsg. Point it at a PointCloud2 topic and it
# subscribes, reports nothing wrong, and produces no odometry — the type simply
# never matches. So start the sensor with:
#
#     ./scripts/run/module/lidar.sh --for-lio
#
# Everything downstream then consumes /cloud_registered, which IS PointCloud2
# and is deskewed, so nothing loses out.
#
# ── Density ─────────────────────────────────────────────────────────────────
#
#   --decimate N   keep 1 point in N from each scan, before anything else.
#   --voxel M      the voxel edge the map is downsampled to, in metres.
#
# Measured here: decimate 3 + voxel 0.5 gave 667 points per registered scan and
# a stippled map; decimate 1 + voxel 0.2 gave 2 688 and a map with walls in it.
#
# At 30 km/h (8.3 m/s) the binding constraint is LATENCY, not density: the
# vehicle covers 0.83 m between 10 Hz scans, so lowering the sensor rate to get
# fatter frames buys nothing and costs blind distance.
#
# Publishes  /Odometry, /cloud_registered, /path  and  the odom TF.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# The relay re-runs this script inside the container, so it needs the arguments
# EXACTLY as they arrived. Option parsing shifts them away, and a relay placed
# after it hands the container an empty command line — which surfaced as
# `malformed launch argument 'engine:='` rather than as a lost flag.
UGV_ARGV=("$@")

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim lidar
trap ugv_release EXIT INT TERM

case "${1:-}" in
  -h|--help) sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

DECIMATE=""; VOXEL=""; HOST=0; RVIZ=1; SAVE_MAP=0; SIM=0; prev=""
for a in "$@"; do
  case "${prev}" in
    --decimate) DECIMATE="${a}"; prev=""; continue ;;
    --voxel)    VOXEL="${a}";    prev=""; continue ;;
  esac
  case "${a}" in
    --decimate) prev="--decimate" ;;
    --voxel)    prev="--voxel" ;;
    --host)     HOST=1 ;;
    --save-map) SAVE_MAP=1 ;;
    --sim)      SIM=1 ;;
    --no-gui)   RVIZ=0 ;;
    --rviz)     RVIZ=1 ;;
    *)          die "unknown option: ${a}" ;;
  esac
done
[ -n "${prev}" ] && die "${prev} needs a value"

# No screen, no window. Over ssh this is the normal case, and failing would be
# worse than running headless.
if [ "${RVIZ}" = "1" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  RVIZ=0
fi

# Everything in the container by default: that is where the GPU, TensorRT and a
# consistent Python live, and it is what makes moving to a Jetson or a DGX a
# matter of picking a different image rather than reinstalling a laptop.
if [ "${HOST}" != "1" ]; then
  # Stay alive after the container exits, so the scan motor can be stopped.
  #
  # The driver holds the sensor's UDP ports until it dies, and `docker compose
  # run --rm` removes the container the instant it does — a trap INSIDE has no
  # window to run in. The host shell does, and the tool it needs is built here.
  if ! in_container && [ "${SIM}" != "1" ]; then
    UGV_RELAY_KEEP_SHELL=1 relay_to_container "${UGV_ARGV[@]}" || true
    ugv_lidar_standby && ok "the scan motor is stopped" \
      || warn "the scan motor may still be spinning — ./scripts/run/module/lidar.sh --standby"
    exit 0
  fi
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros

ros2 pkg prefix fast_lio >/dev/null 2>&1 \
  || die "fast_lio is not built. Run: ./scripts/ugv.sh build"

CFG="${UGV_HIGH_LEVEL}/localization/ugv_localization/config/fastlio_mid360.yaml"
LAUNCH_EXTRA=()
if [ "${SIM}" = "1" ]; then
  # The simulator publishes /livox/lidar (PointCloud2) and /livox/imu itself,
  # so the driver must NOT run. Its cloud has no per-point `time`, and
  # FAST-LIO2's handler does not merely warn about that — PCL prints "Failed to
  # find match for field 'time'" and the process dies on SIGABRT. This adds one,
  # reconstructed from each point's azimuth, on /livox/lidar_timed.
  CFG="${UGV_HIGH_LEVEL}/localization/ugv_localization/config/fastlio_sim.yaml"
  LAUNCH_EXTRA=(use_sim_time:=true)
  python3 "${UGV_PROJECT}/tools/sim/add_point_time.py" --ros-args \
    -p input:=/livox/lidar -p output:=/livox/lidar_timed -p use_sim_time:=true >/dev/null 2>&1 &
  TIMER_PID=$!
  step "waiting for the simulator's scan (./scripts/run/sim/forest.sh)"
  for _ in $(seq 1 30); do
    out_matches 'Publisher count: [1-9]' timeout 2 ros2 topic info /livox/lidar_timed && break
    sleep 1
  done
fi
[ -f "${CFG}" ] || die "missing ${CFG}"

# Start the sensor, do not lecture about it. FAST-LIO2 cannot work without the
# LiDAR in CustomMsg mode, so getting it there is this script's job — including
# restarting a driver that is up in the other format.
if [ "${SIM}" != "1" ]; then
  ensure_lidar --for-lio || die "could not get the LiDAR streaming CustomMsg"
fi

heading "FAST-LIO2"
step "odom -> base_link, /Odometry and /cloud_registered at 10 Hz"
[ -n "${DECIMATE}" ] && step "keeping 1 point in ${DECIMATE}" || true
[ -n "${VOXEL}" ] && step "map voxel ${VOXEL} m" || true

# Overrides go into a COPY of the config (lio_config, below), not onto the
# command line: `ros2 launch` takes launch arguments, not parameters, and its
# `-p` is --print. They used to be passed that way and were never applied.
OVR=()
[ -n "${DECIMATE}" ] && OVR+=("point_filter_num=${DECIMATE}") || true
[ -n "${VOXEL}" ] && OVR+=("filter_size_surf=${VOXEL}" "filter_size_map=${VOXEL}") || true

lio_config() {
  [ "${#OVR[@]}" -gt 0 ] || { echo "${CFG}"; return 0; }
  local out
  out="$(mktemp /tmp/ugv_fastlio.XXXX.yaml)"
  python3 - "${CFG}" "${out}" "${OVR[@]}" <<'PY' || die "could not write ${out}"
import sys, yaml
src, dst, *pairs = sys.argv[1:]
doc = yaml.safe_load(open(src))
params = doc["/**"]["ros__parameters"]
for pair in pairs:
    key, value = pair.split("=", 1)
    *path, leaf = key.split(".")
    node = params
    for k in path:
        node = node.setdefault(k, {})
    node[leaf] = yaml.safe_load(value)
yaml.safe_dump(doc, open(dst, "w"), sort_keys=False)
PY
  echo "${out}"
}

# ── The frames FAST-LIO2 will not name ──────────────────────────────────────
#
# It publishes camera_init -> body, and both names are hardcoded in
# laserMapping.cpp: no parameter renames them. Nav2, the costmaps and every TF
# lookup in this repo want odom -> base_link. start_lio_bridge (scripts/lib/
# common.sh) ties the two together with two static transforms computed from the
# URDF — the MID-360 upside down on the rear hoop, its IMU (`body`) 4.4 cm from
# its optical centre — so moving the sensor is one edit in ugv.urdf.xacro:
#
#     odom -> camera_init   the IMU's pose at the start, from the ground under the
#                           vehicle. Identity would put odom in the air, and every
#                           height in the costmap is measured in odom.
#     body -> base_link     the IMU's pose on the vehicle, inverted.
start_tf_bridge() {
  start_lio_bridge || die "no TF bridge, so no odom -> base_link: fix the URDF first"
}

stop_tf_bridge() {
  stop_lio_bridge
}

# ── Saving the map ──────────────────────────────────────────────────────────
#
# FAST-LIO2 accumulates the registered cloud in memory and writes it to
# ${ROOT_DIR}/PCD/scans.pcd — ROOT_DIR being the vendored source directory,
# fixed at compile time. That path is inside the repo and bind-mounted, so the
# file lands on the host where you can reach it.
#
# It writes ONLY on a clean shutdown, or when the map_save service is called.
# SIGKILL loses the whole drive. The trap below therefore sends INT and waits.
#
# Upstream's own comment warns this "may lead to memory crash": every scan is
# appended to one cloud. At 10 Hz over an hour that is real memory, so bank the
# map every few minutes on a long drive rather than trusting one write at the
# end of it.
MAP_DIR="${UGV_REPO}/outputs/map_pcd"

# FAST_LIO writes through TWO paths and only one of them is configurable.
#
#   the map_save service  ->  map_file_path, a parameter, set below
#   shutdown              ->  ROOT_DIR + "PCD/scans.pcd", compiled in
#
# ROOT_DIR is the vendored source directory, fixed at build time, so the second
# path cannot be moved by any parameter. A symlink moves it instead: the node
# writes where it always did, and the file lands in outputs/ with everything
# else a run produces.
VENDOR_PCD="${UGV_PROJECT}/src/high_level/localization/vendor/FAST_LIO/PCD"

if [ "${SAVE_MAP}" = "1" ]; then
  mkdir -p "${MAP_DIR}"
  if [ ! -L "${VENDOR_PCD}" ]; then
    rm -rf "${VENDOR_PCD}"
    ln -s "${MAP_DIR}" "${VENDOR_PCD}" 2>/dev/null \
      || warn "could not link ${VENDOR_PCD} — the map will land in the vendor tree"
  fi
  OVR+=("pcd_save.pcd_save_en=true" "map_file_path=${MAP_DIR}/scans.pcd")
  step "map: outputs/map_pcd/scans.pcd"
  step "written when this stops CLEANLY — Ctrl-C, not kill -9"
  step "to bank it mid-drive, from another terminal:"
  step "   ./scripts/ugv.sh bash -lc \"ros2 service call /map_save std_srvs/srv/Trigger\""
fi

args=(config_file:="$(lio_config)" rviz:=false "${LAUNCH_EXTRA[@]}")
[ "${#OVR[@]}" -gt 0 ] && step "config overrides: ${OVR[*]}" || true

if [ "${RVIZ}" = "1" ]; then
  # FAST-LIO2's own config, NOT the sensor's. Its map lives in camera_init, a
  # frame that exists only while this node runs; the standalone lidar config is
  # anchored to lidar_link and would drop every cloud here.
  RV="$(ros2 pkg prefix ugv_localization 2>/dev/null)/share/ugv_localization/config/fastlio2.rviz"
  [ -f "${RV}" ] || die "missing ${RV} — run ./scripts/ugv.sh build"
  start_tf_bridge
  ros2 launch fast_lio mapping.launch.py "${args[@]}" &
  LIO_PID=$!
  # ugv_release LAST, always. A later `trap` REPLACES an earlier one — it does
# not add to it — so every trap in this file has to carry it, or the module
# this script powered up keeps drawing current after the program is gone.
# INT and a wait, not a bare kill: FAST-LIO2 writes the map in its shutdown
# path, and killing it outright discards the entire drive silently.
trap 'kill -INT ${LIO_PID} 2>/dev/null || true; wait ${LIO_PID} 2>/dev/null || true; stop_tf_bridge; [ -n "${TIMER_PID:-}" ] && kill ${TIMER_PID} 2>/dev/null; stop_lidar; ugv_release' EXIT INT TERM
  step "waiting for the first odometry"
  for _ in $(seq 1 40); do
    sleep 1
    out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /Odometry && break
  done
  step "close rviz to stop"
  ugv_gl_offload
  rviz2 -d "${RV}"
  exit 0
fi

# NOT exec: that replaces this shell and the exit trap with it, and the scan
# motor would keep turning after the process is gone.
trap 'stop_tf_bridge; [ -n "${TIMER_PID:-}" ] && kill ${TIMER_PID} 2>/dev/null; stop_lidar; ugv_release' EXIT INT TERM
start_tf_bridge
ros2 launch fast_lio mapping.launch.py "${args[@]}"
