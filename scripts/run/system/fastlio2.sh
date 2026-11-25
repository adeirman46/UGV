#!/usr/bin/env bash
# FAST-LIO2 — LiDAR-inertial odometry. Node 1.
#
#   ./scripts/run/system/fastlio2.sh                 odom -> base_link, and the map
#   ./scripts/run/system/fastlio2.sh --save-map      ...and write PCD/scans.pcd on exit
#   ./scripts/run/system/fastlio2.sh --decimate 2    keep 1 point in 2 (a Jetson budget)
#   ./scripts/run/system/fastlio2.sh --voxel 0.3     coarser map, less CPU
#   ./scripts/run/system/fastlio2.sh --no-gui        no rviz, for a vehicle  
#   ./scripts/run/system/fastlio2.sh --host          run outside the container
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

DECIMATE=""; VOXEL=""; HOST=0; RVIZ=1; SAVE_MAP=0; prev=""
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
  if ! in_container; then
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
[ -f "${CFG}" ] || die "missing ${CFG}"

# Start the sensor, do not lecture about it. FAST-LIO2 cannot work without the
# LiDAR in CustomMsg mode, so getting it there is this script's job — including
# restarting a driver that is up in the other format.
ensure_lidar --for-lio || die "could not get the LiDAR streaming CustomMsg"

heading "FAST-LIO2"
step "odom -> base_link, /Odometry and /cloud_registered at 10 Hz"
[ -n "${DECIMATE}" ] && step "keeping 1 point in ${DECIMATE}" || true
[ -n "${VOXEL}" ] && step "map voxel ${VOXEL} m" || true

args=(config_file:="${CFG}" rviz:=false)
[ -n "${DECIMATE}" ] && args+=(-p "point_filter_num:=${DECIMATE}") || true
[ -n "${VOXEL}" ] && args+=(-p "filter_size_surf:=${VOXEL}" \
                            -p "filter_size_map:=${VOXEL}") || true

# ── The frames FAST-LIO2 will not name ──────────────────────────────────────
#
# It publishes camera_init -> body, and both names are hardcoded in
# laserMapping.cpp: no parameter renames them. Nav2, the costmaps and every TF
# lookup in this repo want odom -> base_link.
#
# Two static transforms bridge it, and no code:
#
#     odom -> camera_init   (0.915, 0, 1.089). camera_init is where the LiDAR
#                           was when FAST-LIO2 started — 0.915 m ahead of
#                           base_link and 1.089 m above the ground. odom's
#                           origin is where the VEHICLE started, on the ground
#                           (REP-105), so the two differ by exactly the LiDAR's
#                           mounting position from the URDF.
#
#                           This was identity, which put odom 1.089 m in the
#                           air. Every height in the costmap is measured in
#                           odom, so the STVL window "0.2 to 1.8 m" meant 1.29 to
#                           2.89 m above the ground: the camera's obstacle cells,
#                           which lie on the ground, were all below it, and so
#                           was anything shorter than a person.
#     body -> base_link     the inverse of base_link -> livox_frame from the
#                           URDF, because `body` is where FAST-LIO2 puts the
#                           sensor and base_link is where the vehicle is.
#
# Chain: odom -> camera_init -> body -> base_link -> every sensor. base_link is
# the URDF root precisely so this can attach; if base_footprint were still its
# parent, base_link would have two and tf2 would answer with silence.
#
# `body` is the MID-360's IMU, a few millimetres from the optical centre. The
# datasheet extrinsic in fastlio_mid360.yaml covers that offset; this uses the
# URDF's LiDAR pose, which is the same point to within that error.
start_tf_bridge() {
  ros2 run tf2_ros static_transform_publisher \
    --x 0.915 --y 0 --z 1.089 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id odom --child-frame-id camera_init >/dev/null 2>&1 &
  TF_ODOM_PID=$!
  ros2 run tf2_ros static_transform_publisher \
    --x -0.915 --y 0 --z -0.940 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id body --child-frame-id base_link >/dev/null 2>&1 &
  TF_BASE_PID=$!
  step "TF: odom -> camera_init -> body -> base_link"
}

stop_tf_bridge() {
  kill ${TF_ODOM_PID:-} ${TF_BASE_PID:-} 2>/dev/null || true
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
  args+=(-p "pcd_save.pcd_save_en:=true"
         -p "map_file_path:=${MAP_DIR}/scans.pcd")
  step "map: outputs/map_pcd/scans.pcd"
  step "written when this stops CLEANLY — Ctrl-C, not kill -9"
  step "to bank it mid-drive, from another terminal:"
  step "   ./scripts/ugv.sh bash -lc \"ros2 service call /map_save std_srvs/srv/Trigger\""
fi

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
trap 'kill -INT ${LIO_PID} 2>/dev/null || true; wait ${LIO_PID} 2>/dev/null || true; stop_tf_bridge; stop_lidar; ugv_release' EXIT INT TERM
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
trap 'stop_tf_bridge; stop_lidar; ugv_release' EXIT INT TERM
start_tf_bridge
ros2 launch fast_lio mapping.launch.py "${args[@]}"
