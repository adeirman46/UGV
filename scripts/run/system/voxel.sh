#!/usr/bin/env bash
# The 3-D occupancy the vehicle plans against — LiDAR and camera in ONE grid.
#
#   ./scripts/run/system/voxel.sh                    everything, with rviz
#   ./scripts/run/system/voxel.sh --devices 0,2      which cameras
#   ./scripts/run/system/voxel.sh --no-gui           headless, on the vehicle
#   ./scripts/run/system/voxel.sh --no-lio           static test: no odometry, no motion
#   ./scripts/run/system/voxel.sh --sim              against sim/forest.sh
#   ./scripts/run/system/voxel.sh --save-map         survey: keep every voxel, bank it
#   ./scripts/run/system/voxel.sh --save-map --every 60
#
# ── What this actually is ───────────────────────────────────────────────────
#
# The Spatio-Temporal Voxel Layer keeps a 3-D grid of 10 cm voxels around the
# vehicle and decays each one that has not been seen for voxel_decay seconds.
# Nav2 flattens it to the 2-D costmap the planner uses. That flattening is why
# the voxel grid has to be RIGHT: by the time a mistake reaches the planner it
# is a cost value with no history and no way to ask where it came from.
#
# BOTH sensors feed the same grid. They used to be separate layers combined by
# MAX, which works until they disagree about how long a cell stays lethal —
# STVL decays a voxel on a timer, an ObstacleLayer clears only on raytrace, so
# a branch the camera saw once outlived the LiDAR pass that cleared it.
#
#   /livox/lidar             0.2 .. 1.8 m    ground excluded, mast height kept
#   /camera_costmap_layer    0.0 .. 2.0 m    the projection IS the ground
#
# ── The chain, and where it breaks ──────────────────────────────────────────
#
#   1  LiDAR driver          /livox/lidar, /livox/imu
#   2  FAST-LIO2             camera_init -> body, and the TF bridge to odom
#   3  cameras + SegFormer   /ugv/segmentation/mask
#   4  ground projection     /camera_costmap_layer, obstacle cells in base_link
#   5  costmap + STVL        the voxel grid, published as a MarkerArray
#
# Every one of those can fail silently. --no-lio drops 1 and 2 so the rest can
# be tested on a desk with nothing but a webcam.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

# Camera 2, not 0. On this machine /dev/video0 is the laptop's own webcam and
# /dev/video2 the C920 that is on the vehicle, so the old default put a view of
# the operator's desk into the costmap. The index is the KERNEL's numbering and
# can move when cameras are replugged, which is why it is checked below rather
# than trusted.
DEVICES="2"; GUI=1; LIO=1; SAVE_MAP=0; MAP_EVERY=120; SIM=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --devices) DEVICES="${2:?--devices needs a list, e.g. 0,2}"; shift ;;
    --no-gui)  GUI=0 ;;
    --no-lio)  LIO=0 ;;
    --sim)     SIM=1 ;;
    --save-map) SAVE_MAP=1 ;;
    --every)    MAP_EVERY="${2:?--every needs seconds}"; shift ;;
    -h|--help) sed -n '2,38p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros

# ── Which LiDAR cloud the grid reads ────────────────────────────────────────
#
# /cloud_registered_body under FAST-LIO2, /livox/lidar otherwise.
#
# nav2.yaml names /livox/lidar, and on the real sensor under FAST-LIO2 that topic
# is livox_ros_driver2/CustomMsg — FAST-LIO2 needs that format and the driver
# publishes one format at a time. STVL subscribes PointCloud2. Two types on one
# name are never matched, so the layer received nothing, forever, and said only
#
#   /livox/lidar buffer updated in 72.70s, it should be updated every 0.30s
#
# once per update cycle. The body-frame scan is a PointCloud2, motion-corrected,
# in the sensor's own frame. The simulator is the exception: its /livox/lidar is
# a genuine PointCloud2 from the gz bridge, and it has no body-frame scan to
# offer until FAST-LIO2 is up.
if [ "${LIO}" = "1" ] && [ "${SIM}" != "1" ]; then
  LIDAR_TOPIC="/cloud_registered_body"
else
  LIDAR_TOPIC="/livox/lidar"
fi

ros2 pkg prefix spatio_temporal_voxel_layer >/dev/null 2>&1 \
  || die "spatio_temporal_voxel_layer is missing. Rebuild the image: ./scripts/ugv.sh image"
NAV_CFG="$(ros2 pkg prefix ugv_navigation 2>/dev/null)/share/ugv_navigation/config/nav2.yaml"
[ -f "${NAV_CFG}" ] || die "ugv_navigation is not built. Run: ./scripts/ugv.sh build"

heading "3-D occupancy"

# ── Saving the voxel map ────────────────────────────────────────────────────
#
# STVL exposes a `save_grid` service: a file name in, an OpenVDB .vdb out. That
# is the whole mechanism — there is no periodic writer inside the layer.
#
# mapping_mode goes with it. Normally a voxel decays after voxel_decay seconds
# of not being seen, which is right for driving: the world behind you is not
# evidence. While MAPPING that is exactly wrong — drive a loop and the start of
# it has already faded before you return. mapping_mode keeps every voxel.
#
# The cost is memory that only grows, so this is a mode you turn on for a survey
# and off again, not something to leave running.
MAP_DIR="${UGV_REPO}/outputs/map_voxel"
MAP_PID=""

save_voxels() {
  local out="${MAP_DIR}/voxels_$(date +%Y%m%d_%H%M%S)"

  # The .vdb, for reloading a grid into STVL.
  ros2 service call /costmap/costmap/save_grid \
    spatio_temporal_voxel_layer/srv/SaveGrid "{file_name: '${out}'}" \
    >/dev/null 2>&1 && ok "saved $(basename "${out}").vdb" \
                    || warn "save_grid did not answer"

  # And a .pcd of the same grid, for LOOKING at it. This image ships libopenvdb
  # but no vdb_print, no vdb_view and no Python bindings, so nothing here can
  # open the .vdb. The marker cubes' centres are the occupied voxels, and a PCD
  # of them opens in map.sh beside the LiDAR cloud — which is where the two get
  # compared.
  python3 "${UGV_PROJECT}/tools/nav/voxel_to_pcd.py" "${out}" --timeout 8 \
    >/dev/null 2>&1 && ok "saved $(basename "${out}").pcd" \
                    || warn "no voxels to write yet"
}

# Everything dies together. A costmap left running holds the LiDAR's ports and
# the cameras, and the next run then fights it for both.
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for (( i=${#PIDS[@]}-1 ; i>=0 ; i-- )); do kill "${PIDS[i]}" 2>/dev/null || true; done
  # Bank the map BEFORE tearing anything down: save_grid needs the costmap node
  # it is asking, and by the time the kills have run there is nobody to ask.
  [ "${SAVE_MAP:-0}" = "1" ] && save_voxels || true
  kill "${MAP_PID:-}" 2>/dev/null || true
  wait 2>/dev/null || true
  rm -f "${CM_YAML:-}" "${RV_TMP:-}" 2>/dev/null || true
  stop_lidar 2>/dev/null || true
  ugv_release 2>/dev/null || true
}
trap cleanup INT TERM EXIT

# ── 1-2. LiDAR and odometry ─────────────────────────────────────────────────
if [ "${LIO}" = "1" ]; then
  if [ "${SIM}" = "1" ]; then
    # The simulator already publishes /livox/lidar and /livox/imu, so the
    # driver must NOT run: ensure_lidar would go looking for a sensor on
    # 192.168.1.125 and fail on a machine that has none.
    step "FAST-LIO2 on the simulator's scans"

    # The simulated cloud has no `time` field, and FAST-LIO2's VELO16 handler
    # does not merely warn about that — PCL prints "Failed to find match for
    # field 'time'" and the process dies on SIGABRT with `free(): invalid size`.
    # This adds one, reconstructed from each point's azimuth.
    python3 "${UGV_PROJECT}/tools/sim/add_point_time.py" --ros-args \
      -p input:=/livox/lidar -p output:=/livox/lidar_timed \
      -p use_sim_time:=true >/dev/null 2>&1 &
    PIDS+=("$!")
    for _ in $(seq 1 20); do
      out_matches 'Publisher count: [1-9]' timeout 2 \
        ros2 topic info /livox/lidar_timed && break
      sleep 1
    done

    CFG="${UGV_HIGH_LEVEL}/localization/ugv_localization/config/fastlio_sim.yaml"
    ros2 launch fast_lio mapping.launch.py \
      config_file:="${CFG}" use_sim_time:=true &
    PIDS+=("$!")
    # (0.915, 0, 1.089), not identity: the same bridge as fastlio2.sh, and the
    # note there says why. camera_init is the LiDAR's starting pose; odom is the
    # vehicle's, on the ground.
    ros2 run tf2_ros static_transform_publisher \
      --x 0.915 --y 0 --z 1.089 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id odom --child-frame-id camera_init >/dev/null 2>&1 &
    PIDS+=("$!")
    ros2 run tf2_ros static_transform_publisher \
      --x -0.915 --y 0 --z -0.940 --qx 0 --qy 0 --qz 0 --qw 1 \
      --frame-id body --child-frame-id base_link >/dev/null 2>&1 &
    PIDS+=("$!")
  else
    step "LiDAR and FAST-LIO2"
    HOST=1 "${UGV_REPO}/scripts/run/system/fastlio2.sh" --no-gui &
    PIDS+=("$!")
    # The URDF too. fastlio2.sh bridges odom -> base_link and stops there, so
    # nothing published base_link -> livox_frame / front_camera, and rviz's
    # RobotModel display had no /robot_description to draw. Primitives, not the
    # CAD mesh: this is a debugging view, and 800 000 triangles is not.
    ros2 run robot_state_publisher robot_state_publisher \
      --ros-args -p robot_description:="$(xacro "$(ros2 pkg prefix ugv_description)/share/ugv_description/urdf/ugv.urdf.xacro")" \
      >/dev/null 2>&1 &
    PIDS+=("$!")
  fi
  step "waiting for odom -> base_link"
  ok_tf=0
  for _ in $(seq 1 60); do
    if out_matches 'Translation' timeout 2 \
         ros2 run tf2_ros tf2_echo odom base_link; then ok_tf=1; break; fi
    sleep 1
  done
  [ "${ok_tf}" = "1" ] && ok "odom -> base_link is live" \
    || warn "no odom -> base_link. The costmap will be empty and will not say why."
else
  # Without odometry there is no odom frame at all, and the local costmap is
  # rolling in odom. One static transform makes the whole chain testable on a
  # desk — the vehicle simply never moves in it.
  step "no odometry: pinning odom to base_link so the grid has a frame"
  ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id odom --child-frame-id base_link >/dev/null 2>&1 &
  PIDS+=("$!")
  ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(xacro "$(ros2 pkg prefix ugv_description)/share/ugv_description/urdf/ugv.urdf.xacro")" \
    >/dev/null 2>&1 &
  PIDS+=("$!")
fi

# ── 3-4. Cameras, segmentation, ground projection ───────────────────────────
#
# ONE CHAIN PER CAMERA, not one engine following a picker.
#
# camera_segmentation.sh runs a single engine and points it at one stream —
# right for a viewer, where a person looks at one image. A costmap wants every
# camera at once: an obstacle beside the vehicle is no less real for the
# operator happening to be looking forward.
#
# SegFormer-B0 costs 6.5 ms on this GPU. Four cameras at 10 Hz is 260 ms of GPU
# per second — a quarter of one card — so the answer is four engines, not a
# rotation that leaves three sides stale by 300 ms while the vehicle moves.
#
# Every ground_projection publishes to the SAME /camera_costmap_layer. Several
# publishers on one topic is exactly what STVL wants: it does not care which
# camera saw a cell, only that something did.
if [ "${SIM}" = "1" ]; then
  # The simulated camera publishes /ugv/cam/index_0/image_raw itself. Starting
  # capture_node here would open /dev/video0 on the developer's laptop and
  # publish a webcam over the top of it — two publishers on one topic, and the
  # segmentation would see whichever arrived last.
  step "using the simulator's camera"
  DEVICES="0"
else
  # Asked, not assumed: /dev/videoN is the kernel's enumeration order, and a
  # replug moves it. The C920 on this vehicle was video3 one day and video2 the
  # next. A wrong index is not an error anywhere downstream — it is a costmap
  # built from whatever camera happens to have that number.
  V4L="${UGV_PROJECT}/src/high_level/sensing/ugv_camera/scripts/v4l2_devices.py"
  for cam in ${DEVICES//,/ }; do
    row="$(python3 "${V4L}" 2>/dev/null | awk -v d="/dev/video${cam}" '$1 == d')"
    if [ -n "${row}" ] && [ "$(echo "${row}" | awk '{print $2}')" = "YES" ]; then
      ok "camera ${cam}: $(echo "${row}" | awk '{$1=""; $2=""; sub(/^ +/, ""); print}')"
    else
      warn "camera ${cam} is not a capture device on this machine"
      python3 "${V4L}" 2>/dev/null | grep -E "^/dev/video" | sed 's/^/     /'
      step "choose one:  ./scripts/run/system/voxel.sh --devices <n>"
    fi
  done
  step "cameras ${DEVICES}"
  HOST=1 "${UGV_REPO}/scripts/run/module/camera_segmentation.sh" \
    --devices "${DEVICES}" --no-gui --no-seg &
  PIDS+=("$!")
fi

MODEL="${UGV_PROJECT}/models/segformer_b0.onnx"
[ -f "${MODEL}" ] || die "no model at ${MODEL} — ./scripts/setup/assets/fetch_models.sh"

IFS=',' read -ra CAM_LIST <<< "${DEVICES}"
for cam in "${CAM_LIST[@]}"; do
  cam="$(echo "${cam}" | tr -d ' ')"
  [ -n "${cam}" ] || continue
  step "SegFormer + projection on camera ${cam}"

  # The two nodes directly, not the launch file. `__ns` is a --ros-args remap
  # and NOT a launch argument: passing it to `ros2 launch` is silently ignored,
  # both chains then claim the name segmentation_node, and the second one is
  # the only one that publishes. Naming them here is the whole point — one
  # engine per camera, all writing the same cloud topic.
  SEG_CFG="$(ros2 pkg prefix ugv_segmentation)/share/ugv_segmentation/config/segmentation.yaml"
  SIM_TIME=(); [ "${SIM}" = "1" ] && SIM_TIME=(-p use_sim_time:=true) || true
  ros2 run ugv_segmentation segmentation_node.py --ros-args \
    -r __node:="segmentation_${cam}" "${SIM_TIME[@]}" \
    --params-file "${SEG_CFG}" \
    -p engine_path:="${MODEL}" \
    -p input_topic:="/ugv/cam/index_${cam}/image_raw" \
    -p mask_topic:="/ugv/segmentation/index_${cam}/mask" \
    -p classes_topic:="/ugv/segmentation/index_${cam}/classes" >/dev/null 2>&1 &
  PIDS+=("$!")

  # Every projection writes to the SAME /camera_costmap_layer. Several
  # publishers on one topic is exactly what STVL wants: it does not care which
  # camera saw a cell, only that something did.
  ros2 run ugv_segmentation ground_projection_node.py --ros-args \
    -r __node:="projection_${cam}" "${SIM_TIME[@]}" \
    --params-file "${SEG_CFG}" \
    -p mask_topic:="/ugv/segmentation/index_${cam}/mask" \
    -p cloud_topic:="/camera_costmap_layer" >/dev/null 2>&1 &
  PIDS+=("$!")
done

for _ in $(seq 1 45); do
  out_matches 'Publisher count: [1-9]' timeout 2 \
    ros2 topic info /camera_costmap_layer && break
  sleep 1
done
if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /camera_costmap_layer; then
  ok "camera cloud: /camera_costmap_layer"
else
  warn "no /camera_costmap_layer — the grid will hold LiDAR only"
fi

# ── 5. The costmap ──────────────────────────────────────────────────────────
step "costmap with the fused voxel layer"

# Re-keyed, not passed straight through. nav2.yaml keys the local costmap under
# `local_costmap: local_costmap:`, which is where controller_server looks for
# it; a standalone nav2_costmap_2d is `costmap` in namespace `costmap` and
# matches neither. Every parameter then falls back to a default — global_frame
# becomes `map` — and the node waits forever for a transform nobody publishes,
# saying so at INFO twice a second and publishing nothing.
CM_YAML="$(mktemp /tmp/ugv_costmap.XXXX.yaml)"
python3 "${UGV_PROJECT}/tools/nav/costmap_params.py" "${NAV_CFG}" local_costmap \
  > "${CM_YAML}" || die "could not re-key ${NAV_CFG}"
step "$(grep -c . "${CM_YAML}") parameter lines for the standalone node"

# -p after --params-file: rcl applies command-line overrides on top of files,
# so this wins without editing nav2.yaml — which stays right for the simulator.
step "LiDAR source for the grid: ${LIDAR_TOPIC}"
ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file "${CM_YAML}" \
  -p "stvl_layer.livox_cloud.topic:=${LIDAR_TOPIC}" \
  $([ "${SIM}" = "1" ] && echo "-p use_sim_time:=true") &
PIDS+=("$!")
sleep 5

# nav2 lifecycle nodes do nothing until configured and activated. Skipping this
# leaves a node that is running, answers no queries, publishes nothing, and
# reports no error — which reads as a broken costmap rather than a dormant one.
# ASKED FOR, not assumed. nav2_costmap_2d names its lifecycle node from its own
# defaults, not from the topic remaps — it came up as /costmap/costmap here
# while the topics were under /local_costmap. Hardcoding the name meant the
# transitions went nowhere and the node sat unconfigured: running, silent, and
# reporting no error.
LC=""
for _ in $(seq 1 12); do
  LC="$(ros2 lifecycle nodes 2>/dev/null | grep -i costmap | head -1 || true)"
  [ -n "${LC}" ] && break
  sleep 1
done
if [ -n "${LC}" ]; then
  step "activating ${LC}"
  for t in configure activate; do
    ros2 lifecycle set "${LC}" "${t}" >/dev/null 2>&1 || true
    sleep 1
  done
  ok "costmap is $(ros2 lifecycle get "${LC}" 2>/dev/null || echo unknown)"

  if [ "${SAVE_MAP}" = "1" ]; then
    mkdir -p "${MAP_DIR}"
    ros2 param set "${LC}" stvl_layer.mapping_mode true >/dev/null 2>&1 \
      && ok "mapping_mode on — voxels no longer decay" \
      || warn "could not set mapping_mode; the map will fade behind you"
    # Every MAP_EVERY seconds, not only at the end. A drive that ends in a
    # crash, a flat battery or a kill -9 otherwise leaves nothing at all.
    ( while sleep "${MAP_EVERY}"; do save_voxels; done ) &
    MAP_PID=$!
    step "banking the map every ${MAP_EVERY}s into outputs/map_voxel/"
  fi
else
  warn "no costmap lifecycle node appeared — it publishes nothing until activated"
fi

# /costmap/voxel_grid: the standalone node is `costmap` in namespace `costmap`.
# This checked /local_costmap/voxel_grid — a name that exists only when rviz
# subscribes to it — and warned "no voxel grid yet" on every run.
if out_matches 'Publisher count: [1-9]' timeout 8 \
     ros2 topic info /costmap/voxel_grid; then
  ok "voxel grid: /costmap/voxel_grid"
else
  warn "no voxel grid yet — give it a few seconds, or check the TF above"
fi

if [ "${GUI}" = "0" ]; then
  step "headless. Ctrl-C stops everything"
  wait
  exit 0
fi

RV="$(ros2 pkg prefix ugv_navigation 2>/dev/null)/share/ugv_navigation/config/voxel.rviz"
if [ -f "${RV}" ]; then
  # A copy with the LiDAR display pointed at the cloud the grid is reading, so
  # the two can be compared — which is that display's whole purpose.
  RV_TMP="$(mktemp /tmp/ugv_voxel.XXXX.rviz)"
  sed "s#Value: /cloud_registered_body#Value: ${LIDAR_TOPIC}#" "${RV}" > "${RV_TMP}"
  RV="${RV_TMP}"
else
  RV=""
fi
step "close rviz to stop"
ugv_gl_offload
if [ -n "${RV}" ]; then rviz2 -d "${RV}"; else rviz2; fi
