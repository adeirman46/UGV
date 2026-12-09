#!/usr/bin/env bash
# The whole vehicle: the plan's stages A-E, one command.
#
#   ./scripts/run/system/autonomy.sh
#   ./scripts/run/system/autonomy.sh --no-vlm         SAM 3.1 with the fixed labels
#   ./scripts/run/system/autonomy.sh --no-semantics   LiDAR geometry only
#   ./scripts/run/system/autonomy.sh --check          what is missing, and stop
#
#   A  FAST-LIO2              LiDAR + its own IMU   ->  odom -> base_link
#   A  robot_localization     + GPS from the V6X    ->  map -> odom
#   B  VLM (Cosmos-Reason2)   camera -> terrain labels + risk table, 0.5-2 Hz
#   C  SAM 3.1                those labels -> per-pixel risk -> /ugv/semantics/risk
#   D  elevation_mapping_cupy LiDAR elevation + that risk -> /ugv/terrain/costmap
#   E  Nav2 Smac + MPPI       a path a skid-steer can drive; v and omega
#      ugv_mission            GPS missions: OSM roads, or off-road, -> Nav2 sub-goals
#      ugv_drive              /cmd_vel or the console's joystick -> the drive Teensy (USB)
#      ugv_vehicle_bus        the UGV's RS485 dashboard (RE.py): speed, gear, battery -> the console
#      ipcams                 the driver / rear IP cameras, as JPEG for the console
#      rosbridge :9090        for the operator console (ugv/tools/gcs)
#      ugv_fcu                the CUAV V6X (+ NEO 3 Pro): GPS and IMU heading, started if not running
#
#   ./scripts/run/system/autonomy.sh --no-drive       everything but the tracks
#   ./scripts/run/operate/gcs.sh                      this AND the operator console, one command
#
# Each stage turns off alone: --no-lidar --no-camera --no-localization --no-semantics
# --no-vlm --no-terrain --no-navigation --no-drive --no-mission --no-rosbridge
# --no-vehicle-bus --no-ipcams
# --bus-port X picks the RS485 adapter (default: the only /dev/ttyUSB*)
# --device X picks the front camera (an index or a path; default: the first one,
# by its /dev/v4l/by-id name, which survives a replug)
#
# The VLM server first, on the host: ./scripts/run/module/vlm.sh
#
# ── Do not start here on a new vehicle ──────────────────────────────────────
#
# Bring the stages up ONE AT A TIME first. A fault in a whole-vehicle launch
# has every node as a suspect; the same fault in `localization.sh` has one.
#
#   ./scripts/run/module/fcu.sh                the V6X: GPS + IMU
#   ./scripts/run/module/lidar.sh              the LiDAR
#   ./scripts/run/system/localization.sh       A  ← does the TF tree resolve?
#   ./scripts/run/module/sam3.sh               B+C ← does the VLM name the terrain, SAM find it?
#   ./scripts/run/system/terrain.sh --check    D  ← the map, no hardware
#   ./scripts/run/system/semantic_terrain.sh   A-D ← is the terrain costmap sensible?
#   ./scripts/run/system/navigation.sh         E  ← does it plan?
#   ./scripts/run/system/autonomy.sh           all of it
#
# THE E-STOP IS ALWAYS AVAILABLE and does not go through any of this:
#   ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

CHECK=0; CAMERA=1; BUS=1; BUS_PORT=""; DEV=""
ARGS=(lidar:=true camera:=true localization:=true semantics:=true navigation:=true)
while [ $# -gt 0 ]; do
  case "${1}" in
    --no-lidar)        ARGS+=(lidar:=false) ;;
    --no-camera)       ARGS+=(camera:=false semantics:=false); CAMERA=0 ;;
    --device)          [ $# -ge 2 ] || die "--device needs a value"; DEV="${2}"; shift ;;
    --no-localization) ARGS+=(localization:=false) ;;
    --no-semantics)    ARGS+=(semantics:=false) ;;
    --no-vlm)          ARGS+=(use_vlm:=false) ;;
    --no-terrain)      ARGS+=(terrain:=false) ;;
    --no-navigation)   ARGS+=(navigation:=false) ;;
    --no-drive)        ARGS+=(drive:=false) ;;
    --no-mission)      ARGS+=(mission:=false) ;;
    --no-rosbridge)    ARGS+=(rosbridge:=false) ;;
    --no-vehicle-bus)  ARGS+=(vehicle_bus:=false); BUS=0 ;;
    --no-ipcams)       ARGS+=(ipcams:=false) ;;
    --bus-port)        [ $# -ge 2 ] || die "--bus-port needs a value"; BUS_PORT="${2}"; ARGS+=(vehicle_bus_port:="${2}"); shift ;;
    --check)           CHECK=1 ;;
    -h|--help)         sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)                 die "unknown option: ${1}" ;;
  esac
  shift
done

source_ros

# The front camera by its /dev/v4l/by-id name, not a bare index: a UVC camera
# that drops off USB comes back as another /dev/videoN, and only the by-id
# link follows it (the capture node reopens it by that name).
if [ "${CAMERA}" = "1" ]; then
  if CAM="$(camera_device "${DEV}")"; then
    ARGS+=(camera_device:="${CAM}")
  elif [ -n "${DEV}" ]; then
    die "no camera at ${DEV} (ls /dev/video* /dev/v4l/by-id)"
  fi
fi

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
check_pkg ugv_mission      "./scripts/ugv.sh build"
check_pkg ugv_drive        "./scripts/ugv.sh build"
check_pkg ugv_vehicle_bus  "./scripts/ugv.sh build"
check_pkg rosbridge_server "rebuild the image: ./scripts/ugv.sh image"
if ls /dev/serial/by-id/*UGV-DRIVE* >/dev/null 2>&1; then
  ok "drive Teensy: $(ls /dev/serial/by-id/*UGV-DRIVE* | head -1)"
else
  warn "no drive Teensy (UGV-DRIVE) on USB — flash scripts/low_level_control/RE_UGV_UART/combined (moved into its src/)"
fi
if [ "${BUS}" = "1" ] && [ -n "${BUS_PORT}" ]; then
  [ -e "${BUS_PORT}" ] && ok "RS485 adapter: ${BUS_PORT}" \
    || warn "no ${BUS_PORT} — the dashboard reader will keep trying it"
elif [ "${BUS}" = "1" ]; then
  # RE.py's rule: the only /dev/ttyUSB* is the USB485 adapter. Two of them and the
  # node waits for one to be named (--bus-port).
  usb=(/dev/ttyUSB*)
  if [ ! -e "${usb[0]}" ]; then
    warn "no RS485 adapter (/dev/ttyUSB*) — no speed / gear / battery on the console until it is plugged in"
  elif [ "${#usb[@]}" -gt 1 ]; then
    warn "several /dev/ttyUSB* (${usb[*]}) — name the RS485 one: --bus-port X"
  else
    ok "RS485 adapter: ${usb[0]} (one program per adapter: not with stream.sh / speed_to_teensy.py)"
  fi
fi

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

# GPS + IMU (position, heading) come from the CUAV V6X and its NEO 3 Pro, through
# ugv_fcu: localization, the mission node and the console all read them. Started
# here unless something already publishes /ugv/imu/data.
UGV_FCU_PID=""
ensure_fcu || warn "no V6X: no GPS / heading — localization and missions cannot run"
trap 'kill ${UGV_FCU_PID:-} 2>/dev/null || true' EXIT INT TERM

curl -sf http://127.0.0.1:8000/v1/models >/dev/null 2>&1 \
  || warn "no VLM server — SAM 3.1 will use the fixed labels (./scripts/run/module/vlm.sh starts it)"

echo
heading "autonomy — stages A-E"
step "goal:  ros2 topic pub --once /goal_pose geometry_msgs/PoseStamped \\"
step "         '{header: {frame_id: map}, pose: {position: {x: 10.0, y: 0.0}}}'"
step "stop:  ros2 topic pub --once /ugv/estop std_msgs/Bool \"{data: true}\""
step "watch: ./scripts/run/inspect/rviz.sh   on the laptop"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"      # SAM 3.1 from the cache, never a download
CAL="${UGV_HIGH_LEVEL}/control/ugv_drive/config/calibration.yaml"
grep -q '^calibrated: true' "${CAL}" 2>/dev/null \
  || warn "the drive is not calibrated: AUTO is refused, MANUAL works (./scripts/run/operate/drive.sh --calibrate)"
step "console: ./scripts/run/operate/gcs.sh (here) or --host <this machine> (elsewhere) -> ws://<this machine>:9090"
ros2 launch ugv_bringup autonomy.launch.py "${ARGS[@]}" calibration_file:="${CAL}"
