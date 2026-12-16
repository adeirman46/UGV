#!/usr/bin/env bash
# The whole vehicle: the plan's stages A-E, one command.
#
#   ./scripts/run/system/autonomy.sh
#   ./scripts/run/system/autonomy.sh --no-vlm         SAM 3.1 with the fixed labels
#   ./scripts/run/system/autonomy.sh --no-semantics   LiDAR geometry only
#   ./scripts/run/system/autonomy.sh --check          what is missing, and stop
#   ./scripts/run/system/autonomy.sh --no-gui         no rviz window (it opens one with a display: the LiDAR scan,
#                                                     the terrain coloured by the camera's risk, the SAM overlay and
#                                                     the camera, Nav2's plan, GPS, the frames: config/autonomy.rviz)
#
#   A  odom_node              the V6X's speed + compass ->  odom -> base_link   (FAST-LIO2 with --fastlio)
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
#      drone link :9092       the drones (UAV) for the console's DRONE mode, on the host (drone_link.sh)
#
#   ./scripts/run/system/autonomy.sh --no-drive       everything but the tracks
#   ./scripts/run/system/autonomy.sh --fastlio        odom from FAST-LIO2 instead of the V6X (off since 2026-12-13)
#   ./scripts/run/operate/gcs.sh                      this AND the operator console, one command
#
# Each stage turns off alone: --no-lidar --no-camera --no-localization --no-semantics
# --no-vlm --no-terrain --no-navigation --no-drive --no-mission --no-rosbridge
# --no-vehicle-bus --no-ipcams --no-drones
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

DRONES=1; CHECK=0; CAMERA=1; BUS=1; BUS_PORT=""; DEV=""; GUI=1; VLM=1; LOC=1; SEM=1; IPCAMS=1; LIDAR=1; FASTLIO=0
ARGS=(lidar:=true camera:=true localization:=true semantics:=true navigation:=true)
while [ $# -gt 0 ]; do
  case "${1}" in
    --no-lidar)        ARGS+=(lidar:=false); LIDAR=0 ;;
    --fastlio)         ARGS+=(fastlio:=true); FASTLIO=1 ;;
    --no-camera)       ARGS+=(camera:=false semantics:=false); CAMERA=0; VLM=0; SEM=0 ;;
    --device)          [ $# -ge 2 ] || die "--device needs a value"; DEV="${2}"; shift ;;
    --no-localization) ARGS+=(localization:=false); LOC=0 ;;
    --no-semantics)    ARGS+=(semantics:=false); VLM=0; SEM=0 ;;
    --no-vlm)          ARGS+=(use_vlm:=false); VLM=0 ;;
    --no-terrain)      ARGS+=(terrain:=false) ;;
    --no-navigation)   ARGS+=(navigation:=false) ;;
    --no-drive)        ARGS+=(drive:=false) ;;
    --no-mission)      ARGS+=(mission:=false) ;;
    --no-rosbridge)    ARGS+=(rosbridge:=false) ;;
    --no-vehicle-bus)  ARGS+=(vehicle_bus:=false); BUS=0 ;;
    --no-ipcams)       ARGS+=(ipcams:=false); IPCAMS=0 ;;
    --no-drones)       DRONES=0 ;;
    --bus-port)        [ $# -ge 2 ] || die "--bus-port needs a value"; BUS_PORT="${2}"; ARGS+=(vehicle_bus_port:="${2}"); shift ;;
    --check)           CHECK=1 ;;
    --no-gui)          GUI=0 ;;
    -h|--help)         sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)                 die "unknown option: ${1}" ;;
  esac
  shift
done

# One stack per vehicle: two drive nodes on one Teensy fight over it (2026-12-10). The boot service
# (./scripts/setup/machine/autostart.sh) runs this same script; by hand, only while it is stopped.
if ! in_container && [ -z "${UGV_AUTOSTART:-}" ] && [ "${CHECK}" = "0" ] \
   && systemctl is-active --quiet ugv-autonomy 2>/dev/null; then
  die "the boot service runs the vehicle already (journalctl -u ugv-autonomy -f). Its windows: ./scripts/run/inspect/windows.sh — to run it here instead: sudo systemctl stop ugv-autonomy"
fi

# The VLM server (vLLM, a container of its own: ./scripts/run/module/vlm.sh), started here on the host, in the
# background, unless --no-vlm. vlm_node gives SAM 3.1 the fixed labels until it answers; the first start takes
# minutes (CUDA graphs), later ones less. ./scripts/run/module/vlm.sh --stop frees its ~36 GB.
if [ "${VLM}" = "1" ] && [ "${CHECK}" = "0" ] && ! in_container && command -v docker >/dev/null 2>&1; then
  if curl -sf http://127.0.0.1:8000/v1/models >/dev/null 2>&1; then
    ok "VLM server: up"
  else
    mkdir -p "${HOME}/.cache/ugv"
    step "VLM server: starting it in the background (log: ~/.cache/ugv/vlm_serve.log); SAM 3.1 uses the fixed labels until then"
    setsid nohup "${UGV_REPO}/scripts/run/module/vlm.sh" --serve > "${HOME}/.cache/ugv/vlm_serve.log" 2>&1 < /dev/null &
  fi
fi

# The IP cameras as H.264 for the phone (the APK): MediaMTX relays them untouched over WebRTC
# (./scripts/run/module/video_relay.sh), on the host, in the background, unless --no-ipcams. It stays up after this
# script (it opens a camera only while a phone watches it); --stop there stops it. The desktop console keeps the JPEG.
if [ "${IPCAMS}" = "1" ] && [ "${CHECK}" = "0" ] && ! in_container; then
  "${UGV_REPO}/scripts/run/module/video_relay.sh" --background || warn "video relay (H.264 for the phone): not started"
fi

# The drones (UAV) beside the UGV: the drone link (./scripts/run/module/drone_link.sh) holds the drones' USB bridges
# (ESP32-P4, 192.168.50.2 and .4) and serves the console's DRONE mode on ws://<DGX>:9092, on the host, in the
# background, unless --no-drones. Started again by itself if it ends; while it runs, the desktop drone window
# (run-gui.sh) cannot have the same drone (drone_link.sh --stop first). The boot service starts it too (2026-12-15:
# "run it the same as autostart.sh, so UGV and UAV run at the same time").
if [ "${DRONES}" = "1" ] && [ "${CHECK}" = "0" ] && ! in_container; then
  "${UGV_REPO}/scripts/run/module/drone_link.sh" --background || warn "drone link (the console's DRONE mode): not started"
fi

# The MID-360 before its driver takes the ports: the driver connects to whatever state the sensor is in, and a
# sensor in standby, or in its scan-module error, answers every command and streams nothing. 2026-12-10: the
# stream stopped mid-run, every map and rviz froze, and the sensor needed a fresh start. 0 scanning, 2 standby
# (start the motor), 1 a fault or no answer (reboot its firmware: what has cleared that error every time).
if [ "${LIDAR}" = "1" ] && [ "${CHECK}" = "0" ] && ! in_container && ! livox_driver_running; then
  lpy="$(find_python socket 2>/dev/null || true)"
  if [ -n "${lpy}" ]; then
    lrc=0
    "${lpy}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 6 >/dev/null 2>&1 || lrc=$?
    if [ "${lrc}" = "0" ]; then
      ok "LiDAR: scanning"
    elif [ "${lrc}" = "2" ]; then
      step "LiDAR: in standby, starting the scan motor"
      "${UGV_REPO}/scripts/run/module/lidar.sh" --spin >/dev/null 2>&1 || warn "LiDAR: the motor did not start"
      sleep 6
    else
      warn "LiDAR: a fault or no answer: rebooting its firmware (about a minute)"
      "${UGV_REPO}/scripts/run/module/lidar.sh" --reboot >/dev/null 2>&1 || warn "LiDAR: the reboot was refused"
      for _ in $(seq 30); do
        "${lpy}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 3 >/dev/null 2>&1 && break
        sleep 3
      done
    fi
  fi
fi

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
[ "${FASTLIO}" = "1" ] && check_pkg fast_lio "./scripts/setup/assets/vendor_fastlio.sh && ./scripts/ugv.sh build"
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
elif ls /dev/serial/by-id/*Teensyduino_USB_Serial* >/dev/null 2>&1; then
  warn "a Teensy is on USB but not named UGV-DRIVE ($(ls /dev/serial/by-id/*Teensyduino_USB_Serial* | head -1)):"
  warn "  flash combined/auto_teensy.cpp WITH combined/usb_names.c (both in RE_UGV_UART/src/), pio run -t upload"
else
  warn "no drive Teensy (UGV-DRIVE) on USB — flash scripts/low_level_control/RE_UGV_UART/src/ (two Teensys: ethernet_combined/front)"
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
# FAST-LIO2 names its frames camera_init -> body (hardcoded); everything else wants odom -> base_link. The two
# static transforms between them come from the URDF (the MID-360 upside down on the rear hoop), as fastlio2.sh
# does. Without them: "odom ... does not exist", "base_link <- body: not part of the same tree" (2026-12-10).
# Only with FAST-LIO2 (--fastlio): without it, body -> base_link would give base_link a second parent next to
# odom_node's odom -> base_link (2026-12-13: FAST-LIO2 off by default, "dont use fast lio2").
if [ "${LOC}" = "1" ] && [ "${FASTLIO}" = "1" ]; then
  if start_lio_bridge; then ok "TF bridge: odom -> camera_init, body -> base_link (from the URDF)"
  else warn "no TF bridge: no odom -> base_link — the EKF, GPS, terrain map and Nav2 will not work"; fi
elif [ "${LOC}" = "1" ]; then
  ok "odometry: the V6X's speed along its compass heading (odom_node), no FAST-LIO2 (--fastlio for it)"
fi
UGV_SEMVIEW_PID=""
trap 'kill ${UGV_FCU_PID:-} ${UGV_SEMVIEW_PID:-} 2>/dev/null || true; stop_lio_bridge' EXIT INT TERM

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
# firmware: auto (auto_teensy.cpp) needs no stick calibration: the Teensy's PID holds the speed
if grep -qE '^ *firmware: *remote' "${UGV_HIGH_LEVEL}/control/ugv_drive/config/drive.yaml" 2>/dev/null; then
  grep -q '^calibrated: true' "${CAL}" 2>/dev/null \
    || warn "the drive is not calibrated: AUTO is refused, MANUAL works (./scripts/run/operate/drive.sh --calibrate)"
fi
if [ "${GUI}" = "1" ] && [ -n "${DISPLAY:-}" ]; then
  ARGS+=(rviz:=true rviz_config:="${UGV_HIGH_LEVEL}/bringup/ugv_bringup/config/autonomy.rviz")
  step "rviz: everything (config/autonomy.rviz); --no-gui next time for none"
  if [ "${SEM}" = "1" ]; then   # SAM 3.1 big, with the VLM's scene, notes, answer and prompt beside it
    python3 "${UGV_PROJECT}/tools/semantics/semantics_view.py" >/dev/null 2>&1 &
    UGV_SEMVIEW_PID=$!
    step "semantics window: SAM 3.1's overlay, and the VLM's scene / notes / answer / prompt"
  fi
fi
step "console: ./scripts/run/operate/gcs.sh (here) or --host <this machine> (elsewhere) -> ws://<this machine>:9090"
ros2 launch ugv_bringup autonomy.launch.py "${ARGS[@]}" calibration_file:="${CAL}"
