#!/usr/bin/env bash
# The tracks, from the DGX: the operator console's joystick (MANUAL) and Nav2 (AUTO) -> the drive Teensy.
#
#   ./scripts/run/operate/drive.sh               the drive node alone (autonomy.sh starts it too)
#   ./scripts/run/operate/drive.sh --check       is the Teensy there, what does it say? (no ROS, 3 s)
#   ./scripts/run/operate/drive.sh --calibrate   measure what the outputs do on the ground: speed from
#                                                the CUAV V6X (IMU + NEO 3 Pro GNSS), open sky needed
#   ./scripts/run/operate/drive.sh --calibrate --lio   ... measured with FAST-LIO2 instead
#
# The Teensy runs scripts/low_level_control/RE_UGV_UART/src/ (USB name UGV-DRIVE): since 2026-12-16 the front Teensy
# of two, ethernet_combined/front (the RF remote comes over Ethernet from the rear one); one Teensy: combined/.
# The remote (RC) is the safety pilot: the Teensy hands the drive to the DGX only
# while the remote is on, gear switch at N and sticks at rest, and takes it back
# the moment a stick or the gear switch moves.
#
#   mode    ros2 topic pub --once /ugv/drive/mode std_msgs/String "{data: MANUAL}"   (RC MANUAL AUTO HOLD)
#   stop    ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
#   watch   ros2 topic echo /ugv/drive/state
#
# --calibrate: open ground, ~8 m clear ahead and behind, 4 m each side, the remote
# in your hand. It writes ugv/src/high_level/control/ugv_drive/config/calibration.yaml;
# until that exists AUTO is refused (MANUAL works without it).
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
MODE=run
SPEED=fcu
EXTRA=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --check)     MODE=check ;;
    --calibrate) MODE=calibrate ;;
    --yes)       EXTRA+=(--yes) ;;
    --lio)       SPEED=lio ;;
    -h|--help)   sed -n '2,22p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           die "unknown option: ${1}" ;;
  esac
  shift
done

port="$(ls /dev/serial/by-id/*UGV-DRIVE* 2>/dev/null | head -1 || true)"   # set -e + pipefail: no Teensy must not end the script
if [ -z "${port}" ]; then
  warn "no drive Teensy on USB (/dev/serial/by-id/*UGV-DRIVE*)"
  step "flash it:  scripts/low_level_control/RE_UGV_UART: combined/* into src/ (sbus_to_uart_safe.cpp out), pio run -t upload"
  [ "${MODE}" = "check" ] && exit 1
fi

if [ "${MODE}" = "check" ]; then
  heading "drive Teensy: ${port}"
  python3 - "${port}" <<'PY'
import sys, time
import serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.2)
s.write(b"?\nP 2\n")
end = time.time() + 3
seen = 0
while time.time() < end:
    line = s.readline().decode(errors="replace").strip()
    if line.startswith("ST ") and seen < 3:
        print("   " + line); seen += 1
    elif line and not line.startswith("ST "):
        print("   " + line)
s.write(b"P 1\n")
PY
  exit $?
fi

if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi
source_ros
ros2 pkg prefix ugv_drive >/dev/null 2>&1 || die "ugv_drive is not built. Run: ./scripts/ugv.sh build ugv_drive"
CAL="${UGV_HIGH_LEVEL}/control/ugv_drive/config/calibration.yaml"

if [ "${MODE}" = "calibrate" ]; then
  heading "drive calibration"
  if [ "${SPEED}" = "lio" ]; then
    ensure_lio || die "--lio measures speed with FAST-LIO2 (/Odometry); it is not running"
    exec ros2 run ugv_drive drive_calibrate.py --out "${CAL}" --speed lio --odom /Odometry "${EXTRA[@]}"
  fi
  UGV_FCU_PID=""
  ensure_fcu || die "the calibration measures speed with the CUAV V6X: ugv_fcu did not start"
  trap 'kill ${UGV_FCU_PID:-} 2>/dev/null || true' EXIT INT TERM
  ros2 run ugv_drive drive_calibrate.py --out "${CAL}" --speed fcu "${EXTRA[@]}"
fi

heading "drive: console + Nav2 -> Teensy ${port:-(waiting for it)}"
UGV_FCU_PID=""
ensure_fcu || warn "no V6X: no measured speed (gear changes fall back to timing)"
trap 'kill ${UGV_FCU_PID:-} 2>/dev/null || true' EXIT INT TERM
grep -q '^calibrated: true' "${CAL}" 2>/dev/null \
  && ok "calibrated: AUTO available" \
  || warn "not calibrated: AUTO is refused, MANUAL and HOLD work (--calibrate)"
ros2 launch ugv_drive drive.launch.py calibration_file:="${CAL}"
