#!/usr/bin/env bash
# The CUAV V6X flight controller: its IMU and GNSS, as the vehicle's IMU and GNSS.
#
#   ./scripts/run/module/fcu.sh              the ROS node: /ugv/imu/data, /ugv/gnss/fix
#   ./scripts/run/module/fcu.sh --probe      NO ROS: is the board talking, and what does it say?
#   ./scripts/run/module/fcu.sh --url udpin:0.0.0.0:14540    through a MAVLink router
#
# It replaces the STM32 sensor hub. Same topics, same frames, so the EKF and
# everything after it work unchanged.
#
# ONE OWNER PER SERIAL PORT. If QGroundControl on this machine has the V6X open,
# nothing else can read it ("Device or resource busy"). Close QGC, run this, and
# reopen QGC: the node relays MAVLink both ways on UDP 14550, which QGC
# auto-connects to, so it works exactly as it did on the cable.
#
# NO QGROUNDCONTROL NEEDED FOR SETUP. On every connection the node checks the PX4
# parameters a GPS needs (SYS_HAS_GPS 1, EKF2_GPS_CTRL 7, GPS_SAT_INFO 1) and sets
# any that differ, rebooting the V6X once (~10 s) if one of them needs it. With
# them at 0, PX4 ignores a GPS that has satellites: "No valid global position".
# If QGC is open when the V6X is plugged in, it takes the USB port first: in QGC,
# Application Settings > AutoConnect, untick "Pixhawk", and it uses the relay.
#
# What a healthy probe prints, indoors:
#   hb yes | imu 100.0 Hz | att 100.0 Hz | gps  5.0 Hz | rpy_enu 0.3 -0.8 87.2 | acc_flu 0.05 -0.02 9.79
#   yaw 90 = facing NORTH (ENU). acc_z ~ +9.8 at rest. "no fix" indoors is the sky, not a fault.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

PROBE=0; URL=""; prev=""
for a in "$@"; do
  if [ "${prev}" = "--url" ]; then URL="${a}"; prev=""; continue; fi
  case "${a}" in
    --probe) PROBE=1 ;;
    --url)   prev="--url" ;;
    *)       die "unknown option: ${a}" ;;
  esac
done
[ -n "${prev}" ] && die "--url needs a value"

busy_hint() {
  local holder
  holder="$(fuser /dev/ttyACM* 2>/dev/null | tr -s ' ' || true)"
  if pgrep -x QGroundControl >/dev/null 2>&1; then
    warn "QGroundControl is running and probably holds the V6X's USB port."
    warn "close it, run this, then reopen it — it reconnects through UDP 14550."
  elif [ -n "${holder}" ]; then
    warn "something holds the serial port: ${holder}"
  fi
}

# ── --probe: pymavlink only, no ROS, runs wherever pymavlink is ────────────
if [ "${PROBE}" = "1" ]; then
  PY="$(find_python pymavlink || true)"
  [ -z "${PY}" ] && [ -x "${HOME}/.venvs/ugv-host/bin/python" ] && PY="${HOME}/.venvs/ugv-host/bin/python"
  if [ -z "${PY}" ]; then
    if [ "${UGV_HOST:-0}" != "1" ]; then
      relay_to_container "${UGV_ARGV[@]}" || true
    fi
    die "no python3 here can import pymavlink:  pip install pymavlink"
  fi
  heading "V6X probe (no ROS)"
  busy_hint
  args=(--seconds 10)
  [ -n "${URL}" ] && args+=(--url "${URL}")
  exec "${PY}" "${UGV_PROJECT}/tools/monitor/fcu_probe.py" "${args[@]}"
fi

# ── the ROS node ────────────────────────────────────────────────────────────
if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi
source_ros
ros2 pkg prefix ugv_fcu >/dev/null 2>&1 || die "ugv_fcu is not built. Run: ./scripts/ugv.sh build ugv_fcu"

heading "CUAV V6X -> /ugv/imu/data, /ugv/gnss/fix"
busy_hint
step "check it:  ros2 topic hz /ugv/imu/data    ros2 topic echo /diagnostics"
launch_args=()
[ -n "${URL}" ] && launch_args+=("url:=${URL}")
exec ros2 launch ugv_fcu fcu.launch.py "${launch_args[@]}"
