#!/usr/bin/env bash
# The UGV's own dashboard — speed, gear, battery, mileage, lock — read off its RS485
# display bus the way RE.py live decodes it, and published as /ugv/vehicle/status
# (the console's speed, gear and battery come from there).
#
#   ./scripts/run/module/vehicle_bus.sh                      the only /dev/ttyUSB* (the USB485 adapter)
#   ./scripts/run/module/vehicle_bus.sh --port /dev/ttyUSB1
#   ./scripts/run/module/vehicle_bus.sh --log                and keep live_<time>.log / .csv, as stream.sh does
#   ./scripts/run/module/vehicle_bus.sh --replay scripts/high_level_control/RE_Speed_and_Battery/logs/live_20261207_174954.log
#                                                            a recorded drive, no UGV needed (--rate 2: twice as fast)
#
# Watch it:  ros2 topic echo /ugv/vehicle/status
# "bus" in it says why a value is missing: silent (adapter open, no bytes: UGV off,
# or the A/B wires), no data (bytes, but no dashboard frames), no adapter.
#
# ONE PROGRAM PER ADAPTER. The adapter hands each byte to whichever program reads it
# first, so two readers each get pieces of frames: not with stream.sh, RE.py live or
# speed_to_teensy.py (whose speed is the PID's feedback). This refuses to start while
# one of them has it. The bus is only listened to: nothing is sent to it.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

RE_DIR_REL="scripts/high_level_control/RE_Speed_and_Battery"
PORT=""; REPLAY=""; RATE=""; LOG=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --port)    [ $# -ge 2 ] || die "--port needs a value"; PORT="${2}"; shift ;;
    --replay)  [ $# -ge 2 ] || die "--replay needs an RE.py log"; REPLAY="${2}"; shift ;;
    --rate)    [ $# -ge 2 ] || die "--rate needs a value"; RATE="${2}"; shift ;;
    --log)     LOG=1 ;;
    -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

# The log as a path inside the repo: the container sees the repo (at another path),
# not the rest of this machine, and not this shell's working directory.
if [ -n "${REPLAY}" ] && ! in_container; then
  [ -f "${REPLAY}" ] || die "no such log: ${REPLAY} (ls ${RE_DIR_REL}/logs)"
  abs="$(realpath "${REPLAY}")"
  case "${abs}" in
    "${UGV_REPO}"/*) REPLAY="${abs#"${UGV_REPO}"/}" ;;
    *) die "the log has to be inside the repo (the container sees only that): cp it to ${RE_DIR_REL}/logs/" ;;
  esac
fi

# Who else reads the adapter? Asked out here: the host sees every process, the
# container only its own.
if ! in_container; then
  if [ -z "${REPLAY}" ]; then
    holder="$(pgrep -af 'speed_to_teensy[.]py|RE[.]py (live|sniff|probe|scan)' 2>/dev/null | grep -v -- '--replay' | head -1 || true)"
    [ -z "${holder}" ] || die "the RS485 adapter is in use: ${holder#* } — stop it first (one program per adapter)"
  fi
  if pgrep -f 'vehicle_bus_node[.]py' >/dev/null 2>&1; then
    die "the dashboard reader already runs (autonomy.sh / gcs.sh start it): ros2 topic echo /ugv/vehicle/status"
  fi
fi

relay=()
if [ -n "${PORT}" ];   then relay+=(--port "${PORT}"); fi
if [ -n "${REPLAY}" ]; then relay+=(--replay "${REPLAY}"); fi
if [ -n "${RATE}" ];   then relay+=(--rate "${RATE}"); fi
if [ "${LOG}" = "1" ]; then relay+=(--log); fi
relay_to_container "${relay[@]}" || true
source_ros
ros2 pkg prefix ugv_vehicle_bus >/dev/null 2>&1 \
  || die "ugv_vehicle_bus is not built. Run: ./scripts/ugv.sh build ugv_vehicle_bus"

# Relative: to here if it is here, else to the repo (what the host side passes).
if [ -n "${REPLAY}" ]; then
  if [ -f "${REPLAY}" ]; then REPLAY="$(realpath "${REPLAY}")"; else REPLAY="${UGV_REPO}/${REPLAY#/}"; fi
fi

args=()
if [ -n "${REPLAY}" ]; then
  [ -f "${REPLAY}" ] || die "no such log: ${REPLAY}"
  heading "the UGV's dashboard, replayed from ${REPLAY##*/} -> /ugv/vehicle/status"
  args+=(replay:="${REPLAY}")
  if [ -n "${RATE}" ]; then args+=(replay_rate:="${RATE}"); fi
else
  if [ -n "${PORT}" ]; then
    [ -e "${PORT}" ] || warn "no ${PORT} yet — tried again every 2 s"
    args+=(port:="${PORT}")
  else
    usb=(/dev/ttyUSB*)
    if [ ! -e "${usb[0]}" ]; then
      warn "no USB485 adapter (/dev/ttyUSB*) yet — tried again every 2 s"
    elif [ "${#usb[@]}" -gt 1 ]; then
      die "several adapters (${usb[*]}): pick the RS485 one with --port"
    fi
  fi
  heading "the UGV's dashboard (RS485, 115200 8N1) -> /ugv/vehicle/status"
  if [ "${LOG}" = "1" ]; then
    mkdir -p "${UGV_REPO}/${RE_DIR_REL}/logs"
    args+=(log_dir:="${UGV_REPO}/${RE_DIR_REL}/logs")
    step "logging to ${RE_DIR_REL}/logs/live_<time>.log / .csv (python3 RE.py live --replay <log> reads it back)"
  fi
fi
step "watch: ros2 topic echo /ugv/vehicle/status"
exec ros2 launch ugv_vehicle_bus vehicle_bus.launch.py "${args[@]}"
