#!/usr/bin/env bash
# The operator console (GCS) and the vehicle side it talks to, from ONE command.
#
#   ./scripts/run/operate/gcs.sh                   the whole vehicle (autonomy.sh) + the console
#   ./scripts/run/operate/gcs.sh --teleop          lighter: drive, missions, front camera, V6X, rosbridge
#                                                  (no LiDAR, FAST-LIO2, SAM 3.1, terrain map or Nav2)
#   ./scripts/run/operate/gcs.sh --console         the console alone; the vehicle side already runs here
#   ./scripts/run/operate/gcs.sh --host 100.x.y.z  the console alone, for a vehicle running elsewhere
#   ./scripts/run/operate/gcs.sh --reinstall       rebuild the console's Python environment first
#
#   autonomy.sh's options pass through to it:  --no-vlm --no-semantics --no-camera --no-lidar ...
#                                               --no-vehicle-bus --no-ipcams --bus-port /dev/ttyUSB1
#   and the console's options to the console:   --fullscreen  --mode teleop|auto  --joystick /dev/input/js0
#                                               --camera-topic T  --gateway-port 5005
#
# The console shows the UGV's own dashboard (speed, gear, battery: RS485, read the way RE.py
# does) and the front (CCTV) / rear IP cameras. ONE PROGRAM PER RS485 ADAPTER: if speed_to_teensy.py,
# stream.sh or RE.py already reads it, the console goes without (and says so) rather than
# splitting the bytes with it.
#
# In order:
#   1. the console's Python (PySide6 + Qt WebEngine) in ugv/tools/gcs/.venv: the first run
#      downloads ~250 MB (no sudo), later runs start straight away
#   2. the vehicle side, in the container: autonomy.sh, its output in ~/.cache/ugv/gcs/vehicle.log.
#      Not started if it already runs here (rosbridge on :9090, or a drive node)
#   3. the console on this display, at 127.0.0.1; it connects as soon as rosbridge is up
#
# Closing the console window, or Ctrl-C, stops what step 2 started: the drive Teensy then hears
# nothing from the DGX and gives the tracks back to the remote. A vehicle side that was already
# running is left running.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

GCS="${UGV_PROJECT}/tools/gcs"
VENV="${GCS}/.venv"
LIBDIR="${VENV}/syslibs/root/usr/lib/$(uname -m)-linux-gnu"
LOG="${XDG_CACHE_HOME:-${HOME}/.cache}/ugv/gcs/vehicle.log"

VEHICLE=full          # full | teleop | none
REINSTALL=0
BUS=1
HOST=""
AUTONOMY_ARGS=()
CONSOLE_ARGS=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --teleop)    VEHICLE=teleop ;;
    --console)   VEHICLE=none ;;
    --reinstall) REINSTALL=1 ;;
    --no-lidar|--no-camera|--no-localization|--no-semantics|--no-vlm|--no-terrain|--no-navigation|--no-drive|--no-mission|--no-rosbridge|--no-ipcams)
                 AUTONOMY_ARGS+=("${1}") ;;
    --no-vehicle-bus) AUTONOMY_ARGS+=("${1}"); BUS=0 ;;
    --bus-port)  [ $# -ge 2 ] || die "--bus-port needs a value"; AUTONOMY_ARGS+=("${1}" "${2}"); shift ;;
    --host)      [ $# -ge 2 ] || die "--host needs the vehicle's address"; HOST="${2}"; shift ;;
    --host=*)    HOST="${1#--host=}" ;;
    -h|--help)   sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           CONSOLE_ARGS+=("${1}") ;;
  esac
  shift
done
case "${HOST}" in
  ""|127.0.0.1|localhost|::1) HOST=127.0.0.1 ;;
  *) VEHICLE=none ;;                              # a vehicle elsewhere runs its own side
esac
if [ "${VEHICLE}" = "teleop" ]; then
  AUTONOMY_ARGS+=(--no-lidar --no-localization --no-semantics --no-terrain --no-navigation)
fi

[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] \
  || die "no display: run it on the desktop (or over ssh -X). The vehicle side alone: ./scripts/run/system/autonomy.sh"
[ -f "${GCS}/ugv_gcs.py" ] || die "the console is not at ${GCS}"

# ── 1. The console's Python ─────────────────────────────────────────────────
setup_console() {
  command -v python3 >/dev/null 2>&1 || die "python3 not found"
  python3 -c 'import venv, ensurepip' 2>/dev/null || die "Python venv support is missing: sudo apt install python3-venv"
  if [ "${REINSTALL}" = "1" ] || ! cmp -s "${GCS}/requirements.txt" "${VENV}/.requirements.installed" 2>/dev/null; then
    heading "the console's Python, in ugv/tools/gcs/.venv (first run only: ~250 MB, a few minutes)"
    rm -rf -- "${GCS:?}/.venv"
    python3 -m venv "${VENV}"
    "${VENV}/bin/python" -m pip install --quiet --upgrade pip
    "${VENV}/bin/python" -m pip install --progress-bar on -r "${GCS}/requirements.txt"
    cp "${GCS}/requirements.txt" "${VENV}/.requirements.installed"
  fi

  # Qt WebEngine links against a few Ubuntu libraries a DGX may not have. They are
  # unpacked into the venv rather than installed, so no sudo is needed.
  local qt
  qt="$("${VENV}/bin/python" -c 'import os, PySide6; print(os.path.join(os.path.dirname(PySide6.__file__), "Qt"))')"
  missing_libs() {
    LD_LIBRARY_PATH="${qt}/lib:${LIBDIR}" ldd "${qt}/lib/libQt6WebEngineCore.so.6" \
      "${qt}/plugins/platforms/libqxcb.so" 2>/dev/null | awk '/not found/ {print $1}' | sort -u
  }
  local -A pkg_for=([libsnappy.so.1]=libsnappy1v5 [libminizip.so.1]=libminizip1t64 [libxcb-cursor.so.0]=libxcb-cursor0)
  local missing=() still=() pkgs=() lib deb
  mapfile -t missing < <(missing_libs)
  if [ "${#missing[@]}" -gt 0 ]; then
    for lib in "${missing[@]}"; do
      [ -n "${pkg_for[${lib}]:-}" ] || die "Qt needs ${lib} (its package: apt-file search ${lib})"
      pkgs+=("${pkg_for[${lib}]}")
    done
    step "fetching ${pkgs[*]} into the venv (or system-wide: sudo apt install ${pkgs[*]})"
    mkdir -p "${VENV}/syslibs/debs" "${VENV}/syslibs/root"
    (cd "${VENV}/syslibs/debs" && apt-get download "${pkgs[@]}") \
      || die "apt-get download failed: sudo apt install ${pkgs[*]}"
    for deb in "${VENV}"/syslibs/debs/*.deb; do dpkg-deb -x "${deb}" "${VENV}/syslibs/root"; done
    mapfile -t still < <(missing_libs)
    [ "${#still[@]}" -eq 0 ] || die "Qt still misses: ${still[*]}"
  fi
}
setup_console

# ── 2. The vehicle side ─────────────────────────────────────────────────────
VPID=""
CPID=""
DONE_CLEANUP=0
cleanup() {
  [ "${DONE_CLEANUP}" = "0" ] || return 0
  DONE_CLEANUP=1
  if [ -n "${CPID}" ]; then kill "${CPID}" 2>/dev/null || true; fi
  [ -n "${VPID}" ] || return 0
  heading "stopping the vehicle side"
  # Its own process group (setsid, below): the relay's trap removes the container,
  # and nothing of it outlives this script. KILL after 20 s if it hangs.
  kill -TERM -- "-${VPID}" 2>/dev/null || true
  ( sleep 20; kill -KILL -- "-${VPID}" 2>/dev/null ) &
  local dog=$! n
  wait "${VPID}" 2>/dev/null || true
  for n in $(seq 1 30); do
    kill -0 -- "-${VPID}" 2>/dev/null || break
    sleep 0.5
  done
  kill "${dog}" 2>/dev/null || true
  ok "stopped: the drive Teensy gives the tracks back to the remote"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [ "${VEHICLE}" != "none" ]; then
  heading "the vehicle side"
  # A second drive node would fight the first for the Teensy, a second rosbridge for
  # the port: if either is up, what runs here is used as it is.
  up=()
  down=()
  if [ -n "$(ss -ltnH 'sport = :9090' 2>/dev/null || true)" ]; then up+=("rosbridge"); else down+=("rosbridge :9090, so the console cannot connect (./scripts/run/operate/mission.sh)"); fi
  if pgrep -f '/drive_node[.]py( |$)' >/dev/null 2>&1; then up+=("drive"); else down+=("drive (./scripts/run/operate/drive.sh)"); fi
  running="${#up[@]}"
  if pgrep -f '/mission_node[.]py( |$)' >/dev/null 2>&1; then up+=("missions"); else down+=("missions (./scripts/run/operate/mission.sh)"); fi
  if [ "${running}" -gt 0 ]; then
    ok "already running here: ${up[*]}. Used as it is, and left running when the console closes"
    for d in "${down[@]}"; do warn "not running: ${d}"; done
  else
    # The RS485 adapter answers every program that opens it, and each gets SOME of
    # the bytes: a second reader would break speed_to_teensy.py's speed (the PID's
    # feedback) as well as its own. Whoever has it keeps it.
    if [ "${BUS}" = "1" ]; then
      holder="$(pgrep -af 'speed_to_teensy[.]py|RE[.]py (live|sniff|probe|scan)' 2>/dev/null | grep -v -- '--replay' | head -1 || true)"
      if [ -n "${holder}" ]; then
        warn "the RS485 adapter is in use (${holder#* }): no speed / gear / battery from it on the console"
        AUTONOMY_ARGS+=(--no-vehicle-bus)
      fi
    fi
    mkdir -p "$(dirname "${LOG}")"
    step "autonomy.sh ${AUTONOMY_ARGS[*]}"
    step "its output: ${LOG}"
    # setsid: its own process group, so cleanup() can stop all of it (the host side
    # of the relay, the compose client) without stopping this script.
    setsid "${UGV_REPO}/scripts/run/system/autonomy.sh" "${AUTONOMY_ARGS[@]}" </dev/null >"${LOG}" 2>&1 &
    VPID=$!
  fi
fi

# ── 3. The console ──────────────────────────────────────────────────────────
heading "the console: ws://${HOST}:9090"
qpa=()
if [ -n "${DISPLAY:-}" ] && [ -z "${QT_QPA_PLATFORM:-}" ]; then
  qpa=(QT_QPA_PLATFORM=xcb)                       # X11: where Qt WebEngine is most reliable
fi
env "${qpa[@]}" LD_LIBRARY_PATH="${LIBDIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" \
  "${VENV}/bin/python" "${GCS}/ugv_gcs.py" --host "${HOST}" "${CONSOLE_ARGS[@]}" &
CPID=$!

if [ -n "${VPID}" ]; then
  finished=""
  wait -n -p finished "${CPID}" "${VPID}" || true
  if [ "${finished}" = "${VPID}" ]; then
    VPID=""
    warn "the vehicle side stopped by itself. The end of ${LOG}:"
    tail -n 15 "${LOG}" | sed -e 's/\x1b\[[0-9;]*m//g' -e 's/^/       /'
    wait "${CPID}" || true
  fi
else
  wait "${CPID}" || true
fi
CPID=""
