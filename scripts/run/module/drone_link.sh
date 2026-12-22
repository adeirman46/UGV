#!/usr/bin/env bash
# The drones for the console's DRONE mode (the APK on a phone or tablet, over Tailscale; the desktop console): the
# drone ground station (~/Reverse-Engineer-Drone-SJRC-F22S2, dgx-spark/pindad_gcs) without its own window, holding
# each drone's USB bridge on the DGX's Ethernet (ESP32-P4: drone 1 at 192.168.50.2, drone 2 at 192.168.50.4) and
# serving the console on ws://<DGX>:9092/ws: telemetry, sticks, take off / land / home / stop, missions, the swarm.
# The drone's camera goes to the console as H.264 over WebRTC (encoded again on the GPU, for MediaMTX: this starts
# video_relay.sh if it is not running), or as small JPEGs from here where that does not play.
#
#   ./scripts/run/module/drone_link.sh                 in the foreground (Ctrl-C stops it)
#   ./scripts/run/module/drone_link.sh --background    detached, unless it already runs; started again if it ends
#   ./scripts/run/module/drone_link.sh --status        running? the drones, the consoles connected
#   ./scripts/run/module/drone_link.sh --stop
#   ./scripts/run/module/drone_link.sh --sim           two simulated drones instead (no hardware: to try it out)
#   ./scripts/run/module/drone_link.sh --links "tcp://192.168.50.2:9000"     one drone, or other bridges
#   ./scripts/run/module/drone_link.sh --port 9092
#
# Only this computer and its Tailscale network may connect (and, from a browser, only the console's own pages).
# A bridge serves one ground station at a time: while this runs, the drone window on the DGX desktop (run-gui.sh,
# the "Drone 1 · ESP32-P4" icon) cannot have the same drone; --stop first, or fly from the console's DRONE mode.
# Where things are: PINDAD_DRONE_REPO (default ~/Reverse-Engineer-Drone-SJRC-F22S2), PINDAD_PYTHON (default
# ~/drone-re/venv-qt/bin/python, else python3), PINDAD_GST and PINDAD_LIBS (as run-gui.sh). Log:
# ~/.cache/ugv/drone/drone_link.log. Photos, videos and flight logs: ~/Pindad UGV-UAV/Drone N/.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

REPO="${PINDAD_DRONE_REPO:-${HOME}/Reverse-Engineer-Drone-SJRC-F22S2}"
RUN_DIR="${HOME}/.cache/ugv/drone"
PIDFILE="${RUN_DIR}/drone_link.pid"
LOG="${RUN_DIR}/drone_link.log"
PORT=9092
LINKS="tcp://192.168.50.2:9000?mac=e8:f6:0a:e8:c6:43 tcp://192.168.50.4:9000"   # drone 1's board also found by its MAC (a router's DHCP address)
MODE=run
ORIG_ARGS=("$@")
while [ $# -gt 0 ]; do
  case "${1}" in
    --background) MODE=background ;;
    --status)     MODE=status ;;
    --stop)       MODE=stop ;;
    --sim)        LINKS="sim" ;;
    --links)      shift; LINKS="${1:-}" ;;
    --port)       shift; PORT="${1:-}" ;;
    --supervised) MODE=supervised ;;   # (internal: --background runs this)
    -h|--help)    sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)            die "unknown option: ${1}" ;;
  esac
  shift
done
[[ "${PORT}" =~ ^[0-9]+$ ]] || die "--port: a number"

in_container && die "drone_link.sh runs on the host (the drones' bridges and the drone ground station are there)"

running_pid() {
  local pid
  pid="$(cat "${PIDFILE}" 2>/dev/null || true)"
  [ -n "${pid}" ] && [ -r "/proc/${pid}/cmdline" ] && tr '\0' ' ' < "/proc/${pid}/cmdline" | grep -q "drone_link.sh" \
    && { echo "${pid}"; return 0; }
  return 1
}

case "${MODE}" in
  status)
    if pid="$(running_pid)"; then
      ok "drone link running (pid ${pid}): ws://<this machine>:${PORT}/ws"
      curl -sf --max-time 3 "http://127.0.0.1:${PORT}/status" 2>/dev/null | python3 -c '
import json, sys
s = json.load(sys.stdin)
for d in s["drones"]:
    print("     %-8s %-28s %s" % (d["name"], d["spec"], "live" if d["fresh"] else "remote connected, no drone data" if d["connected"] else "not connected"))
print("     consoles connected: %d" % s["consoles"])' || warn "it does not answer on :${PORT} yet (log: ${LOG})"
    else
      warn "the drone link is not running (./scripts/run/module/drone_link.sh --background)"
    fi
    exit 0 ;;
  stop)
    if pid="$(running_pid)"; then kill "${pid}" && ok "drone link stopped (pid ${pid}): the drones hover without sticks, their remotes fly them"
    else ok "the drone link was not running"; fi
    rm -f "${PIDFILE}"
    exit 0 ;;
  background)
    if pid="$(running_pid)"; then ok "drone link: up (pid ${pid})"; exit 0; fi
    mkdir -p "${RUN_DIR}" && chmod 700 "${RUN_DIR}"
    args=()
    for a in "${ORIG_ARGS[@]}"; do [ "${a}" = "--background" ] || args+=("${a}"); done
    setsid nohup "${BASH_SOURCE[0]}" --supervised "${args[@]}" > "${LOG}" 2>&1 < /dev/null &
    step "drone link (the console's DRONE mode, ws://<this machine>:${PORT}/ws): starting in the background (log: ~/.cache/ugv/drone/drone_link.log)"
    # the drone's camera as WebRTC for the phone goes through MediaMTX: there if it is not yet
    "${UGV_REPO}/scripts/run/module/video_relay.sh" --background >/dev/null 2>&1 || warn "video relay (WebRTC): not started; JPEG only"
    exit 0 ;;
esac

# run (or supervised): in the foreground
if [ "${MODE}" = run ] && pid="$(running_pid)"; then die "the drone link already runs (pid ${pid}): --stop first"; fi
[ -d "${REPO}/dgx-spark/pindad_gcs" ] || die "no drone ground station at ${REPO} (PINDAD_DRONE_REPO)"
py="${PINDAD_PYTHON:-${HOME}/drone-re/venv-qt/bin/python}"
[ -x "${py}" ] || py="$(command -v python3)"
libs="${PINDAD_LIBS:-${HOME}/drone-re/tools/qt-libs}/root/usr/lib/aarch64-linux-gnu"
gst="${PINDAD_GST:-${HOME}/drone-re/tools/gst-local}"
[ -d "${libs}" ] && export LD_LIBRARY_PATH="${libs}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [ -d "${gst}/plugins" ]; then   # the H.265 parser and decoder plugins set up without root (as run-gui.sh)
  export GST_PLUGIN_PATH="${gst}/plugins${GST_PLUGIN_PATH:+:${GST_PLUGIN_PATH}}"
  export LD_LIBRARY_PATH="${gst}/root/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi
export PYTHONUNBUFFERED=1

read -r -a links <<< "${LINKS}"
if [ "${LINKS}" = sim ]; then set -- --swarm sim
elif [ "${#links[@]}" -eq 2 ]; then set -- --swarm "${links[@]}"
elif [ "${#links[@]}" -eq 1 ]; then set -- --link "${links[0]}"
else die "--links: one or two links (tcp://HOST:9000)"; fi

# a bridge serves one ground station: not while the DGX's own drone window has it
for l in "${links[@]}"; do
  [ "${l}" = sim ] && continue
  pat="$(printf '%s' "${l}" | sed 's/[][\\.*^$?+(){}|]/\\&/g')"   # the link as plain text (it may hold ?mac=)
  if other="$(pgrep -f -- "[p]indad_gcs .*${pat}" | while read -r p; do tr '\0' ' ' < "/proc/${p}/cmdline" | grep -q -- "--serve" || echo "${p}"; done | head -n 1)" \
     && [ -n "${other}" ]; then
    die "the drone window on this computer has ${l} (process ${other}): close it first (a bridge serves one ground station)"
  fi
done

heading "drone link: ws://<this machine>:${PORT}/ws for the console's DRONE mode (${LINKS})"
cd "${REPO}/dgx-spark"
if [ "${MODE}" = run ]; then
  exec "${py}" -m pindad_gcs --serve "${PORT}" --rtsp-port 8564 "$@"
fi
# supervised (--background): started again if it ends by itself (a crash: the drones hover meanwhile)
mkdir -p "${RUN_DIR}" && chmod 700 "${RUN_DIR}"
echo $$ > "${PIDFILE}"
child=""
stopping=0
trap 'stopping=1; [ -n "${child}" ] && kill -TERM "${child}" 2>/dev/null; wait "${child}" 2>/dev/null; rm -f "${PIDFILE}"; exit 0' TERM INT
while :; do
  "${py}" -m pindad_gcs --serve "${PORT}" --rtsp-port 8564 "$@" &   # the drones' RTSP from 8564: not 8554
  child=$!
  wait "${child}"
  code=$?
  [ "${stopping}" = 1 ] && break
  warn "the drone link ended (exit ${code}): starting it again in 3 s"
  sleep 3
done
