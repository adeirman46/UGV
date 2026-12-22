#!/usr/bin/env bash
# The IP cameras as H.264 over WebRTC, for the phone (the APK, gcs_phone.sh): MediaMTX relays each camera's own
# H.264 untouched (no decoding, no re-encoding), the way the Raspberry Pi did. The phone plays it with its hardware
# decoder, on a connection of its own (UDP), not in front of the sticks on rosbridge. The desktop console cannot play
# H.264 (Qt WebEngine) and keeps the JPEG from ipcams.sh; the phone falls back to that JPEG too, on a slow link.
#
#   ./scripts/run/module/video_relay.sh                in the foreground (Ctrl-C stops it)
#   ./scripts/run/module/video_relay.sh --background   detached, unless it already runs (autonomy.sh does this)
#   ./scripts/run/module/video_relay.sh --status       running? which cameras, who watches
#   ./scripts/run/module/video_relay.sh --stop
#   ./scripts/run/module/video_relay.sh --check        which stream of each camera it would relay, and its codec
#
#   http://<vehicle>:8889/<camera>/whep   (cctv, rear, zoom; WebRTC media on 8189, UDP or TCP)
#
# The cameras and their logins: ugv_camera/config/ipcams.yaml and ipcams.local.yaml, as ipcams.sh reads them
# (ugv/tools/video/video_relay.py writes MediaMTX's config from them: ~/.cache/ugv/mediamtx/, mode 600). Each
# camera is opened only while someone watches it. MediaMTX itself: ~/.local/share/ugv/mediamtx/<version>/ (fetched
# from its GitHub release, checksum checked, the first time). Log: ~/.cache/ugv/mediamtx/mediamtx.log.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

MTX_VERSION="v1.22.1"
MTX_DIR="${HOME}/.local/share/ugv/mediamtx/${MTX_VERSION}"
MTX_BIN="${MTX_DIR}/bin/mediamtx"
RUN_DIR="${HOME}/.cache/ugv/mediamtx"
CONF="${RUN_DIR}/mediamtx.yml"
PIDFILE="${RUN_DIR}/mediamtx.pid"
LOG="${RUN_DIR}/mediamtx.log"
API="http://127.0.0.1:9997"

MODE=run
while [ $# -gt 0 ]; do
  case "${1}" in
    --background) MODE=background ;;
    --status)     MODE=status ;;
    --stop)       MODE=stop ;;
    --check)      MODE=check ;;
    --supervised) MODE=supervised ;;   # (internal: --background runs this)
    -h|--help)    sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)            die "unknown option: ${1}" ;;
  esac
  shift
done

in_container && die "video_relay.sh runs on the host (MediaMTX is not in the container)"

running_pid() {
  local pid
  pid="$(cat "${PIDFILE}" 2>/dev/null || true)"
  [ -n "${pid}" ] && [ -r "/proc/${pid}/cmdline" ] && tr '\0' ' ' < "/proc/${pid}/cmdline" | grep -q "mediamtx\|video_relay.sh --supervised" \
    && { echo "${pid}"; return 0; }
  return 1
}

fetch_mediamtx() {
  [ -x "${MTX_BIN}" ] && return 0
  need_cmd curl
  local arch url sums tgz
  case "$(uname -m)" in
    aarch64|arm64) arch=arm64 ;;
    x86_64)        arch=amd64 ;;
    *)             die "MediaMTX: no build for $(uname -m) here" ;;
  esac
  url="https://github.com/bluenviron/mediamtx/releases/download/${MTX_VERSION}"
  tgz="mediamtx_${MTX_VERSION}_linux_${arch}.tar.gz"
  step "fetching MediaMTX ${MTX_VERSION} (~30 MB, once) into ${MTX_DIR}"
  mkdir -p "${MTX_DIR}/dl" "${MTX_DIR}/bin"
  curl -fsSL -A "ugv-setup" -o "${MTX_DIR}/dl/${tgz}" "${url}/${tgz}" || die "MediaMTX download failed (${url}/${tgz})"
  curl -fsSL -A "ugv-setup" -o "${MTX_DIR}/dl/checksums.sha256" "${url}/checksums.sha256" || die "its checksums: download failed"
  sums="$(grep " ${tgz}\$" "${MTX_DIR}/dl/checksums.sha256" | awk '{print $1}')"
  [ -n "${sums}" ] && echo "${sums}  ${MTX_DIR}/dl/${tgz}" | sha256sum -c --quiet - \
    || die "MediaMTX: checksum mismatch, not used (${MTX_DIR}/dl)"
  tar -xzf "${MTX_DIR}/dl/${tgz}" -C "${MTX_DIR}/bin" mediamtx LICENSE || die "MediaMTX: unpacking failed"
  ok "MediaMTX ${MTX_VERSION}: ${MTX_BIN}"
}

case "${MODE}" in
  check)
    exec python3 "${UGV_PROJECT}/tools/video/video_relay.py" --check ;;
  status)
    if pid="$(running_pid)"; then
      ok "MediaMTX running (pid ${pid}), WebRTC on :8889"
      curl -sf "${API}/v3/paths/list" 2>/dev/null | python3 -c '
import json, sys
for p in json.load(sys.stdin).get("items", []):
    print("     %-6s %-8s %s" % (p["name"], "open" if p.get("ready") else "closed", "%d watching" % len(p.get("readers") or [])))' \
        || warn "its API (127.0.0.1:9997) does not answer"
    else
      warn "MediaMTX is not running (./scripts/run/module/video_relay.sh --background)"
    fi
    exit 0 ;;
  stop)
    if pid="$(running_pid)"; then kill "${pid}" && ok "MediaMTX stopped (pid ${pid})"; else ok "MediaMTX was not running"; fi
    rm -f "${PIDFILE}"
    exit 0 ;;
  background)
    if pid="$(running_pid)"; then ok "video relay (MediaMTX): up (pid ${pid})"; exit 0; fi
    mkdir -p "${RUN_DIR}" && chmod 700 "${RUN_DIR}"
    setsid nohup "${BASH_SOURCE[0]}" --supervised > "${LOG}" 2>&1 < /dev/null &
    step "video relay (MediaMTX, H.264 for the phone): starting in the background (log: ~/.cache/ugv/mediamtx/mediamtx.log)"
    exit 0 ;;
esac

# supervised (--background): MediaMTX kept running: started again 5 s after it ends (2026-12-17: it could not bind a
# port after a reboot and simply was not there), its config written again each time (cameras that came back), and
# every minute the cameras it was started without added once they answer (its API: nobody watching is interrupted).
if [ "${MODE}" = supervised ]; then
  if pid="$(running_pid)"; then die "MediaMTX already runs (pid ${pid}): --stop first"; fi
  fetch_mediamtx
  mkdir -p "${RUN_DIR}" && chmod 700 "${RUN_DIR}"
  echo $$ > "${PIDFILE}"
  child=""
  stopping=0
  trap 'stopping=1; [ -n "${child}" ] && kill -TERM "${child}" 2>/dev/null; wait "${child}" 2>/dev/null; rm -f "${PIDFILE}"; exit 0' TERM INT
  cd "${RUN_DIR}"                       # whatever it writes beside itself (a certificate) goes there, not in the repo
  while :; do
    heading "video relay: the IP cameras' H.264 -> WebRTC (http://<vehicle>:8889/<camera>/whep)"
    python3 "${UGV_PROJECT}/tools/video/video_relay.py" --write "${CONF}" || warn "no camera to relay now"
    "${MTX_BIN}" "${CONF}" &
    child=$!
    while kill -0 "${child}" 2>/dev/null; do
      for _ in $(seq 1 12); do kill -0 "${child}" 2>/dev/null || break; sleep 5; done
      kill -0 "${child}" 2>/dev/null && python3 "${UGV_PROJECT}/tools/video/video_relay.py" --add-missing >/dev/null 2>&1
    done
    wait "${child}" 2>/dev/null
    code=$?
    [ "${stopping}" = 1 ] && break
    warn "MediaMTX ended (exit ${code}): starting it again in 5 s"
    sleep 5
  done
  exit 0
fi

# run: in the foreground
if pid="$(running_pid)"; then die "MediaMTX already runs (pid ${pid}): --stop first"; fi
fetch_mediamtx
mkdir -p "${RUN_DIR}" && chmod 700 "${RUN_DIR}"
heading "video relay: the IP cameras' H.264 -> WebRTC (http://<vehicle>:8889/<camera>/whep)"
python3 "${UGV_PROJECT}/tools/video/video_relay.py" --write "${CONF}" \
  || die "no camera to relay (python3 ugv/tools/video/video_relay.py --check)"
echo $$ > "${PIDFILE}"
cd "${RUN_DIR}"                       # whatever it writes beside itself (a certificate) goes there, not in the repo
exec "${MTX_BIN}" "${CONF}"
