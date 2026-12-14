#!/usr/bin/env bash
# The vehicle's windows on this desktop: rviz (config/autonomy.rviz: the scan, the terrain and its costmap,
# Nav2's plan) and the semantics view (SAM 3.1's overlay, the VLM's scene / notes / answer / prompt), for the
# autonomy stack the boot service runs (./scripts/setup/machine/autostart.sh). They open INSIDE that stack's
# container: nothing else starts, nothing is duplicated.
#
#   ./scripts/run/inspect/windows.sh                open them now
#   ./scripts/run/inspect/windows.sh --watch        and again each time the stack (re)starts (what the desktop
#                                                   login runs; a window you close stays closed until then)
#   ./scripts/run/inspect/windows.sh --no-rviz      only the semantics view (--no-semantics: only rviz)
#   ./scripts/run/inspect/windows.sh --close        close them
#   ./scripts/run/inspect/windows.sh --install      open them at every desktop login (~/.config/autostart)
#   ./scripts/run/inspect/windows.sh --uninstall    no more
#
# Log of --watch: ~/.cache/ugv/windows.log
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

MODE=open; RVIZ=1; SEMVIEW=1
while [ $# -gt 0 ]; do
  case "${1}" in
    --watch)        MODE=watch ;;
    --close)        MODE=close ;;
    --install)      MODE=install ;;
    --uninstall)    MODE=uninstall ;;
    --no-rviz)      RVIZ=0 ;;
    --no-semantics) SEMVIEW=0 ;;
    *)              die "unknown option: ${1}" ;;
  esac
  shift
done

DESKTOP="${XDG_CONFIG_HOME:-${HOME}/.config}/autostart/ugv-windows.desktop"
RVIZ_CFG=/workspace/ugv/src/high_level/bringup/ugv_bringup/config/autonomy.rviz
SEMVIEW_PY=/workspace/ugv/tools/semantics/semantics_view.py

case "${MODE}" in
  install)
    not_root
    mkdir -p "$(dirname "${DESKTOP}")"
    cat > "${DESKTOP}" <<EOF
[Desktop Entry]
Type=Application
Name=UGV windows
Comment=rviz and the semantics view for the autonomy stack the boot service runs
Exec=${UGV_REPO}/scripts/run/inspect/windows.sh --watch
X-GNOME-Autostart-enabled=true
X-GNOME-Autostart-Delay=5
Terminal=false
EOF
    ok "at every desktop login: ${DESKTOP}"
    exit 0 ;;
  uninstall)
    rm -f "${DESKTOP}"
    ok "no more windows at login"
    exit 0 ;;
esac

# The stack: the boot service's container (ugv-run-<its main PID>), else the only ugv-run-* running.
stack() {
  local pid name
  pid="$(systemctl show -p MainPID --value ugv-autonomy 2>/dev/null || true)"
  if [ -n "${pid}" ] && [ "${pid}" != "0" ] && docker ps --format '{{.Names}}' | grep -qx "ugv-run-${pid}"; then
    echo "ugv-run-${pid}"; return 0
  fi
  name="$(docker ps --format '{{.Names}}' | grep '^ugv-run-' || true)"
  [ "$(echo "${name}" | grep -c .)" = "1" ] && { echo "${name}"; return 0; }
  return 1
}

display() {   # this session's display, or the desktop's (:0) when run from elsewhere (ssh, the IDE)
  if [ -n "${DISPLAY:-}" ]; then echo "${DISPLAY}"; return 0; fi
  local s
  for s in /tmp/.X11-unix/X*; do [ -S "${s}" ] && { echo ":${s##*/X}"; return 0; }; done
  return 1
}

running() {   # running <container> <pattern>: is that window's process up in it?
  docker exec "${1}" pgrep -f -- "${2}" >/dev/null 2>&1
}

in_stack() {  # in_stack <container> <display> <command...>: started in the container, detached, as the user
  local c="${1}" d="${2}"; shift 2
  docker exec -d -u ugv -e DISPLAY="${d}" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/dds/fastdds_localhost.xml -e RMW_FASTRTPS_USE_QOS_FROM_XML=0 \
    "${c}" bash -c "source /opt/ros/jazzy/setup.bash; source /workspace/ugv/install/setup.bash; exec $*"
}

open_windows() {
  local c="${1}" d
  d="$(display)" || { warn "no desktop display (log in on the screen first)"; return 1; }
  # The container's user is you (same uid): the desktop lets it draw. Says so again in case it was reset.
  DISPLAY="${d}" xhost "+SI:localuser:$(id -un)" >/dev/null 2>&1 || true
  if [ "${RVIZ}" = "1" ]; then
    if running "${c}" "[r]viz2 -d ${RVIZ_CFG}"; then ok "rviz: already open"
    else in_stack "${c}" "${d}" "rviz2 -d ${RVIZ_CFG}" && ok "rviz: opening (config/autonomy.rviz)"; fi
  fi
  if [ "${SEMVIEW}" = "1" ]; then
    if running "${c}" "[s]emantics_view.py"; then ok "semantics view: already open"
    else in_stack "${c}" "${d}" "python3 ${SEMVIEW_PY}" && ok "semantics view: opening"; fi
  fi
}

case "${MODE}" in
  close)
    c="$(stack)" || die "no autonomy stack running"
    docker exec "${c}" pkill -f -- "[r]viz2 -d ${RVIZ_CFG}" 2>/dev/null || true
    docker exec "${c}" pkill -f -- "[s]emantics_view.py" 2>/dev/null || true
    ok "closed"
    exit 0 ;;
  open)
    c="$(stack)" || die "no autonomy stack running (sudo systemctl start ugv-autonomy, or ./scripts/run/system/autonomy.sh)"
    heading "windows for ${c}"
    open_windows "${c}"
    exit 0 ;;
  watch)
    mkdir -p "${HOME}/.cache/ugv"
    exec >> "${HOME}/.cache/ugv/windows.log" 2>&1
    heading "$(date '+%F %T') watching for the autonomy stack"
    last=""
    while true; do
      c="$(stack || true)"
      if [ -n "${c}" ] && [ "${c}" != "${last}" ]; then
        sleep 15                     # its nodes and TF first: rviz opened before them shows red errors
        if docker ps --format '{{.Names}}' | grep -qx "${c}"; then
          step "$(date '+%T') ${c}"
          open_windows "${c}" && last="${c}"
        fi
      elif [ -z "${c}" ]; then
        last=""
      fi
      sleep 5
    done ;;
esac
