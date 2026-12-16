#!/usr/bin/env bash
# Everything again, in one go: stop every autonomy stack (the boot service's and any started by hand), flash
# the drive Teensy, start the boot service again, open a new rviz and a new semantics view. Use it after
# changing code or firmware, after a swapped Teensy, or when the vehicle is in a strange state.
#
#   ./scripts/run/system/restart.sh                  stop all, flash the Teensy, start, new windows
#   ./scripts/run/system/restart.sh --if-changed     flash only if src/ or the board changed (as at boot)
#   ./scripts/run/system/restart.sh --no-flash       do not touch the Teensy
#   ./scripts/run/system/restart.sh --no-windows     no rviz / semantics view
#   ./scripts/run/system/restart.sh --stop           stop everything, start nothing (autonomy.sh by hand then)
#   ./scripts/run/system/restart.sh --dry-run        only say what it would do
#
# Run it as yourself (not with sudo): it asks for your password once, for systemctl.
# The vehicle must be standing still: the drive stops while it restarts (a minute or two until FAST-LIO2 and
# the VLM are back; the phone app reconnects by itself).
#
# Also, once: the Starlink/4G switcher (the app's 4G / STARLINK switch) becomes a boot service if it is not
# one yet (--wifi IFACE: the DGX's Wi-Fi, wlP9s9; --no-gateway: leave it alone). Started by hand, it was gone
# after each reboot and the app said "No answer from the gateway switcher" (2026-12-13).
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

SERVICE=ugv-autonomy
AUTOSTART="${UGV_REPO}/scripts/setup/machine/autostart.sh"
WINDOWS="${UGV_REPO}/scripts/run/inspect/windows.sh"
GATEWAY="${UGV_REPO}/scripts/setup/machine/gateway_switcher.sh"
FLASH=force; WIN=1; START=1; DRY=0; GW=1; WIFI=wlP9s9
while [ $# -gt 0 ]; do
  case "${1}" in
    --if-changed) FLASH=changed ;;
    --no-flash)   FLASH=no ;;
    --no-windows) WIN=0 ;;
    --stop)       START=0; WIN=0 ;;
    --no-gateway) GW=0 ;;
    --wifi)       [ $# -ge 2 ] || die "--wifi needs the interface (ip -br link)"; WIFI="${2}"; shift ;;
    --dry-run)    DRY=1 ;;
    *)            die "unknown option: ${1} (--help)" ;;
  esac
  shift
done
not_root

do_() {   # do_ <command...>: run it, or with --dry-run only say it
  if [ "${DRY}" = "1" ]; then step "would run: $*"; return 0; fi
  "$@"
}

# The autonomy stacks: ugv-run-* containers running autonomy.sh. Your own ugv-run-* (the VLM, SAM 3, a camera
# started by hand) run other scripts and are left alone.
stack_containers() {
  local n
  for n in $(docker ps --format '{{.Names}}' 2>/dev/null | grep '^ugv-run-' || true); do
    docker inspect -f '{{join .Args " "}}' "${n}" 2>/dev/null | grep -q 'run/system/autonomy\.sh' && echo "${n}"
  done
  return 0
}

# autonomy.sh started by hand in a terminal, on this machine (not the copies inside the containers).
hand_stacks() {
  local p me svc
  me="$(readlink /proc/self/ns/pid)"
  svc="$(systemctl show -p MainPID --value "${SERVICE}" 2>/dev/null || true)"
  for p in $(pgrep -f '[r]un/system/autonomy\.sh' 2>/dev/null || true); do
    [ "${p}" = "${svc}" ] && continue                                           # the service's own
    [ "$(readlink "/proc/${p}/ns/pid" 2>/dev/null)" = "${me}" ] || continue      # inside a container
    tr '\0' ' ' < "/proc/${p}/cmdline" 2>/dev/null | grep -q '^bash [^ ]*run/system/autonomy\.sh' || continue
    echo "${p}"
  done
  return 0
}

service_installed() { systemctl cat "${SERVICE}" >/dev/null 2>&1; }

# ── The password, once ──────────────────────────────────────────────────────
if [ "${DRY}" = "0" ]; then
  heading "restart: sudo asks for your password once (systemctl)"
  sudo -v || die "no sudo: nothing was changed"
  # Keep sudo's ticket while the flash and the wait run (they can take a few minutes).
  ( while kill -0 $$ 2>/dev/null; do sudo -n -v 2>/dev/null; sleep 50; done ) >/dev/null 2>&1 &
fi

# ── Stop everything ─────────────────────────────────────────────────────────
heading "stopping the autonomy stacks"
if [ -n "$(stack_containers)" ]; then
  do_ "${WINDOWS}" --close >/dev/null 2>&1 || true
fi
if systemctl is-active --quiet "${SERVICE}" 2>/dev/null; then
  step "the boot service (${SERVICE})"
  do_ sudo systemctl stop "${SERVICE}" || warn "systemctl stop ${SERVICE} failed"
else
  ok "the boot service is not running"
fi
pids="$(hand_stacks)"
if [ -n "${pids}" ]; then
  step "autonomy.sh started by hand (pid $(echo ${pids})): stopping it (its own exit removes its container)"
  # shellcheck disable=SC2086
  do_ kill -TERM ${pids} 2>/dev/null || true
fi
if [ "${DRY}" = "0" ]; then
  for _ in $(seq 40); do [ -z "$(stack_containers)" ] && [ -z "$(hand_stacks)" ] && break; sleep 1; done
fi
for c in $(stack_containers); do
  step "${c} is still up: docker stop ${c}"
  do_ docker stop -t 15 "${c}" >/dev/null || warn "could not stop ${c}"
done
if [ "${DRY}" = "0" ] && [ -n "$(stack_containers)" ]; then
  die "still running: $(stack_containers | tr '\n' ' ')(docker ps): nothing was flashed or started"
fi
ok "no autonomy stack is running (your other ugv-run-* containers were not touched)"

# The Teensy Loader app (PlatformIO's old upload, before teensy-cli in platformio.ini): it stays open and grabs
# the Teensy each time it enters its bootloader, so the flash below fails or the drive link drops.
if pgrep -f '[t]ool-teensy/teensy$' >/dev/null 2>&1; then
  step "closing the Teensy Loader app (it fights over the Teensy when it reboots)"
  do_ pkill -f '[t]ool-teensy/teensy$' || true
fi

# ── Flash the Teensy ────────────────────────────────────────────────────────
case "${FLASH}" in
  no)      heading "the drive Teensy: not flashed (--no-flash)" ;;
  *)
    heading "the drive Teensy"
    args=(--flash)
    [ "${FLASH}" = "force" ] && args+=(--force)
    [ "${DRY}" = "1" ] && args+=(--dry-run)
    if ! "${AUTOSTART}" "${args[@]}"; then
      warn "the flash FAILED: the vehicle starts with the firmware the Teensy had (journal above)."
      warn "  Again: ./scripts/setup/machine/autostart.sh --flash --force  (still failing: the button on the Teensy)"
    fi ;;
esac

if [ "${START}" = "0" ]; then
  heading "stopped (--stop): ./scripts/run/system/autonomy.sh by hand, or this script again to start the service"
  exit 0
fi

# ── The Starlink / 4G switcher, as a service ────────────────────────────────
if [ "${GW}" = "1" ]; then
  heading "the Starlink / 4G switcher"
  if systemctl is-active --quiet ugv-gateway-switcher 2>/dev/null; then
    ok "running as a service"
  elif systemctl is-enabled --quiet ugv-gateway-switcher 2>/dev/null; then
    do_ sudo systemctl restart ugv-gateway-switcher && ok "service restarted"
  else
    step "installing it as a boot service (once; it stays on the network the Wi-Fi is on now)"
    do_ sudo "${GATEWAY}" --wifi "${WIFI}" || warn "not installed: the app's 4G / STARLINK switch may get no answer"
  fi
fi

# ── The V6X's network ───────────────────────────────────────────────────────
# On Ethernet since 2026-12-16 (V6X -> the TL-SG1016DE switch -> enP7s7): the DGX needs an address on its network
# (10.41.10.1/24 beside PX4's 10.41.10.2), or ugv_fcu hears nothing: no IMU, no GPS, no odometry. Added once to
# the vehicle port's profile, as lidar.sh --setup-net does for the LiDAR.
fcu_ip=""
if ! fcu_ip="$(fcu_net_ok)"; then
  heading "the V6X's network (${fcu_ip%.*}.0/24): not on this machine yet"
  do_ "${UGV_REPO}/scripts/run/module/fcu.sh" --setup-net \
    || warn "not added: no IMU or GPS from the V6X -> ./scripts/run/module/fcu.sh --setup-net"
fi

# ── Start ───────────────────────────────────────────────────────────────────
heading "starting the vehicle (${SERVICE})"
if ! service_installed; then
  die "no boot service: sudo ./scripts/setup/machine/autostart.sh installs it (or ./scripts/run/system/autonomy.sh by hand)"
fi
do_ sudo systemctl reset-failed "${SERVICE}" 2>/dev/null || true
do_ sudo systemctl start "${SERVICE}" || die "systemctl start ${SERVICE} failed: journalctl -u ${SERVICE} -e"
if [ "${DRY}" = "1" ]; then
  step "would wait for its container and rosbridge :9090, then open rviz and the semantics view"
  exit 0
fi

# Its container (ugv-run-<the service's main PID>), then rosbridge :9090 (the app's link).
c=""
for _ in $(seq 300); do             # its own flash check runs first (quick: the stamp matches after ours)
  pid="$(systemctl show -p MainPID --value "${SERVICE}" 2>/dev/null || true)"
  if [ -n "${pid}" ] && [ "${pid}" != "0" ] && docker ps --format '{{.Names}}' | grep -qx "ugv-run-${pid}"; then
    c="ugv-run-${pid}"; break
  fi
  systemctl is-failed --quiet "${SERVICE}" && die "${SERVICE} failed: journalctl -u ${SERVICE} -e"
  sleep 1
done
[ -n "${c}" ] || die "no stack container after 5 min: journalctl -u ${SERVICE} -f"
ok "stack: ${c}"
step "waiting for rosbridge :9090 (the phone app's link; FAST-LIO2 and the VLM come up meanwhile)"
up=0
for _ in $(seq 180); do
  ss -ltn 2>/dev/null | grep -q ':9090 ' && { up=1; break; }
  docker ps --format '{{.Names}}' | grep -qx "${c}" || die "${c} stopped: journalctl -u ${SERVICE} -e"
  sleep 1
done
if [ "${up}" = "1" ]; then ok "rosbridge :9090 is up: the app connects"
else warn "rosbridge :9090 not up after 3 min (journalctl -u ${SERVICE} -f)"; fi

# ── The LiDAR's UDP ports ───────────────────────────────────────────────────
# The Livox driver binds fixed host ports 56100-56501 (MID360_config.json); the kernel hands the same numbers
# out as random ports (32768-60999) to anything that asks first. 2026-12-14: Nav2's behavior_server got 56101
# at start-up, the driver said "bind failed", and the stack ran with no LiDAR (no obstacles, no terrain map).
# Reserved once, nothing else gets them: /etc/sysctl.d/60-ugv-livox-ports.conf (see the warning below).
taken="$(ss -ulpn 2>/dev/null | grep -E ':(56[1-5]0[01]) ' | grep -v livox_ros_drive | sed -E 's/.*:(56[0-9]+) .*users:\(\("([^"]+)".*/\1 by \2/' | sort -u)"
if [ -n "${taken}" ]; then
  warn "the LiDAR's ports are taken: ${taken//$'\n'/, } -> NO LiDAR this run (restart again)"
  if ! grep -q 56100 /proc/sys/net/ipv4/ip_local_reserved_ports 2>/dev/null; then
    warn "for good (once): echo 'net.ipv4.ip_local_reserved_ports = 56100-56600' | sudo tee /etc/sysctl.d/60-ugv-livox-ports.conf && sudo sysctl --system"
  fi
elif ss -ulpn 2>/dev/null | grep -q 'livox_ros_drive'; then
  ok "LiDAR driver holds its ports"
fi

# ── The V6X on USB ──────────────────────────────────────────────────────────
# A V6X on USB (the bench, UGV_FCU_URL=/dev/...): one program at a time can hold the port. QGroundControl
# auto-connects to a Pixhawk and keeps it: then ugv_fcu reads nothing (2026-12-14). QGC: Application Settings >
# General > AutoConnect: untick Pixhawk, or close it. On Ethernet QGC goes through ugv_fcu's relay (UDP 14550).
case "$(fcu_url)" in
  /dev/*)
    for dev in /dev/serial/by-id/*PX4* /dev/serial/by-id/*Auterion*; do
      [ -e "${dev}" ] || continue
      holders="$(fuser "$(readlink -f "${dev}")" 2>/dev/null | xargs -r -n1 ps -o comm= -p 2>/dev/null | sort -u | tr '\n' ' ')"
      if echo "${holders}" | grep -qi 'qgroundcontrol'; then
        warn "QGroundControl holds the V6X (${dev##*/}): no IMU, GPS or odometry for the stack -> close QGroundControl"
      fi
      break
    done ;;
esac

# ── New windows ─────────────────────────────────────────────────────────────
if [ "${WIN}" = "1" ]; then
  heading "windows (rviz, the semantics view)"
  sleep 15                        # the nodes and TF first: rviz opened before them shows red errors
  if pgrep -f '[w]indows.sh --watch' >/dev/null 2>&1; then
    # The login's watcher opens them for each new stack: give it the time, open only what it has not.
    for _ in $(seq 20); do
      docker exec "${c}" pgrep -f '[r]viz2 -d ' >/dev/null 2>&1 && break
      sleep 1
    done
  fi
  "${WINDOWS}" || warn "the windows did not open: ./scripts/run/inspect/windows.sh"
fi

heading "state"
"${AUTOSTART}" --status
step "follow it: journalctl -u ${SERVICE} -f"
