#!/usr/bin/env bash
# The rear camera (SIYI A2 mini): video in a window, tilt on W/S.
#
#   ./scripts/run/module/rear_camera.sh                    window; W/S tilt through the Teensy's PWM (pin 3)
#   ./scripts/run/module/rear_camera.sh --spring           tilt only while W/S is held (if it turns at a speed)
#   ./scripts/run/module/rear_camera.sh --sbus             also send S.Bus on pin 1 (off by default)
#   ./scripts/run/module/rear_camera.sh --control sdk      W/S through SIYI's SDK over Ethernet instead
#   ./scripts/run/module/rear_camera.sh --check            network + Teensy, no window (works over ssh)
#   ./scripts/run/module/rear_camera.sh --sweep [CH]       tilt PWM 1500 -> 1700 -> 1300 -> 1500, no window
#   ./scripts/run/module/rear_camera.sh --setup-net [IF]   give the DGX 192.168.144.100 on that port (permanent)
#   ./scripts/run/module/rear_camera.sh --flash            build + flash the Teensy (asks first if it runs other code)
#
# Keys: W/S tilt, space centre, [ ] change channel, q / Esc quit (SDK mode:
# hold W/S). Other options go to rear_camera_view.py.
#
#   camera --Ethernet TX+ TX- RX+ RX- (RJ45 1 2 3 6)--> DGX   rtsp://192.168.144.25:8554/main.264
#   camera <--S.Bus yellow-- Teensy 4.1 pin 1 (TX1) <--USB-- DGX   (off unless --sbus)
#   camera <--PWM brown (main harness)-- Teensy 4.1 pin 3   (the default tilt path: 50 Hz pulse following CH15)
#   camera <--SDK, UDP 37260-- DGX   (--control sdk; same cable as the video)
# Firmware: scripts/low_level_control/rear-camera. Python: ugv/tools/rear_camera.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

CAM_IP="${SIYI_CAM_IP:-192.168.144.25}"
HOST_IP="${SIYI_HOST_IP:-192.168.144.100}"
FW_DIR="${UGV_REPO}/scripts/low_level_control/rear-camera"
TOOLS="${UGV_PROJECT}/tools/rear_camera"

MODE=view; IFACE=""; SWEEP_CH=15; NO_SBUS=0; PASS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --check) MODE=check ;;
    --flash) MODE=flash ;;
    --sweep) MODE=sweep
             if [ -n "${2:-}" ] && [ "${2#-}" = "$2" ]; then SWEEP_CH="$2"; shift; fi ;;
    --setup-net) MODE=net
             if [ -n "${2:-}" ] && [ "${2#-}" = "$2" ]; then IFACE="$2"; shift; fi ;;
    --no-sbus) NO_SBUS=1; PASS+=("$1") ;;
    *) PASS+=("$1") ;;
  esac
  shift
done

# ── Helpers ─────────────────────────────────────────────────────────────────
# Both print nothing (and succeed) when there is no such board: set -o pipefail.
teensy_port()  { ls /dev/serial/by-id/*SIYI-SBUS* 2>/dev/null | head -1 || true; }
other_teensy() { ls /dev/serial/by-id/usb-Teensyduino_* 2>/dev/null | grep -v SIYI-SBUS | head -1 || true; }

# The interface already on the camera's subnet, if any.
cam_iface() {
  ip -4 -o addr show 2>/dev/null | awk '$4 ~ /^192\.168\.144\./ {print $2; exit}'
}

# Real wired ports (sysfs, as lidar.sh does it: not a list of name prefixes).
wired_ifaces() {
  local path
  for path in /sys/class/net/*; do
    [ -e "${path}/device" ] || continue
    [ -e "${path}/phy80211" ] || [ -e "${path}/wireless" ] && continue
    echo "${path##*/}"
  done
}

# pyserial on the host, as the user — through `sg dialout` when this login
# session predates being added to the group (the port is root:dialout 0660).
host_serial_py() {
  local port="$1"; shift
  if [ -n "${port}" ] && [ ! -w "${port}" ] \
     && [[ " $(id -nG "$(id -un)") " == *" dialout "* ]] && [[ " $(id -nG) " != *" dialout "* ]]; then
    sg dialout -c "$(printf '%q ' python3 "$@")"
  else
    python3 "$@"
  fi
}

# A couple of seconds of what a board prints, without sending it anything.
peek_serial() {
  host_serial_py "$1" "${TOOLS}/siyi_sbus.py" --port "$1" --peek 2>&1 | sed 's/^/       /' || true
}

preflight() {
  heading "rear camera: ${CAM_IP}"
  local iface port other
  local saved
  saved="$(nmcli -g connection.interface-name connection show ugv-rear-camera 2>/dev/null || true)"
  if iface="$(cam_iface)" && [ -n "${iface}" ]; then
    ok "${iface} is on the camera's network ($(ip -4 -o addr show dev "${iface}" | awk '$4 ~ /^192\.168\.144\./ {print $4; exit}'))"
  elif [ -n "${saved}" ]; then
    # NetworkManager takes the address off a port the moment its link drops.
    warn "${saved} has no link, so no address: camera unplugged, no 12 V, or TX±/RX± not on RJ45 pins 1 2 3 6"
    step "recent link changes on ${saved}:"
    journalctl -k --since "-10 min" --no-pager 2>/dev/null | grep "${saved}: carrier" | tail -4 \
      | sed 's/^/       /' || true
  else
    warn "no interface holds a 192.168.144.x address — run: $0 --setup-net"
  fi
  # The route first: with no link, the camera's address goes out through the
  # 4G router, and something there accepts TCP 8554 for any address at all.
  if ip -o route get "${CAM_IP}" 2>/dev/null | grep -q " via "; then
    warn "no direct route to ${CAM_IP} (it would go through the gateway) — skipping ping and RTSP"
  elif ping -c 1 -W 1 "${CAM_IP}" >/dev/null 2>&1; then
    ok "camera answers ping"
    # Large pings, fast: each one lost is a frame the cable corrupted. This is
    # the number that decides green/laggy video and lost tilt commands, and the
    # one to watch while re-wiring the RJ45 joint. A good cable loses 0.
    loss="$(ping -c 200 -i 0.01 -s 1400 -W 1 -q "${CAM_IP}" 2>/dev/null \
            | grep -oE '[0-9.]+% packet loss' | cut -d% -f1 || true)"
    if [ -z "${loss}" ]; then
      warn "link quality: could not measure"
    elif [ "${loss%.*}" -le 1 ]; then
      ok "link quality: ${loss}% of 200 large pings lost — the cable is good"
    else
      warn "link quality: ${loss}% of 200 large pings lost — the Ethernet joint corrupts data"
      step "that is the green/laggy video: re-twist yellow+green and blue+lilac up to the screws, or crimp an RJ45 plug"
    fi
    if timeout 2 bash -c "exec 3<>/dev/tcp/${CAM_IP}/8554" 2>/dev/null; then
      ok "RTSP port 8554 open"
    else
      warn "ping works but RTSP 8554 is closed — the camera may still be booting"
    fi
  else
    warn "no ping from ${CAM_IP}: 12 V on red/black? TX± RX± on RJ45 pins 1 2 3 6? link LED on the DGX port?"
  fi

  [ "${NO_SBUS}" = "1" ] && return 0
  port="$(teensy_port)"; other="$(other_teensy)"
  if [ -n "${port}" ]; then
    ok "Teensy: ${port}"
    if python3 -c "import serial" 2>/dev/null; then
      host_serial_py "${port}" "${TOOLS}/siyi_sbus.py" --port "${port}" --status 2>&1 | tail -1 | sed 's/^/       /' || true
    fi
  elif [ -n "${other}" ]; then
    warn "a Teensy is on USB, but not with the rear-camera firmware: ${other}"
    step "it says:"; peek_serial "${other}"
    step "flash it only if it is THE camera's board: $0 --flash"
  else
    warn "no Teensy on USB — tilt will not work (--no-sbus for video only)"
  fi
}

# ── --setup-net: a permanent address on the camera's port ───────────────────
if [ "${MODE}" = "net" ]; then
  heading "configuring a DGX port for the rear camera"
  if [ -z "${IFACE}" ]; then
    # The one wired port with a live link. The camera must be plugged in and
    # powered, so that the choice is the port it is on — not the LiDAR's.
    mapfile -t live < <(for i in $(wired_ifaces); do
      [ "$(cat "/sys/class/net/${i}/carrier" 2>/dev/null)" = "1" ] && echo "${i}"; done)
    case "${#live[@]}" in
      1) IFACE="${live[0]}" ;;
      0) die "no wired port has a link. Plug in and power the camera, or name the port: $0 --setup-net enP7s7" ;;
      *) die "several wired ports have a link (${live[*]}). Name the camera's: $0 --setup-net <port>" ;;
    esac
  fi
  [ -e "/sys/class/net/${IFACE}" ] || die "no such interface: ${IFACE}"

  # Plain nmcli when polkit allows it (a desktop user usually may); sudo if not.
  NMCLI=(nmcli)
  nmcli general permissions 2>/dev/null | grep -q "settings.modify.system[[:space:]]*yes" \
    || NMCLI=(sudo nmcli)

  # One NetworkManager profile per port is active at a time. If the LiDAR's
  # static profile owns this port (a switch carrying both), add the address to
  # it; a second profile would knock the LiDAR's address off.
  active="$(nmcli -g GENERAL.CONNECTION device show "${IFACE}" 2>/dev/null || true)"
  if [ -n "${active}" ] && [ "${active}" != "ugv-rear-camera" ] \
     && [ "$(nmcli -g ipv4.method connection show "${active}" 2>/dev/null)" = "manual" ]; then
    profile="${active}"
    step "adding ${HOST_IP}/24 to '${profile}', the static profile already on ${IFACE}"
    "${NMCLI[@]}" connection modify "${profile}" +ipv4.addresses "${HOST_IP}/24" \
      || die "NetworkManager refused"
  else
    # Static and permanent, not `ip addr add`: NetworkManager's DHCP profile on
    # this port would remove a hand-added address at its next renewal.
    # never-default: the camera's network must not take the route to the
    # internet away from the Wi-Fi.
    profile=ugv-rear-camera
    step "creating profile '${profile}' on ${IFACE}"
    "${NMCLI[@]}" connection delete "${profile}" >/dev/null 2>&1 || true
    "${NMCLI[@]}" connection add type ethernet ifname "${IFACE}" con-name "${profile}" \
         ipv4.method manual ipv4.addresses "${HOST_IP}/24" ipv4.never-default yes \
         ipv6.method ignore connection.autoconnect yes connection.autoconnect-priority 10 >/dev/null \
      || die "NetworkManager refused"
  fi
  # Saved either way. With no cable or no 12 V there is no link to bring up,
  # and NetworkManager starts the profile by itself when one appears.
  if "${NMCLI[@]}" connection up "${profile}" >/dev/null 2>&1; then
    ok "${IFACE} now holds:"
    ip -4 addr show dev "${IFACE}" | grep "inet " | sed 's/^/     /' || true
  else
    ok "saved '${profile}' on ${IFACE}: it comes up by itself once the camera's link does"
    warn "${IFACE} has no link now — camera unplugged, unpowered, or TX±/RX± not on RJ45 pins 1 2 3 6"
  fi
  step "now: $0 --check"
  exit 0
fi

# ── --flash: build and upload the firmware, on the host ─────────────────────
if [ "${MODE}" = "flash" ]; then
  in_container && die "run --flash on the host: its PlatformIO already has the Teensy toolchain"
  PIO="$(command -v pio || true)"
  [ -n "${PIO}" ] || PIO="${HOME}/.platformio/penv/bin/pio"
  [ -x "${PIO}" ] || die "PlatformIO not found (pip install platformio, or the VS Code extension)"

  heading "rear-camera firmware -> Teensy"
  n="$(ls /dev/serial/by-id/usb-Teensyduino_* 2>/dev/null | wc -l || true)"
  [ "${n}" -le 1 ] || die "${n} Teensys on USB. Unplug all but the camera's: the loader flashes whichever it finds"
  other="$(other_teensy)"
  if [ -n "${other}" ]; then
    warn "this REPLACES the firmware on ${other}"
    step "which right now says:"; peek_serial "${other}"
    if [ "${UGV_YES:-0}" != "1" ]; then
      [ -t 0 ] || die "not a terminal; UGV_YES=1 to flash without asking"
      read -r -p "   Is this the rear camera's own Teensy? Flash it? [y/N] " answer
      case "${answer}" in y|Y|yes) ;; *) die "not flashed" ;; esac
    fi
  fi
  if ! grep -qs "16c0" /etc/udev/rules.d/*.rules /lib/udev/rules.d/*.rules; then
    warn "no Teensy udev rule: the upload may fail with a permission error. Install it once:"
    step "sudo curl -fsSL https://www.pjrc.com/teensy/00-teensy.rules -o /etc/udev/rules.d/00-teensy.rules && sudo udevadm control --reload"
  fi
  ( cd "${FW_DIR}" && "${PIO}" run -t upload ) || die "upload failed (if nothing happened: press the Teensy's button once, then run this again)"
  for _ in $(seq 1 20); do
    port="$(teensy_port)"
    [ -n "${port}" ] && break
    sleep 0.5
  done
  [ -n "${port:-}" ] || die "flashed, but no SIYI-SBUS device appeared on USB"
  ok "running: ${port}"
  host_serial_py "${port}" "${TOOLS}/siyi_sbus.py" --port "${port}" --status 2>&1 | tail -1 | sed 's/^/     /' || true
  exit 0
fi

# ── --check / --sweep: no window, so on the host (needs only pyserial) ──────
if [ "${MODE}" = "check" ]; then
  preflight
  exit 0
fi
if [ "${MODE}" = "sweep" ]; then
  port="$(teensy_port)"
  [ -n "${port}" ] || die "no SIYI-SBUS Teensy on USB ($0 --check says why)"
  python3 -c "import serial" 2>/dev/null || die "the host needs pyserial: sudo apt install python3-serial"
  heading "sweeping S.Bus CH${SWEEP_CH} — watch the camera"
  host_serial_py "${port}" "${TOOLS}/siyi_sbus.py" --port "${port}" --sweep "${SWEEP_CH}"
  exit $?
fi

# ── The window: in the container, whose Ubuntu OpenCV has a GUI ─────────────
if ! in_container; then
  [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] || die "no display: the window needs a desktop. --check and --sweep work without one."
  # Once, not again when common.sh re-runs this under `sg docker`.
  [ "${UGV_SG_DOCKER:-0}" = "1" ] || preflight
  # The port found here and handed over, so the container never has to guess.
  port="$(teensy_port)"
  if [ "${NO_SBUS}" = "0" ] && [ -n "${port}" ]; then
    PASS=(--port "${port}" "${PASS[@]}")
  fi
  if [ "${UGV_HOST:-0}" != "1" ]; then
    relay_to_container "${PASS[@]}" || true
    in_container || die "the window needs the ugv container's OpenCV, and it could not be started (see above). UGV_HOST=1 runs it here anyway."
  fi
fi

heading "rear camera — W/S tilt, space centre, q quit"
exec python3 "${TOOLS}/rear_camera_view.py" "${PASS[@]}"
