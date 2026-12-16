#!/usr/bin/env bash
# The CUAV V6X flight controller: its IMU and GNSS, as the vehicle's IMU and GNSS.
#
#   ./scripts/run/module/fcu.sh                  the ROS node: /ugv/imu/data, /ugv/gnss/fix
#   ./scripts/run/module/fcu.sh --setup-net      ONCE: this machine on the V6X's network (10.41.10.1/24)
#   ./scripts/run/module/fcu.sh --probe          NO ROS: is the board talking, and what does it say?
#   ./scripts/run/module/fcu.sh --find           what sends MAVLink on the wire, at any address (needs root:
#                                                done in a container; the V6X says nothing? start here)
#   ./scripts/run/module/fcu.sh --url /dev/serial/by-id/usb-Auterion_PX4_FMU_v6X.x_0-if00    a V6X on USB
#   ./scripts/run/module/fcu.sh --url udpin:0.0.0.0:14540    through a MAVLink router
#
# It replaces the STM32 sensor hub. Same topics, same frames, so the EKF and
# everything after it work unchanged.
#
# ON ETHERNET since 2026-12-16: V6X -> the vehicle's switch (TP-Link TL-SG1016DE) ->
# the DGX's wired port, with the LiDAR, the cameras and the two Teensys. PX4 1.17
# talks MAVLink there on UDP 14540 (MAV_2_*), at 10.41.10.2 when no DHCP server
# answers. The DGX needs an address on that network, once: --setup-net puts
# 10.41.10.1/24 into the profile that already owns the port (pindad-bridge), beside
# 192.168.50.1 and the LiDAR's 192.168.1.5 (restart.sh does it when it is missing).
# The url is ugv_fcu's config/fcu.yaml (eth:10.41.10.2:14540); UGV_FCU_URL overrides
# it for the whole stack.
#
# ONE PROGRAM AT A TIME reads the V6X: the stack's ugv_fcu has UDP 14540 (or the USB
# port), and a second one is refused ("in use"). QGroundControl goes through the
# node: it relays MAVLink both ways on UDP 14550, which QGC auto-connects to.
#
# NO QGROUNDCONTROL NEEDED FOR SETUP. On every connection the node checks the PX4
# parameters a GPS needs (SYS_HAS_GPS 1, EKF2_GPS_CTRL 7, GPS_SAT_INFO 1) and sets
# any that differ, rebooting the V6X once (~10 s) if one of them needs it. With
# them at 0, PX4 ignores a GPS that has satellites: "No valid global position".
# On USB: if QGC is open when the V6X is plugged in, it takes the port first: in QGC,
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

PROBE=0; FIND=0; SETUP_NET=0; URL=""; prev=""; NET_IP=""
for a in "$@"; do
  if [ "${prev}" = "--url" ]; then URL="${a}"; prev=""; continue; fi
  if [ "${prev}" = "--setup-net" ]; then
    case "${a}" in [0-9]*.[0-9]*.[0-9]*.[0-9]*) NET_IP="${a}"; prev=""; continue ;; esac
    prev=""
  fi
  case "${a}" in
    --probe)     PROBE=1 ;;
    --find)      FIND=1 ;;
    --setup-net) SETUP_NET=1; prev="--setup-net" ;;
    --url)       prev="--url" ;;
    *)           die "unknown option: ${a}" ;;
  esac
done
[ "${prev}" = "--url" ] && die "--url needs a value"

busy_hint() {
  case "${URL:-$(fcu_url)}" in /dev/*) ;; *) return 0 ;; esac   # only a USB port can be held
  local holder
  holder="$(fuser /dev/ttyACM* 2>/dev/null | tr -s ' ' || true)"
  if pgrep -x QGroundControl >/dev/null 2>&1; then
    warn "QGroundControl is running and probably holds the V6X's USB port."
    warn "close it, run this, then reopen it — it reconnects through UDP 14550."
  elif [ -n "${holder}" ]; then
    warn "something holds the serial port: ${holder}"
  fi
}

# ── --setup-net: this machine on the V6X's network, for good ────────────────
# x.y.z.1/24 for a V6X at x.y.z.n (10.41.10.1 for PX4's 10.41.10.2), into the
# NetworkManager profile of the vehicle's wired port, as lidar.sh --setup-net does
# for the LiDAR: NetworkManager, not `ip addr add` (it drops addresses it did not
# set), and the profile that already owns the port (a second profile would take
# the port and the vehicle network on it). The port need not have a link now.
if [ "${SETUP_NET}" = "1" ]; then
  v6x="${NET_IP}"
  if [ -z "${v6x}" ]; then
    url="${URL:-$(fcu_url)}"
    case "${url}" in eth:*) v6x="${url#eth:}"; v6x="${v6x%%:*}" ;; *) v6x=10.41.10.2 ;; esac
  fi
  host_ip="${v6x%.*}.1"; [ "${host_ip}" = "${v6x}" ] && host_ip="${v6x%.*}.2"
  heading "this machine as ${host_ip}/24, beside the V6X (${v6x})"
  if fcu_net_ok "eth:${v6x}:0" >/dev/null; then
    ok "already on ${v6x%.*}.0/24: $(ip -4 -o addr show | awk -v n="${v6x%.*}." 'index($4, n) == 1 {print $2, $4}' | head -1)"
    exit 0
  fi
  command -v nmcli >/dev/null 2>&1 || die "no nmcli here: run it on the host (the DGX), not in a container"
  NMCLI=(nmcli)
  nmcli general permissions 2>/dev/null | grep -q "settings.modify.system[[:space:]]*yes" || NMCLI=(sudo nmcli)
  # The profile: the one active on a wired port with a fixed address (the vehicle network), else the wired
  # profile with a fixed address that autoconnects first (the port can be unplugged now).
  profile=""; iface=""
  while IFS=: read -r name dev; do
    [ -n "${dev}" ] || continue
    [ "$(nmcli -g ipv4.method connection show "${name}" 2>/dev/null)" = "manual" ] || continue
    profile="${name}"; iface="${dev}"; break
  done < <(nmcli -t -f NAME,DEVICE,TYPE connection show --active 2>/dev/null | awk -F: '$3 == "802-3-ethernet" {print $1 ":" $2}')
  if [ -z "${profile}" ]; then
    best=-100000
    while IFS= read -r name; do
      [ "$(nmcli -g ipv4.method connection show "${name}" 2>/dev/null)" = "manual" ] || continue
      prio="$(nmcli -g connection.autoconnect-priority connection show "${name}" 2>/dev/null)"
      if [ "${prio:-0}" -gt "${best}" ]; then
        best="${prio:-0}"; profile="${name}"
        iface="$(nmcli -g connection.interface-name connection show "${name}" 2>/dev/null)"
      fi
    done < <(nmcli -t -f NAME,TYPE connection show 2>/dev/null | awk -F: '$2 == "802-3-ethernet" {print $1}')
  fi
  [ -n "${profile}" ] || die "no wired profile with a fixed address (the vehicle network) to add it to; make one, or: nmcli connection modify <profile> +ipv4.addresses ${host_ip}/24"
  step "adding ${host_ip}/24 to '${profile}' (${iface:-its port})"
  "${NMCLI[@]}" connection modify "${profile}" +ipv4.addresses "${host_ip}/24" || die "NetworkManager refused"
  if [ -n "${iface}" ] && nmcli -t -f DEVICE connection show --active 2>/dev/null | grep -qx "${iface}"; then
    # reapply, not `connection up`: the address goes on without taking the port down and up
    "${NMCLI[@]}" device reapply "${iface}" >/dev/null 2>&1 \
      || warn "saved, not applied live: it comes with the profile's next activation"
    ip -4 addr show dev "${iface}" | grep "inet " | sed 's/^/     /' || true
  else
    ok "saved: it comes up with '${profile}' when ${iface:-the port} has a link"
  fi
  step "undo: nmcli connection modify '${profile}' -ipv4.addresses ${host_ip}/24"
  exit 0
fi

# ── --find: every MAVLink sender on the wire (raw sockets: root) ────────────
if [ "${FIND}" = "1" ]; then
  heading "MAVLink on the wire"
  probe="${UGV_PROJECT}/tools/monitor/fcu_probe.py"
  args=(--find --seconds 8)
  [ -n "${URL}" ] && args+=(--url "${URL}")
  if [ -z "${UGV_SERVICE:-}" ]; then   # the image for this machine, as relay_to_container finds it
    # shellcheck source=../../lib/platform.sh
    source "${UGV_REPO}/scripts/lib/platform.sh" >/dev/null 2>&1 || true
    UGV_SERVICE="${UGV_PLATFORM:-dgx}"
  fi
  if [ "$(id -u)" = "0" ]; then
    exec python3 -I "${probe}" "${args[@]}"
  elif command -v docker >/dev/null 2>&1 && docker image inspect "ugv:${UGV_SERVICE}" >/dev/null 2>&1; then
    # A throwaway container: root, the host's ports, raw sockets; the repo read-only. Nothing else is touched.
    exec docker run --rm --network host --cap-add NET_RAW -u 0 -v "${UGV_REPO}:/workspace:ro" \
      --entrypoint python3 "ugv:${UGV_SERVICE}" -I "/workspace/ugv/tools/monitor/fcu_probe.py" "${args[@]}"
  else
    exec sudo python3 -I "${probe}" "${args[@]}"
  fi
fi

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
