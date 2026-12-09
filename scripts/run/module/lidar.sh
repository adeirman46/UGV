#!/usr/bin/env bash
# The Livox MID-360, end to end: driver, then whatever you asked to see.
#
#   ./scripts/run/module/lidar.sh              driver + rviz (the point cloud, live)
#   ./scripts/run/module/lidar.sh --headless   driver only (on a vehicle)
#   ./scripts/run/module/lidar.sh --for-lio    publish CustomMsg, which FAST-LIO2 needs
#   ./scripts/run/module/lidar.sh --mount-check  its height and tilt, from the ground (vehicle LEVEL)
#   ./scripts/run/module/lidar.sh --hz 5       fewer, DENSER messages (see below)
#
# ── How many points you get ─────────────────────────────────────────────────
#
# The MID-360 emits a fixed ~200 000 points per second. That budget is the
# sensor's; nothing in software makes it larger. What --hz changes is how it is
# CUT UP:
#
#     --hz 10   (default)   ~20 000 points per message, 10 messages a second
#     --hz 5                ~40 000 points per message,  5 messages a second
#     --hz 20               ~10 000 points per message, 20 messages a second
#
# The scan pattern is NON-REPETITIVE: successive sweeps land in each other's
# gaps, so coverage builds with time rather than arriving all at once. One frame
# always looks stippled. Slower publishing looks denser per frame and adds
# latency; faster publishing is the opposite. For FAST-LIO2 leave it at 10 — the
# mapper accumulates anyway, and latency costs it more than frame density.
#   ./scripts/run/module/lidar.sh --check      is it on the network and healthy?
#   ./scripts/run/module/lidar.sh --setup-net  192.168.1.5 on the sensor's port, permanently
#   ./scripts/run/module/lidar.sh --status     what the SENSOR says about itself
#   ./scripts/run/module/lidar.sh --reboot     restart the sensor's firmware
#   ./scripts/run/module/lidar.sh --standby    stop the scan motor
#   ./scripts/run/module/lidar.sh --spin       start it again
#
# ── It keeps spinning ───────────────────────────────────────────────────────
#
# The MID-360 holds whatever work mode it was last given. The driver sets Normal
# at start; nothing used to set it back, so the scan module kept turning after
# every process had exited. Measured with no driver running at all: work state
# Normal, core temperature climbing from 50 C to 68. That is motor life and heat
# for nothing, and a plausible contributor to the scan-module faults this unit
# keeps reporting.
#
# So this script stops the motor when it stops. --no-standby opts out, for a
# vehicle that is restarting the stack and does not want the spin-up delay.
#
# The mode is kLivoxLidarWakeUp, not kLivoxLidarSleep — Livox's names read
# backwards here. Sleep is REFUSED by this unit (ret_code 3); WakeUp is the
# low-power state with the motor stopped, and it answers ret_code 0.
#
# The MID-360 is an ETHERNET device, not USB. It needs the host to hold a static
# address on its subnet: 192.168.1.5, with the sensor at 192.168.1.1xx where xx
# is the end of its serial number (ours: .125). On the DGX it shares the one
# wired port, enP7s7, with the vehicle network (profile pindad-bridge,
# 192.168.50.1), so 192.168.1.5 is a SECOND address in that profile rather than
# a profile of its own. `--setup-net` puts it there; `--check` finds the sensor
# by discovery and says what is missing.
#
# The point cloud is drawn in base_link: the sensor hangs upside down under the
# rear hoop, and the URDF's livox_joint turns it the right way up (lidar.rviz).
#
# USE THE LIDAR'S OWN IMU for LiDAR-inertial odometry, not the V6X's. It is at
# 200 Hz and hardware-synchronised to the scan; the V6X's is not (the plan:
# "do not feed the V6X IMU into the LIO").
# ── Load the shared library ─────────────────────────────────────────────────
# Resolved ABSOLUTELY, so this works from any working directory, and FATAL on
# failure — because `set -euo pipefail` lives inside common.sh. A source that
# quietly fails therefore leaves the script running with no error handling AND no
# helpers, which is how one missing file turns into a cascade of "command not
# found" and finally an stty on an empty device name. Fail here, loudly, once.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# The relay re-runs this script inside the container, so it needs the arguments
# EXACTLY as they arrived. Option parsing shifts them away, and a relay placed
# after it hands the container an empty command line — which surfaced as
# `malformed launch argument 'engine:='` rather than as a lost flag.
UGV_ARGV=("$@")

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


# Every wired interface, whether or not it has a link. Asked of sysfs rather
# than by name: a blocklist of prefixes let `tailscale0` through, a tun device
# that reports carrier 1 and speed -1 forever, which made "is any wire live?"
# answer yes on a machine with nothing plugged in. Real hardware is the thing
# with a device symlink; wifi is the thing with a phy. Neither is a naming
# convention, so neither can be missed by a new one.
livox_wired_ifaces() {
  local path iface
  for path in /sys/class/net/*; do
    if [ ! -e "${path}/device" ]; then continue; fi        # lo, br-*, veth*, tun
    if [ -e "${path}/phy80211" ] || [ -e "${path}/wireless" ]; then continue; fi
    iface="${path##*/}"
    echo "${iface}"
  done
}

# This vehicle's sensor. The address ends in the LAST TWO DIGITS OF THE SERIAL,
# so it is not 100 on most units — ours is 125. Ask it from any port, with no
# address on its subnet needed:
#     python3 ugv/tools/livox/livox_ctl.py discover
LIVOX_IP="${LIVOX_IP:-192.168.1.125}"
HOST_IP="${LIVOX_HOST_IP:-192.168.1.5}"

# The port the sensor is on: the one already holding ${HOST_IP}, else the one
# that answers Livox discovery. Discovery is a broadcast out of each wired port,
# so it works before this machine has any address on the sensor's subnet — and
# on the DGX, where that port already carries 192.168.50.1 for the vehicle
# network and "the unconfigured port" guessed nothing.
livox_port() {
  local iface
  iface="$(ip -4 -o addr show 2>/dev/null \
    | awk -v a="${HOST_IP}/" 'index($4, a) == 1 {print $2; exit}')"
  [ -n "${iface}" ] || iface="$(livox_ctl discover 2>/dev/null | awk 'NR == 1 {print $1}')"
  [ -n "${iface}" ] && echo "${iface}"
}

if [ "${1:-}" = "--setup-net" ]; then
  heading "giving this machine ${HOST_IP} on the MID-360's port"
  IFACE="${2:-$(livox_port || true)}"
  [ -n "${IFACE}" ] || die "no port answered Livox discovery. Is the sensor powered (9-27 V, it is not PoE)? Or name the port: $0 --setup-net enP7s7"
  [ -e "/sys/class/net/${IFACE}" ] || die "no such interface: ${IFACE}"

  # NetworkManager, not `ip addr add`. NetworkManager re-applies its profile on
  # every renewal and re-activation and REPLACES addresses it did not set; the
  # Livox SDK then binds to an address that is gone and prints only
  #     bind failed
  #     [ERROR] Init lds lidar fail!
  # which says nothing about an interface, and cost hours here, twice.
  #
  # And into the profile that ALREADY owns the port. One profile per port is
  # active at a time: on the DGX, enP7s7 carries the vehicle network
  # (pindad-bridge, 192.168.50.1) through the same switch as the sensor, and a
  # profile of the LiDAR's own took the port from it and dropped 192.168.50.1.
  NMCLI=(nmcli)
  nmcli general permissions 2>/dev/null | grep -q "settings.modify.system[[:space:]]*yes" \
    || NMCLI=(sudo nmcli)
  profile="$(nmcli -g GENERAL.CONNECTION device show "${IFACE}" 2>/dev/null || true)"
  if [ -n "${profile}" ] && [ "${profile}" != "--" ]; then
    if nmcli -g ipv4.addresses connection show "${profile}" 2>/dev/null | grep -qF "${HOST_IP}/24"; then
      ok "'${profile}' on ${IFACE} already holds ${HOST_IP}/24"
    else
      step "adding ${HOST_IP}/24 to '${profile}', the profile already on ${IFACE}"
      "${NMCLI[@]}" connection modify "${profile}" +ipv4.addresses "${HOST_IP}/24" \
        || die "NetworkManager refused"
    fi
    # reapply, not `connection up`: the address goes on without taking the
    # port, and the vehicle network on it, down and up.
    "${NMCLI[@]}" device reapply "${IFACE}" >/dev/null 2>&1 \
      || warn "saved, not applied live: it comes up with the profile's next activation"
  else
    # Nothing active on the port (a fresh machine, the sensor cabled straight
    # in): a static profile of its own. never-default keeps the route to the
    # internet on the Wi-Fi.
    profile=ugv-lidar
    step "nothing is active on ${IFACE}: creating profile '${profile}'"
    "${NMCLI[@]}" connection delete "${profile}" >/dev/null 2>&1 || true
    "${NMCLI[@]}" connection add type ethernet ifname "${IFACE}" con-name "${profile}" \
         ipv4.method manual ipv4.addresses "${HOST_IP}/24" ipv4.never-default yes \
         ipv6.method ignore connection.autoconnect yes >/dev/null \
      || die "NetworkManager refused"
    "${NMCLI[@]}" connection up "${profile}" >/dev/null 2>&1 \
      || warn "saved; it comes up by itself once ${IFACE} has a link"
  fi
  ok "${IFACE} now holds:"
  ip -4 addr show dev "${IFACE}" | grep "inet " | sed 's/^/     /' || true
  step "now: $0 --check"
  exit 0
fi

# ── The scan motor, and the firmware: livox_ctl (common.sh) ─────────────────
if [ "${1:-}" = "--standby" ] || [ "${1:-}" = "--spin" ]; then
  want="normal"; [ "${1}" = "--standby" ] && want="standby"
  heading "scan motor: ${want}"
  if livox_driver_running; then
    warn "the driver is running and holds the sensor's ports — stop it first:"
    step "  pkill -f livox_ros_driver2_node"
    exit 1
  fi
  livox_ctl "${want}" || exit 1
  step "check it:  ./scripts/run/module/lidar.sh --status"
  exit 0
fi

if [ "${1:-}" = "--reboot" ]; then
  heading "rebooting the sensor's firmware"
  # A firmware reboot, not a power cut. They are not the same thing: this unit
  # sat in
  #
  #     work state   ERROR
  #     HMS 0x02100003  scan module is abnormal, the system is trying to recover
  #
  # through FOUR power cycles, and one reboot request cleared it: work state
  # Normal, both scan-module faults gone, 10 Hz and 20 064 points a scan.
  # livox_ros_driver2 never exposes the command.
  if livox_driver_running; then
    warn "stopping the driver first — it holds the ports the command needs"
    pkill -f "/livox_ros_driver2_node( |$)" 2>/dev/null || true
    pkill -f "/lidar_health_node( |$)" 2>/dev/null || true
    sleep 3
  fi
  livox_ctl reboot || exit 1
  step "it scans again about 15 s later (measured on this unit)"
  step "check it:  ./scripts/run/module/lidar.sh --status"
  exit 0
fi

if [ "${1:-}" = "--status" ]; then
  heading "what the sensor says about itself"
  PY="$(find_python socket)" || die "no usable python3"
  if livox_driver_running; then
    warn "the driver is running and holds UDP 56201 — stop it first:"
    step "  pkill -f livox_ros_driver2_node"
    exit 1
  fi
  exec "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" "${@:2}"
fi

if [ "${1:-}" = "--check" ]; then
  heading "MID-360 network check"

  # ── Layer 1, before anything above it ──────────────────────────────────────
  #
  # Carrier is the bottom of the stack and the one fault that makes every check
  # above it LIE. With no link partner NetworkManager holds the interface
  # "unavailable" and refuses to activate a profile on it, so the static
  # 192.168.1.5 never appears — and the subnet test below then reports a missing
  # address and sends you to --setup-net. That advice is wrong in this case: the
  # profile is already there, correct, and autoconnect is on. Recreating it
  # changes nothing while carrier is 0, which is how a dead cable reads as a
  # configuration problem and costs an afternoon.
  #
  # Carrier comes from the FAR end's PHY, so it is a statement about the SENSOR,
  # not about this computer. On a MID-360 that means POWER first: the cable is a
  # breakout — RJ45 plus a 9-27 V lead — and the unit is not PoE. An unpowered
  # sensor is a dead PHY and the RJ45 can be seated perfectly.
  step "wired links:"
  _linked=""
  for _if in $(livox_wired_ifaces); do
    _carrier="$(cat "/sys/class/net/${_if}/carrier" 2>/dev/null || echo 0)"
    if [ "${_carrier}" = "1" ]; then
      _speed="$(cat "/sys/class/net/${_if}/speed" 2>/dev/null || echo '?')"
      ok "${_if}: link up, ${_speed} Mb/s"
      _linked="${_linked} ${_if}"
    else
      warn "${_if}: NO CARRIER — nothing is answering on the other end"
    fi
  done

  if [ -z "${_linked# }" ]; then
    echo
    warn "no wired interface has a link, so nothing here is a network setting"
    step "the cable is connected to something that is not powered up, or not"
    step "connected at all. In order of how often it is each one:"
    echo
    step "  1. the sensor has no POWER. The MID-360 cable is a breakout: RJ45"
    step "     plus a 9-27 V lead, ~6.5 W. It is NOT PoE, so the ethernet plug"
    step "     alone leaves the PHY dead and the link down. Check the supply"
    step "     and that the barrel/JST lead is seated, not just the RJ45."
    step "  2. the RJ45 is not fully in — at either end. It should click."
    step "  3. an EXTENSION or coupler is in the line. Measured here: the"
    step "     sensor's own cable links at 100 Mbit/s full duplex, and a"
    step "     female-to-male extension took carrier to 0 and speed to -1 —"
    step "     no negotiation at all, and zero rx_err, so nothing was even"
    step "     attempted. A marginal cable links and then loses frames; this"
    step "     is an open circuit or a mis-wire."
    step "     Rule out first, in this order:"
    step "       - count the contacts in the socket. 8 is RJ45; 4 or 6 is a"
    step "         telephone coupler, which an RJ45 plug still fits, and it"
    step "         leaves pins 1 and 6 unconnected — both used by 100BASE-TX."
    step "       - is the plug fully seated? A moulded sensor plug can bottom"
    step "         out in a recessed socket and click without contacting."
    step "       - a split pair: pins straight through but 3 and 6 taken from"
    step "         different twisted pairs. Continuous to a meter, dead to a PHY."
    step "     NOT the cause, so do not spend time on them: a crossover cable"
    step "     (auto-MDI-X handles it), or a thin 28 AWG conductor over a few"
    step "     metres (100BASE-TX budgets 100 m of 24 AWG; 28 AWG is roughly"
    step "     twice the loss, still far inside it)."
    step "     The one test that settles it: put the extension between this"
    step "     laptop and any router LAN port. Still no carrier — the"
    step "     extension is faulty, and the sensor is not involved."
    step "     On a vehicle, prefer ONE continuous cable over any extension:"
    step "     a spring-contact joint in a machine that vibrates goes"
    step "     intermittent long before it goes open, and what you see then"
    step "     is a point cloud that drops out while driving."
    step "  4. the cable or the port is damaged. Try the other end, or a"
    step "     known-good cable into a laptop: a live MID-360 lights the port."
    echo
    step "the host side does not need touching if a profile on the port"
    step "already holds ${HOST_IP}: NetworkManager brings it up BY ITSELF the"
    step "moment a link appears. Otherwise, once the link is up:"
    step "    ./scripts/run/module/lidar.sh --setup-net"
    echo
    step "watch for the link while you work on it:"
    step "  ./scripts/run/module/lidar.sh --check    # or:"
    step "  cat /sys/class/net/<iface>/carrier       # 1 = the sensor is alive"
    exit 1
  fi

  step "host addresses:"
  ip -4 addr show 2>/dev/null | grep -E "inet " | sed 's/^/     /'

  # Is this machine on the sensor's subnet? If not, discovery still reaches
  # the sensor (a broadcast out of each port) and names the port to fix.
  if out_matches "inet ${HOST_IP}/" ip -4 addr show; then
    ok "the host holds ${HOST_IP}"
  else
    warn "no interface holds ${HOST_IP} — this is the problem"
    FOUND="$(livox_ctl discover 2>/dev/null | head -1 || true)"
    if [ -n "${FOUND}" ]; then
      read -r F_IF F_IP F_SN F_KIND <<< "${FOUND}"
      step "the sensor answers discovery on ${F_IF}: ${F_KIND} ${F_SN} at ${F_IP}"
      step "give this machine ${HOST_IP} on that port (permanent, keeps what is there):"
      printf '        ./scripts/run/module/lidar.sh --setup-net %s\n' "${F_IF}"
    else
      step "and no wired port answers Livox discovery: power, or the cable"
    fi
    exit 1
  fi

  step "pinging the sensor at ${LIVOX_IP} (override with LIVOX_IP=)"
  if ping -c 2 -W 1 "${LIVOX_IP}" >/dev/null 2>&1; then
    ok "the sensor answers at ${LIVOX_IP}"
  else
    warn "no reply from ${LIVOX_IP}"
    # The address ends in the last two digits of the serial, so a different
    # unit is at a different address. Discovery says which.
    FOUND="$(livox_ctl discover 2>/dev/null | head -1 || true)"
    if [ -n "${FOUND}" ]; then
      read -r F_IF F_IP F_SN F_KIND <<< "${FOUND}"
      step "discovery finds ${F_KIND} ${F_SN} at ${F_IP} on ${F_IF}"
      step "if that is not ${LIVOX_IP}, it is another unit: put ${F_IP} in"
      step "  ugv/src/high_level/sensing/ugv_lidar/config/MID360_config.json"
    else
      step "nothing answers Livox discovery either: power (9-27 V), or the cable"
    fi
    exit 1
  fi

  # The sensor talks UDP on these; a firewall that drops them looks exactly like
  # a sensor that is not there.
  step "the driver listens on UDP 56100-56500; check nothing blocks them"
  if command -v ufw >/dev/null 2>&1 && sudo -n ufw status 2>/dev/null | grep -q "Status: active"; then
    warn "ufw is active — allow the range if no points arrive:"
    step "  sudo ufw allow 56100:56500/udp"
  fi
  ok "network looks right"

  # And now the part that a ping cannot answer. The sensor publishes its work
  # state and an HMS fault list once a second; a unit in kLivoxLidarError
  # accepts every command, reports the right destinations, and sends no points.
  # Every network check above passes while that is true, which is exactly how
  # an afternoon disappears.
  echo
  step "asking the sensor how it is"
  PY="$(find_python socket 2>/dev/null || true)"
  if [ -z "${PY}" ]; then
    warn "no usable python3 — skipping the sensor's own report"
  elif livox_driver_running; then
    step "the driver holds UDP 56201; stop it and re-run for the sensor report"
  else
    rc=0
    "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 8 || rc=$?
    case "${rc}" in
      0) ok "the sensor reports itself healthy" ;;
      # Standby is where this project parks it; the driver starts the motor.
      2) ok "the sensor is healthy and parked in standby" ;;
      *) echo
         warn "the sensor is NOT healthy — the network is not your problem"
         exit 1 ;;
    esac
  fi
  exit 0
fi


# ── From here down, the driver actually runs ────────────────────────────────
#
# The claim belongs HERE, not at the top of the file, because it is a statement
# about the motor and only this path starts it. Claiming on entry meant every
# subcommand above inherited an exit trap that stops the scan:
#
#   --spin      set the mode to normal, exited, and the trap put it straight
#               back into standby. The one command whose entire purpose is to
#               leave the sensor spinning was the one command that could not.
#   --check     a read-only network test on an unreachable sensor ended with
#               "the scan motor may still be spinning", which is not something
#               it is in any position to know — and reads as a second fault on
#               top of the one being diagnosed.
#   --help      printed the header, then warned about a motor.
#
# Each of those subcommands owns the mode itself and exits before this line.

# ── Is this machine on the network at all? ─────────────────────────────────
#
# Asked here, on the HOST, before the motor is claimed and before anything is
# relayed into a container. Two reasons for the position:
#
#   * the claim below makes the exit trap say "the scan motor may still be
#     spinning" — which, on a machine that never reached the sensor, is a
#     second fault invented on top of the real one. The comment above says
#     exactly this about --check; it is just as true here.
#   * starting a container to discover that a cable is unplugged costs ten
#     seconds and tells you nothing the host did not already know.
#
# Asked BEFORE the sensor is pinged, too, because when the answer is no the
# ping's answer is no as well — for a different reason, and it is the ping's
# answer you then go and investigate.
#
# What happened without this check: the cable had no link, so NetworkManager
# never applied the profile, so ${HOST_IP} was on no interface. The script
# reported "no reply from 192.168.1.125" and started the driver anyway, which
# tried to bind a UDP socket to an address this machine does not have:
#
#   bind failed
#   [ERROR] Init lds lidar fail!
#
# Three messages, none of them the fact that the cable is dead.
#
# The SDK binds to ${HOST_IP} specifically, so this is not a heuristic: no
# address, no driver. Nothing downstream can recover from it, which is why this
# stops rather than warning.
LIDAR_IFACE="$(ip -4 -o addr show 2>/dev/null \
  | awk -v a="${HOST_IP}/" '$4 == a || index($4, a) == 1 {print $2; exit}')"
if [ -z "${LIDAR_IFACE}" ]; then
  warn "${HOST_IP} is not on any interface — the driver would exit with 'bind failed'"
  # carrier is the kernel's own answer to "is anything at the other end of this
  # cable". It is 0 for a cable that is plugged in at both ends but whose far
  # side has no power — which is exactly what an unpowered MID-360 looks like,
  # and is why "the ethernet is connected" and "there is no link" are both true
  # at once.
  for _if in /sys/class/net/*; do
    _n="$(basename "${_if}")"
    case "${_n}" in lo|docker*|br-*|veth*|tailscale*|wl*|virbr*) continue ;; esac
    if [ "$(cat "${_if}/carrier" 2>/dev/null || echo 0)" = "1" ]; then
      step "${_n}: link is UP but carries no ${HOST_IP}"
    else
      warn "${_n}: NO CARRIER — the kernel sees nothing at the far end"
    fi
  done
  step "the MID-360's RJ45 is dead until the sensor has its 9-27 V lead; it is"
  step "not PoE, so the ethernet plug alone leaves the link down."
  step "the full checklist:  ./scripts/run/module/lidar.sh --check"
  exit 1
fi

ugv_claim lidar
trap ugv_release EXIT INT TERM

# ── In the container, on the GPU ────────────────────────────────────────────
# Not a preference. The Livox SDK2 is installed and on the loader path in the image, and
# the container shares the host network, so the sensor's UDP ports work exactly
# as they do outside. It is also what makes moving to a Jetson or
# a DGX a matter of choosing a different image instead of reinstalling a laptop.
#
# --host opts out, for a machine with a full local ROS install.
if [ "${UGV_HOST:-0}" != "1" ] && [ "${HOST:-0}" != "1" ]; then
  # Stay alive after the container exits, so the motor can be stopped.
  #
  # The driver holds the sensor's UDP ports until it dies, and `docker compose
  # run --rm` removes the container the instant it does — so a trap INSIDE has
  # no window to run in. The host shell does: on exit, the trap set by
  # ugv_claim above sends standby (livox_ctl, plain Python, any architecture).
  # Read the one flag that matters here BEFORE the full parse below: the relay
  # happens first, and --no-standby has to be honoured on this side of it.
  case " ${UGV_ARGV[*]} " in *" --no-standby "*) NO_STANDBY=1 ;; esac
  if ! in_container && [ "${NO_STANDBY:-0}" != "1" ]; then
    UGV_RELAY_KEEP_SHELL=1 relay_to_container "${UGV_ARGV[@]}" || true
    exit 0
  fi
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
if ! ros2 pkg prefix ugv_lidar >/dev/null 2>&1; then
  heading "ugv_lidar is not built yet"
  cat <<'TODO'
   It wraps livox_ros_driver2, which needs the Livox-SDK2 built first. The
   package is scaffolded at ugv/src/high_level/sensing/ugv_lidar — see its
   README for the two commands that vendor the driver.

   Publishes:  /livox/lidar  (PointCloud2, 10 Hz)
               /livox/imu    (Imu, 200 Hz)   <- use THIS for LIO
TODO
  exit 1
fi

# One driver at a time. The SDK binds fixed UDP ports (56000, then 56101/56201/
# 56301/56401), so a second instance cannot start — and what it prints is
#
#   bind failed
#   [ERROR] Init lds lidar fail!
#
# which says nothing about the cause. Name it instead.
if livox_driver_running; then
  warn "a Livox driver is already running — the UDP ports it holds are exclusive"
  step "stop it first:"
  step "  pkill -f livox_ros_driver2_node"
  step "or just watch the one that is already up:  ./scripts/run/inspect/rviz.sh"
  exit 1
fi

heading "Livox MID-360"

# The sensor answering on the network is a precondition for every point that
# follows, and it is the thing that is usually wrong. Checking takes a second
# and turns "rviz is empty" into a specific fault.
if ! ping -c 1 -W 1 "${LIVOX_IP}" >/dev/null 2>&1; then
  warn "no reply from ${LIVOX_IP} — rviz will stay empty"
  step "diagnose it:  ./scripts/run/module/lidar.sh --check"
fi

# Ask the sensor before launching anything. A unit in kLivoxLidarError takes
# every command, answers every ping, and sends no points — so the driver comes
# up clean and rviz shows an empty grid, which reads as a driver bug. Say what
# it actually is, up front, and still start: the state can clear on its own.
# Exit 2 is standby, where this project parks the sensor: the driver starts the
# motor itself, so that is not a fault and is not reported as one.
PY="$(find_python socket 2>/dev/null || true)"
if [ -n "${PY}" ] && ! livox_driver_running; then
  rc=0
  "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 5 >/dev/null 2>&1 || rc=$?
  if [ "${rc}" = "2" ]; then
    step "the sensor is in standby; the driver starts its motor"
  elif [ "${rc}" != "0" ]; then
    warn "the sensor reports a fault — expect an empty cloud"
    step "what it says:  ./scripts/run/module/lidar.sh --status"
  fi
fi

step "rviz opens with the cloud; --headless to skip it on a vehicle"
# ── Which message the driver publishes ──────────────────────────────────────
# xfer_format 0 is sensor_msgs/PointCloud2 — what rviz, Nav2 and every ordinary
# tool can read. xfer_format 1 is livox_ros_driver2/CustomMsg, which is the ONLY
# thing FAST-LIO2 accepts when lidar_type is 1 (Livox).
#
# They are exclusive: one driver, one format, because the sensor's UDP ports can
# only be held once. Point FAST-LIO2 at a PointCloud2 topic and it subscribes,
# reports nothing wrong, and produces no odometry at all — the type simply never
# matches. That is why this is a flag and not a guess.
#
# On a vehicle the LIO path is the one that matters: everything downstream then
# consumes FAST-LIO2's /cloud_registered, which IS PointCloud2 and is deskewed.
NO_STANDBY=0
MOUNT_CHECK=0
args=()
prev=""
for a in "$@"; do
  case "${prev}" in
    --hz) args+=("publish_freq:=${a}"); prev=""; continue ;;
  esac
  case "${a}" in
    --headless) args+=(rviz:=false) ;;
    --for-lio)  args+=(xfer_format:=1 rviz:=false) ;;
    --hz)       prev="--hz" ;;
    --no-standby) NO_STANDBY=1 ;;
    --mount-check) MOUNT_CHECK=1; args+=(rviz:=false) ;;
  esac
done
[ "${prev}" = "--hz" ] && die "--hz needs a number, e.g. --hz 5"
# Sleep on the way out, however we leave — Ctrl-C included. `exec` would
# replace this shell and the trap with it, so the launch runs as a child.
# NO standby trap here. Inside the container there is no window for it: the
# driver holds the sensor's ports until it exits, and the container is removed
# the moment it does. The HOST shell does the standby, after the container is
# gone — see the relay above.
# ── The mount check ─────────────────────────────────────────────────────────
# The driver in PointCloud2 mode, a few seconds of scans, and the ground plane
# in them: the sensor's real height and tilt against the URDF, and the lines to
# paste into ugv.urdf.xacro (ugv/tools/calib/lidar_mount.py).
if [ "${MOUNT_CHECK}" = "1" ]; then
  heading "mount check: the MID-360's height and tilt, measured from the ground"
  step "the vehicle on LEVEL, open ground; nothing but ground within ~4 m"
  ros2 launch ugv_lidar lidar.launch.py "${args[@]}" >/tmp/ugv_lidar_mount.log 2>&1 &
  DRV=$!
  trap 'kill ${DRV} 2>/dev/null || true' EXIT INT TERM
  for _ in $(seq 1 20); do
    out_matches 'Publisher count: [1-9]' timeout 2 ros2 topic info /livox/lidar && break
    sleep 1
  done
  python3 "${UGV_PROJECT}/tools/calib/lidar_mount.py" --topic /livox/lidar --seconds 3
  exit $?
fi

exec ros2 launch ugv_lidar lidar.launch.py "${args[@]}"
