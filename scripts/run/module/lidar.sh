#!/usr/bin/env bash
# The Livox MID-360, end to end: driver, then whatever you asked to see.
#
#   ./scripts/run/module/lidar.sh              driver + rviz (the point cloud, live)
#   ./scripts/run/module/lidar.sh --headless   driver only (on a vehicle)
#   ./scripts/run/module/lidar.sh --for-lio    publish CustomMsg, which FAST-LIO2 needs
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
# address on the same subnet — 192.168.1.5 by default, with the sensor at
# 192.168.1.1xx where xx comes from its serial number. `--check` tells you
# whether that is the problem before you look anywhere else.
#
# USE THE LIDAR'S OWN IMU for LiDAR-inertial odometry, not the MRA02 on the MCU.
# It is at 200 Hz and hardware-synchronised to the scan; the MRA02 is 25 Hz
# across a UART through a bridge. See docs/algorithms.md §3.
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

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim lidar
trap ugv_release EXIT INT TERM

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


# ── Which interface is the sensor on? ───────────────────────────────────────
# A wired interface that is UP but holds no IPv4 address is, on a machine with
# a LiDAR plugged into it, almost always the answer. Naming it turns "configure
# your interface" into a command that can be pasted.
livox_candidate_iface() {
  local iface
  for iface in $(ip -brief link show up 2>/dev/null | awk '{print $1}'); do
    case "${iface}" in
      lo|docker*|br-*|veth*|virbr*|wl*|tun*|tap*) continue ;;
    esac
    # No global IPv4 => unconfigured => the likely one.
    if ! out_matches 'inet ' ip -4 addr show dev "${iface}" scope global; then
      echo "${iface}"; return 0
    fi
  done
  # Failing that, any wired interface already on the sensor's subnet.
  for iface in $(ip -brief link show up 2>/dev/null | awk '{print $1}'); do
    case "${iface}" in lo|docker*|br-*|veth*|virbr*|wl*) continue ;; esac
    if out_matches 'inet 192\.168\.1\.' ip -4 addr show dev "${iface}"; then
      echo "${iface}"; return 0
    fi
  done
  return 1
}

# This vehicle's sensor. The address ends in the LAST TWO DIGITS OF THE SERIAL,
# so it is not 100 on most units — ours is 125. Found by listening, which beats
# scanning because the MID-360 broadcasts before anyone asks it to:
#     sudo tcpdump -i eno1 -n -c 20
LIVOX_IP="${LIVOX_IP:-192.168.1.125}"
HOST_IP="${LIVOX_HOST_IP:-192.168.1.5}"

if [ "${1:-}" = "--setup-net" ]; then
  heading "configuring an interface for the MID-360"
  IFACE="${2:-$(livox_candidate_iface || true)}"
  [ -n "${IFACE}" ] || die "no candidate interface. Pass one: ./lidar.sh --setup-net eno1"
  # A NetworkManager profile, not `ip addr add`.
  #
  # `ip addr add` lasts until NetworkManager notices. It manages this interface
  # with a DHCP profile ("Wired connection 1"), and every time that renews or
  # re-activates it REPLACES the addresses on the link — silently taking
  # 192.168.1.5 away again. The Livox SDK then binds to an address that is no
  # longer there and prints
  #
  #     bind failed
  #     [ERROR] Init lds lidar fail!
  #
  # which says nothing about an interface. It cost hours here, twice, because
  # between the two the LiDAR really was working — same command, same config,
  # opposite result.
  #
  # A named static profile with autoconnect survives renewals and reboots.
  step "creating a permanent static profile on ${IFACE} (needs sudo)"
  sudo nmcli connection delete ugv-lidar >/dev/null 2>&1 || true
  if sudo nmcli connection add type ethernet ifname "${IFACE}" con-name ugv-lidar \
       ipv4.method manual ipv4.addresses "${HOST_IP}/24" \
       ipv4.never-default yes ipv6.method ignore \
       connection.autoconnect yes >/dev/null 2>&1 \
     && sudo nmcli connection up ugv-lidar >/dev/null 2>&1; then
    ok "profile 'ugv-lidar' created — it comes back after a reboot"
  else
    warn "NetworkManager refused; falling back to a temporary address"
    step "this one does NOT survive a renewal or a reboot"
    sudo ip addr add "${HOST_IP}/24" dev "${IFACE}" 2>/dev/null \
      || warn "address already present, or not permitted"
    sudo ip link set "${IFACE}" up
  fi
  ok "${IFACE} now holds:"
  ip -4 addr show dev "${IFACE}" | grep "inet " | sed 's/^/     /'
  step "now run: ./scripts/run/module/lidar.sh --check"
  exit 0
fi

# ── Work mode ────────────────────────────────────────────────────────────────
livox_mode() {   # $1 = sleep | normal
  local mode="${1}"
  local bin="${UGV_PROJECT}/tools/livox/livox_reboot"
  local sdk="${UGV_HIGH_LEVEL}/sensing/vendor/install"
  [ -x "${bin}" ] || return 1
  # The SDK needs the ports the driver holds; it has to be gone first.
  pgrep -f livox_ros_driver2_node >/dev/null 2>&1 && return 1
  LD_LIBRARY_PATH="${sdk}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" \
    timeout 40 "${bin}" \
      "${UGV_HIGH_LEVEL}/sensing/ugv_lidar/config/MID360_config.json" 20 \
      "${mode}" 2>&1 | grep -vE "\[console\] \[info\]" || true
}

standby_lidar() {
  [ "${NO_STANDBY:-0}" = "1" ] && return 0

  # WAIT FOR THE DRIVER TO GO FIRST. It holds the sensor's UDP ports until the
  # last moment, and the SDK needs them to send anything — so a command issued
  # while it is still shutting down is refused, and the motor stays on. The
  # first version of this printed "could not reach the sensor" for exactly that
  # reason, half a second too early.
  local i
  for i in $(seq 1 20); do
    pgrep -f livox_ros_driver2_node >/dev/null 2>&1 || break
    sleep 0.5
  done

  step "stopping the scan motor"
  if livox_mode standby | grep -q "ret_code 0"; then
    ok "the scan motor is stopped"
  else
    warn "could not stop the motor — it will keep spinning and heating"
    step "try it directly:  ./scripts/run/module/lidar.sh --standby"
  fi
}

if [ "${1:-}" = "--standby" ] || [ "${1:-}" = "--spin" ]; then
  want="normal"; [ "${1}" = "--standby" ] && want="standby"
  heading "scan motor: ${want}"
  if pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
    warn "the driver is running and holds the sensor's ports — stop it first:"
    step "  pkill -f livox_ros_driver2_node"
    exit 1
  fi
  livox_mode "${want}"
  step "check it:  ./scripts/run/module/lidar.sh --status"
  exit 0
fi

if [ "${1:-}" = "--reboot" ]; then
  heading "rebooting the sensor"

  # A firmware reboot, not a power cut. They are not the same thing: this unit
  # sat in
  #
  #     work state   ERROR
  #     HMS 0x02100003  scan module is abnormal, the system is trying to recover
  #
  # through FOUR power cycles, and one LivoxLidarRequestReboot cleared it — work
  # state Normal, both scan-module faults gone, 10 Hz and 20 064 points a scan.
  # livox_ros_driver2 never exposes the command, so this is the smallest program
  # that can send it.
  BIN="${UGV_PROJECT}/tools/livox/livox_reboot"
  SDK="${UGV_HIGH_LEVEL}/sensing/vendor/install"
  if [ ! -x "${BIN}" ]; then
    [ -d "${SDK}/lib" ] || die "the Livox SDK is not built. Run: ./scripts/setup/assets/vendor_livox.sh"
    step "building it (once)"
    g++ -O2 -std=c++14 -o "${BIN}" "${BIN}.cpp" \
      -I"${SDK}/include" -L"${SDK}/lib" -llivox_lidar_sdk_shared -lpthread \
      || die "could not build ${BIN}.cpp"
  fi

  if pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
    warn "stopping the driver first — it holds the ports the SDK needs"
    pkill -f livox_ros_driver2_node 2>/dev/null || true
    pkill -f lidar_health 2>/dev/null || true
    sleep 3
  fi

  LD_LIBRARY_PATH="${SDK}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" \
    "${BIN}" "${UGV_HIGH_LEVEL}/sensing/ugv_lidar/config/MID360_config.json" 30 \
    2>&1 | grep -vE "\[console\] \[info\]" || true

  step "it takes about a minute to come back"
  step "then check it:  ./scripts/run/module/lidar.sh --status"
  exit 0
fi

if [ "${1:-}" = "--status" ]; then
  heading "what the sensor says about itself"
  PY="$(find_python socket)" || die "no usable python3"
  if pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
    warn "the driver is running and holds UDP 56201 — stop it first:"
    step "  pkill -f livox_ros_driver2_node"
    exit 1
  fi
  exec "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" "${@:2}"
fi

if [ "${1:-}" = "--check" ]; then
  heading "MID-360 network check"

  step "host addresses:"
  ip -4 addr show 2>/dev/null | grep -E "inet " | sed 's/^/     /'

  # Is anything on the sensor's subnet at all?
  if out_matches 'inet 192\.168\.1\.' ip -4 addr show; then
    ok "the host is on the sensor's subnet"
  else
    warn "NO interface holds a 192.168.1.x address — this is the problem"
    IFACE="$(livox_candidate_iface || true)"
    if [ -n "${IFACE}" ]; then
      LINK="$(ip -brief link show "${IFACE}" 2>/dev/null | awk '{print $2}')"
      step "'${IFACE}' is a wired interface that is ${LINK} with no IPv4 —"
      step "on a machine with a LiDAR plugged in, that is almost always it."
      echo
      step "make it permanent — a plain 'ip addr add' is undone the next time"
      step "NetworkManager renews DHCP on this interface, which is what keeps"
      step "taking the address away between one run and the next:"
      printf '        ./scripts/run/module/lidar.sh --setup-net %s\n' "${IFACE}"
    else
      step "no unconfigured wired interface found. Is the cable in?"
      step "  ip -brief link show    # look for a wired one that is UP"
    fi
    exit 1
  fi

  step "pinging the sensor at ${LIVOX_IP} (override with LIVOX_IP=)"
  if ping -c 2 -W 1 "${LIVOX_IP}" >/dev/null 2>&1; then
    ok "the sensor answers at ${LIVOX_IP}"
  else
    warn "no reply from ${LIVOX_IP}"
    # It broadcasts unprompted, so listening finds it faster than scanning —
    # and works even when the host is on the wrong subnet entirely.
    step "it broadcasts before anyone asks; listen for the real address:"
    step "  sudo tcpdump -i <iface> -n -c 20"
    step "the address ends in the LAST TWO DIGITS OF THE SERIAL NUMBER, printed"
    step "on the sensor's label — 192.168.1.1xx, not necessarily 100."
    step "find it:"
    step "  sudo nmap -sn 192.168.1.0/24    # or:"
    step "  sudo arp-scan --interface=\$(ip route get 192.168.1.1 | awk '{print \$3; exit}') 192.168.1.0/24"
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
  elif pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
    step "the driver holds UDP 56201; stop it and re-run for the sensor report"
  elif "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 8; then
    ok "the sensor reports itself healthy"
  else
    echo
    warn "the sensor is NOT healthy — the network is not your problem"
    exit 1
  fi
  exit 0
fi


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
  # no window to run in. The host shell does, and the tool it needs is built
  # here anyway.
  # Read the one flag that matters here BEFORE the full parse below: the relay
  # happens first, and --no-standby has to be honoured on this side of it.
  case " ${UGV_ARGV[*]} " in *" --no-standby "*) NO_STANDBY=1 ;; esac
  if ! in_container && [ "${NO_STANDBY:-0}" != "1" ]; then
    UGV_RELAY_KEEP_SHELL=1 relay_to_container "${UGV_ARGV[@]}" || true
    standby_lidar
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
if pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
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
PY="$(find_python socket 2>/dev/null || true)"
if [ -n "${PY}" ] && ! pgrep -f livox_ros_driver2_node >/dev/null 2>&1; then
  if ! "${PY}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 5 >/dev/null 2>&1; then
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
  esac
done
[ "${prev}" = "--hz" ] && die "--hz needs a number, e.g. --hz 5"
# Sleep on the way out, however we leave — Ctrl-C included. `exec` would
# replace this shell and the trap with it, so the launch runs as a child.
# NO standby trap here. Inside the container there is no window for it: the
# driver holds the sensor's ports until it exits, and the container is removed
# the moment it does. The HOST shell does the standby, after the container is
# gone — see the relay above.
exec ros2 launch ugv_lidar lidar.launch.py "${args[@]}"
