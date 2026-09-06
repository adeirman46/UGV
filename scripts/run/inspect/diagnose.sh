#!/usr/bin/env bash
# "Something is wrong and I do not know what." Start here.
#
#   ./scripts/run/inspect/diagnose.sh              check everything, in the order faults occur
#   ./scripts/run/inspect/diagnose.sh --wiring     flash the UART probe and sweep every pin
#
# Checks run from the bottom of the stack up, because that is the order the
# answers are useful in: a missing cable makes every ROS symptom above it
# meaningless.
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

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


if [ "${1:-}" = "--wiring" ]; then
  heading "flashing the UART probe"
  step "it sweeps every candidate pin and baud, then repeats every 5 s"
  step "move a wire and watch the verdict change — no reflash needed"
  "${UGV_REPO}/scripts/ugv.sh" flash diag || die "flash failed"
  DEVICE="$(find_mcu)" || die "no board"
  sleep 2
  stty -F "${DEVICE}" 115200 raw -echo
  exec cat "${DEVICE}"
fi

fail=0

# ── 1. USB ───────────────────────────────────────────────────────────────────
heading "1  is the board plugged in?"
if out_matches '0483:(374[bBeEfF]|375[234])' lsusb; then
  ok "$(lsusb | grep -iE '0483:37' | head -1)"
else
  die "no ST-LINK on USB. Check the cable — and that it is a DATA cable, not a
   charge-only one, which is a fault that looks exactly like a dead board."
fi

# ── 2. Serial node ───────────────────────────────────────────────────────────
heading "2  did a serial device appear?"
if DEVICE="$(find_mcu)"; then
  ok "${DEVICE}"
  [ "${DEVICE}" = "/dev/ugv_mcu" ] || \
    warn "not the udev alias. For a stable name: sudo ./scripts/setup/machine/udev.sh"
else
  warn "the ST-LINK enumerated but no /dev/ttyACM* exists"
  step "modprobe cdc_acm"
  step "check nothing else claimed it:  systemctl status brltty ModemManager"
  exit 1
fi

# ── 3. Permission ────────────────────────────────────────────────────────────
heading "3  can you open it?"
if [ -r "${DEVICE}" ] && [ -w "${DEVICE}" ]; then
  ok "readable and writable by $(id -un)"
else
  warn "cannot open ${DEVICE} as $(id -un)"
  step "sudo usermod -aG dialout $(id -un)   then log out and back in"
  fail=1
fi

# ── 4. Is it saying anything? ────────────────────────────────────────────────
heading "4  is the board transmitting?"
tmp="$(mktemp)"
stty -F "${DEVICE}" 115200 raw -echo 2>/dev/null || true
timeout 4 cat "${DEVICE}" > "${tmp}" 2>/dev/null || true
bytes=$(wc -c < "${tmp}")
if [ "${bytes}" -eq 0 ]; then
  warn "silent — 0 bytes in 4 s"
  step "not flashed?      ./scripts/ugv.sh flash sensor_hub"
  step "wrong baud?       everything here assumes 115200"
  fail=1
else
  ok "${bytes} bytes in 4 s"
fi

# ── 5. Which firmware? ───────────────────────────────────────────────────────
heading "5  which firmware is on it?"
# probe_firmware CLASSIFIES the bytes — "uros", "text" or "silent". This line
# used to grep for $UGV sentences, which no longer exist, so `seen` never matched
# either branch below and every board reported "nothing recognisable" including
# the ones that were working perfectly.
seen="$(probe_firmware "${DEVICE}" 3)"
if [ "${seen}" = "silent" ]; then
  warn "the port is open but nothing arrives"
  step "flash it:  ./scripts/ugv.sh flash sensor_hub"
  fail=1
elif [ "${seen}" = "uros" ]; then
  ok "micro-ROS firmware (binary XRCE-DDS on the port — this is sensor_hub)"
  step "the sensor scripts start the agent themselves: ./scripts/run/module/imu.sh"
elif [ "${seen}" = "text" ]; then
  ok "a bring-up firmware (plain text: imu, gnss_rtk or diag)"
  step "for the vehicle:  ./scripts/ugv.sh flash sensor_hub"
else
  warn "nothing recognisable on the port"
  step "flash it:  ./scripts/ugv.sh flash sensor_hub"
fi

# ── 6. Sensor health ────────────────────────────────────────────────────────
#
# The board reports this on /diagnostics over micro-ROS, not on the wire, so it
# needs the agent. That is a real cost of the ROS-only design and worth naming:
# the board's own account of itself is behind one more moving part than it used
# to be.
heading "6  what does the board say about its sensors?"
if in_container && [ -f "${UGV_WS:-/workspace/ugv}/install/setup.bash" ]; then
  source_ros
  if out_matches '[Uu][Gg][Vv]_[Mm][Cc][Uu]' timeout 15 ros2 topic echo /diagnostics --once; then
    timeout 6 ros2 topic echo /diagnostics --once 2>/dev/null \
      | grep -E "key:|value:|message:|level:" | sed 's/^/     /' | head -22
  else
    warn "nothing on /diagnostics"
    step "start the agent:  ./scripts/run/module/uros.sh"
  fi
else
  step "needs the container and a built workspace; skipping"
  step "   ${UGV_REPO}/scripts/ugv.sh run/diagnose.sh"
fi
rm -f "${tmp}"

# ── 6b. Can ROS 2 nodes find each other at all? ─────────────────────────────
heading "6b  DDS discovery"
if out_matches 'MULTICAST' ip link show lo; then
  ok "lo is multicast-capable — discovery will work normally"
else
  warn "lo has NO MULTICAST flag"
  step "ROS 2 finds nodes by multicast. Without it two processes on THIS machine"
  step "never see each other — 'ros2 topic list' shows only the built-ins and"
  step "nothing reports an error."
  step ""
  step "In the container this is handled: the entrypoint switches the RMW to a"
  step "unicast-loopback profile when it sees this."
  step "On the host, either use the container, or:"
  step "    sudo ip link set lo multicast on      # undone by the next reboot"
fi

# ── 7. ROS ───────────────────────────────────────────────────────────────────
heading "7  ROS 2"
if in_container; then
  if [ -f "${UGV_WS:-/workspace/ugv}/install/setup.bash" ]; then
    ok "workspace is built"
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
    source "${UGV_WS:-/workspace/ugv}/install/setup.bash"
    if out_matches '/ugv/' ros2 topic list; then
      ok "the bridge is running"
      step "detail:  ros2 topic echo /diagnostics"
    else
      step "the bridge is not running:  ./scripts/run/operate/vehicle.sh"
    fi
  else
    warn "workspace not built:  ./scripts/ugv.sh build"
  fi
else
  step "run this inside the container for the ROS checks:  ./scripts/ugv.sh diagnose.sh"
fi

echo
[ "${fail}" = "0" ] && heading "no blocking faults found" || heading "see the warnings above"
exit "${fail}"
