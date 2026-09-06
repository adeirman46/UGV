#!/usr/bin/env bash
# The GNSS receiver: your coordinates on a map, and the numbers behind them.
#
#   ./scripts/run/module/gps.sh             the map AND the coordinates
#   ./scripts/run/module/gps.sh --no-gui    coordinates only, for ssh
#   ./scripts/run/module/gps.sh --gui-only  just the map
#   ./scripts/run/module/gps.sh --raw       the receiver's own sentences, no ROS
#   ./scripts/run/module/gps.sh --offline   the map, from the tile cache only
#
#   Rover TX -> PA10 (USART1_RX)   <- the pair CROSSES
#   Rover RX -> PA9  (USART1_TX)
#   The switch on the rover must be on UART, set BEFORE power is applied.
#
# INDOORS YOU WILL SEE sats=0 AND quality=0. That is not a fault — it is the
# antenna having no sky view. The receiver is answering; only the sky is missing.
# Take it outdoors and a cold start needs about 30 seconds.
#
#   quality:  0 none · 1 GPS · 2 DGPS · 4 RTK FIXED · 5 RTK float
#
# When the RTK LED stays dark outdoors, read `base` and `age`:
#   base_id 0     no correction has EVER arrived. A BASE STATION problem every
#                 time — never a rover or wiring one.
#   age climbing  the link worked and dropped out: range, or the base lost its fix.
#
# It flashes the flight firmware if the board is running something else, and it
# starts the micro-ROS agent itself. There is nothing to run first.
# ── Load the shared library ─────────────────────────────────────────────────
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
ugv_claim agent
trap ugv_release EXIT INT TERM

case "${1:-}" in
  -h|--help) sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

GUI=1; TEXT=1; RAW=0; GUI_ARGS=()
for a in "$@"; do
  case "${a}" in
    --no-gui)   GUI=0 ;;
    --gui-only) TEXT=0 ;;
    --raw)      RAW=1 ;;
    # The map's own options — --offline, --provider — are its business.
    --*)        GUI_ARGS+=("${a}") ;;
    *)          die "unknown option: ${a}" ;;
  esac
done

if [ "${GUI}" = "1" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  warn "no display — showing the coordinates only"
  GUI=0; TEXT=1
fi

DEVICE="$(find_mcu)" || die "no board found. Plugged in? lsusb | grep -i st-link"

# --raw is the escape hatch: the receiver's own sentences, with the bring-up
# firmware, when you need to see what the module says before anything parses it.
if [ "${RAW}" = "1" ]; then
  heading "GNSS raw on ${DEVICE}"
  ensure_firmware gnss_rtk text "${DEVICE}"
  stty -F "${DEVICE}" 115200 raw -echo
  exec cat "${DEVICE}"
fi

# ── Run beside the agent, not across from it ────────────────────────────────
# The micro-ROS agent is not an rclpy node. It is built on Fast DDS directly,
# ignores ROS_LOCALHOST_ONLY, and announces its unicast locators on whatever
# interfaces the machine has — on this one, the docker bridges:
#
#     0.0.0.0:7400  172.21.0.1:34363  172.19.0.1:39686  172.27.74.78:32776
#
# There is no 127.0.0.1 in that list, so a viewer on the host receives the
# announcement and cannot reach what it announces. It sees the topic names and
# no data, or nothing at all, and says the board never appeared.
#
# Running the viewer in the same container as the agent removes the boundary
# instead of trying to tunnel through it — and it is what "everything in Docker"
# meant in the first place. UGV_HOST=1 opts out for a machine with a full ROS
# install and no container.
if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
heading "GNSS on ${DEVICE}"
ensure_agent "${DEVICE}" || die "could not get the board onto the ROS 2 graph"
step "indoors, expect sats=0 — that is the sky, not a fault"

if [ "${GUI}" = "1" ]; then
  PY="$(find_python PyQt5)" || die "no python3 here can import PyQt5"
  "${PY}" "${UGV_PROJECT}/tools/gui/gps_gui.py" "${GUI_ARGS[@]}" &
  GUI_PID=$!
  # ugv_release LAST, always. A later `trap` REPLACES an earlier one — it does
# not add to it — so every trap in this file has to carry it, or the module
# this script powered up keeps drawing current after the program is gone.
trap 'kill ${GUI_PID} 2>/dev/null; stop_agent; ugv_release' EXIT INT TERM
fi

if [ "${TEXT}" = "1" ]; then
  exec "$(find_python rclpy)" "${UGV_PROJECT}/tools/monitor/gnss_monitor.py"
fi

wait "${GUI_PID}" 2>/dev/null
