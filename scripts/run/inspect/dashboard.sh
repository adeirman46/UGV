#!/usr/bin/env bash
# A live view of the vehicle, in a terminal.
#
#   ./scripts/run/inspect/dashboard.sh
#   ./scripts/run/inspect/dashboard.sh --once       one plain-text summary, for a log
#
# Everything the board knows, on one screen, refreshed ten times a second:
# the fused position with the filter's own accuracy estimate, a compass, the
# GNSS fix and satellite count, IMU rate and the gravity check, and the health
# line — filter state, e-stop, and the worst loop latency.
#
# Subscribes to what the board publishes over micro-ROS. No X11, so it works
# over ssh on a vehicle in a field.
#
# It starts the micro-ROS agent itself. There is nothing to run first.
# If nothing appears, that is the first thing to check — the dashboard says so
# rather than showing an empty screen.
#
# Keys:  q quit · r reset counters · h freeze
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

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim agent
trap ugv_release EXIT INT TERM

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


source_ros

# The board on the graph, started here rather than demanded of the reader.
DEVICE="$(find_mcu 2>/dev/null || true)"
[ -n "${DEVICE}" ] && ensure_agent "${DEVICE}" || true

if ! PY="$(find_python rclpy)"; then
  relay_to_container "$@" || die "no python3 here can import rclpy, and the
       container image is not built. Build it:  ./scripts/ugv.sh image"
fi

for a in "$@"; do
  case "${a}" in
    --once|--seconds|[0-9]*) ;;
    *) die "unknown option: ${a}   (--once, --seconds N)" ;;
  esac
done

exec "${PY}" "${UGV_PROJECT}/tools/dashboard/ugv_dashboard.py" "$@"
