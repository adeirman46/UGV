#!/usr/bin/env bash
# Drive from the Android GCS: what the Raspberry Pi's listener.py did, on the DGX.
#
#   ./scripts/run/operate/gcs_bridge.sh             GCS (UDP 4210) -> Teensy
#   ./scripts/run/operate/gcs_bridge.sh --verbose   print every channel packet, as listener.py did
#
# Starts ugv_gcs_bridge (UDP in, Teensy out). The V6X is not in the drive path.
#
#   GCS silent 0.5 s   -> the Teensy is told: gear N, throttle 0, fire off
#   e-stop             ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
#   release            ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: false}"
#
# ONE sender to the Teensy at a time: semantic_terrain.sh starts this bridge
# too (gcs:=true), so run one or the other, not both.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")
case "${1:-}" in
  -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
VERBOSE=false
for a in "$@"; do
  case "${a}" in
    --verbose) VERBOSE=true ;;
    *)         die "unknown option: ${a}" ;;
  esac
done

if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi
source_ros
for pkg in ugv_gcs_bridge; do
  ros2 pkg prefix "${pkg}" >/dev/null 2>&1 || die "${pkg} is not built. Run: ./scripts/ugv.sh build ${pkg}"
done

teensy="$(grep -E '^\s+teensy_host:' "${UGV_HIGH_LEVEL}/control/ugv_gcs_bridge/config/gcs_bridge.yaml" | awk '{print $2}')"
heading "GCS bridge: udp 4210 -> Teensy ${teensy}:8888"
if ping -c 1 -W 1 "${teensy}" >/dev/null 2>&1; then
  ok "Teensy answers ping"
else
  warn "no ping from the Teensy at ${teensy} — is the DGX on the 192.168.8.x vehicle network?"
fi

ros2 launch ugv_gcs_bridge gcs_bridge.launch.py log_channels:="${VERBOSE}"
