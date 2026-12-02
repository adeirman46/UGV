#!/usr/bin/env bash
# rviz2, with the vehicle's own config.
#
#   ./scripts/run/inspect/rviz.sh
#
# RUN THIS ON THE LAPTOP, not the vehicle. The Jetson image is headless on
# purpose — rviz2 and its Qt stack are over a gigabyte that would be carried
# through every deploy and never rendered. Put both machines on the same
# ROS_DOMAIN_ID and look at the vehicle over the network.
#
# The fixed frame is `odom`. Until localization.sh (GPS fusion) runs, nothing
# publishes map->odom, and a config whose fixed frame does not exist shows an
# empty screen with a red error — which reads as "nothing is working" when in
# fact everything is.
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
  -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

source_ros

command -v rviz2 >/dev/null 2>&1 \
  || die "rviz2 is not in this image (PROFILE=base). Run it on the laptop instead."
[ -n "${DISPLAY:-}" ] || die "no DISPLAY. On the host, before starting the container: xhost +local:docker"

CONFIG="${UGV_PROJECT}/config/rviz/ugv.rviz"
heading "rviz2"
step "Displays panel: enable IMU, cameras or costmap as those stages come up"
ugv_gl_offload
exec rviz2 -d "${CONFIG}" "$@"
