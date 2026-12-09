#!/usr/bin/env bash
# The vehicle's IP cameras, decoded here and published as JPEG for the console:
#   /ugv/cam/cctv/image_raw/compressed   the console's FRONT: the CCTV on the rear hoop, looking forward
#   /ugv/cam/rear/image_raw/compressed   the console's REAR
#   /ugv/cam/zoom/image_raw/compressed   the console's ZOOM (192.168.8.162), and its lens over ONVIF:
#                                        /ugv/cam/zoom/ptz/command, /ugv/cam/zoom/ptz/state
#
#   ./scripts/run/module/ipcams.sh                    all three (ugv_camera/config/ipcams.yaml)
#   ./scripts/run/module/ipcams.sh --cameras cctv     one
#
# Each camera is opened only while something subscribes (the console showing it), and
# closed again 10 s after. The console cannot play the cameras' H.264, hence JPEG.
# Logins go in ugv/src/high_level/sensing/ugv_camera/config/ipcams.local.yaml (not in git):
#   cameras:
#     cctv: {url: "rtsp://admin:...@192.168.8.161:554/cam/realmonitor?channel=1&subtype=1"}
# (the zoom camera needs none: its factory login). A refused login is retried only every 10 min
# (a Dahua locks its account after 5 bad ones).
# The cameras are 192.168.8.161 / .162 / .163 on the Ethernet port: this machine needs an address on
# 192.168.8.0/24 there, or the gateway switcher's /32 routes (ugv_camera/config/ipcams.yaml).
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

CAMS=""
while [ $# -gt 0 ]; do
  case "${1}" in
    --cameras) [ $# -ge 2 ] || die "--cameras needs a list (cctv,rear,zoom)"; CAMS="${2}"; shift ;;
    -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

# One set of camera nodes: two would each open every camera and each try its login.
# Asked out here: the host sees every process, the container only its own.
if ! in_container && pgrep -f 'ipcam_node[.]py --ros-args' >/dev/null 2>&1; then
  die "the IP camera nodes already run (this script, or autonomy.sh's): ros2 node list | grep ipcam"
fi

relay_to_container "${UGV_SCRIPT_ARGV[@]}" || true
source_ros
ros2 pkg prefix ugv_camera >/dev/null 2>&1 || die "ugv_camera is not built. Run: ./scripts/ugv.sh build ugv_camera"

heading "IP cameras -> /ugv/cam/<name>/image_raw/compressed (opened while watched)"
args=()
if [ -n "${CAMS}" ]; then args+=(cameras:="${CAMS}"); fi
step "watch: the console's FRONT / REAR / ZOOM buttons, or ros2 topic hz /ugv/cam/cctv/image_raw/compressed"
exec ros2 launch ugv_camera ipcams.launch.py "${args[@]}"
