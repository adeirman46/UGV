#!/usr/bin/env bash
# The cameras on ROS 2: capture, and a window to look at them. Node 3.
#
#   ./scripts/run/module/camera.sh                 every camera that can capture + the window
#   ./scripts/run/module/camera.sh --devices 0,2   just these (kernel indices)
#   ./scripts/run/module/camera.sh --no-gui        on a vehicle
#   ./scripts/run/module/camera.sh --list          which /dev/video* can capture
#   ./scripts/run/module/camera.sh --size 1280x720
#   ./scripts/run/module/camera.sh --calibrate     the lens: a checkerboard, a live window
#                                                 (--board 9x6 --square 0.025 --model fisheye|pinhole)
#
# What the camera MEANS is not here. The plan's semantic stage is the VLM
# naming the terrain and SAM 3.1 segmenting it:
#   ./scripts/run/module/sam3.sh                     both, live on the camera, no ROS
#   ./scripts/run/system/semantic_terrain.sh         the ROS nodes, into the terrain map
# With those running, tick "SAM 3.1 risk" in this window to see
# /ugv/semantics/overlay beside the raw picture.
#
# ── What comes out ──────────────────────────────────────────────────────────
#
#   /ugv/cam/index_<n>/image_raw              the cameras, by the index you gave them
#                                             (index_0, index_2 — a topic token cannot
#                                              start with a digit)
#   /ugv/cam/index_<n>/image_raw/compressed   what crosses the satellite link
#
# A V4L2 device streams to ONE process at a time. With the capture nodes running
# they hold the devices, so the window shows their topics — and sam3.sh, which
# opens the camera itself, cannot run at the same time.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# The relay re-runs this script inside the container, so it needs the arguments
# exactly as they arrived — option parsing shifts them away.
UGV_ARGV=("$@")

# What this script powers up, and therefore owns turning off. ugv_release runs
# from the exit trap below: nothing here should keep drawing power once the
# program is gone.
ugv_claim camera
trap ugv_release EXIT INT TERM

DEVICES=""; SIZE=""; GUI=1; LIST=0; HOST=0; CALIBRATE=0; CAL_ARGS=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --list)      LIST=1 ;;
    --devices)   DEVICES="${2:?--devices needs a list, e.g. 0,2}"; shift ;;
    --size)      SIZE="${2:?--size needs WxH, e.g. 1280x720}"; shift ;;
    --no-gui)    GUI=0 ;;
    --host)      HOST=1 ;;
    # Everything after --calibrate is the calibration tool's own options.
    --calibrate) CALIBRATE=1; shift; CAL_ARGS=("$@"); break ;;
    -h|--help)   sed -n '2,28p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           die "unknown option: ${1}" ;;
  esac
  shift
done

# ── The lens ────────────────────────────────────────────────────────────────
# OpenCV straight on the camera, no ROS: hold a printed checkerboard in front of
# it and the tool keeps views, fits the lens (fisheye by default — the IMX900's
# is wide) and writes ugv_camera/config/calibration/<name>.yaml, which the
# capture node publishes as camera_info and the terrain map projects through.
# The camera must be free: nothing else may be capturing from it.
if [ "${CALIBRATE}" = "1" ]; then
  DEV=""; REST=(); i=0
  while [ "${i}" -lt "${#CAL_ARGS[@]}" ]; do
    if [ "${CAL_ARGS[${i}]}" = "--device" ]; then
      i=$((i + 1)); DEV="${CAL_ARGS[${i}]:-}"
    else
      REST+=("${CAL_ARGS[${i}]}")
    fi
    i=$((i + 1))
  done
  if ! in_container; then
    DEV="$(camera_device "${DEV}")" || die "no camera found (ls /dev/video*)"
    if [ "${HOST}" != "1" ]; then
      relay_to_container --calibrate --device "${DEV}" "${REST[@]}" || true
      die "the calibration runs in the ugv:dgx container, which could not be started (see above)"
    fi
  fi
  [ -n "${DISPLAY:-}" ] || printf '%s\n' "${REST[@]}" | grep -qx -- "--from-images" \
    || die "no DISPLAY: the calibration window needs a desktop (export DISPLAY=:1)"
  heading "lens calibration: $(camera_label "${DEV}")"
  exec python3 "${UGV_PROJECT}/tools/calib/camera_intrinsics.py" --device "${DEV}" "${REST[@]}"
fi

# EVERY capture-capable camera by default, not just the first. The window's
# picker lists every camera the kernel reports, so starting a capture node for
# only one of them means picking any other shows "no frames" against a camera
# that is plugged in and working.
#
# A UVC camera registers two /dev/video nodes and only one of them produces
# frames; v4l2_devices.py knows which, and guessing here would start a node on
# a metadata device that fails to open with exactly the message a missing
# camera gives.
if [ -z "${DEVICES}" ] && [ "${LIST}" != "1" ]; then
  PY_LIST="$(find_python sys 2>/dev/null || true)"
  if [ -n "${PY_LIST}" ]; then
    # The capture-capable rows are marked YES; their index is what --devices wants.
    DEVICES="$("${PY_LIST}" \
      "${UGV_PROJECT}/src/high_level/sensing/ugv_camera/scripts/v4l2_devices.py" \
      2>/dev/null | awk '$1 ~ /^\/dev\/video[0-9]+$/ && $2 == "YES" {
        gsub(/[^0-9]/, "", $1); print $1 }' | paste -sd, - || true)"
  fi
  # `|| true` above: with no camera v4l2_devices.py exits 1, and under
  # set -e -o pipefail that used to end this script without a word.
  if [ -z "${DEVICES}" ]; then
    ls /dev/video* >/dev/null 2>&1 || die "no camera: nothing at /dev/video* (is it plugged in? lsusb)"
    DEVICES="0"
  fi
fi

# A USB 3 camera on a USB 2 link offers only its slowest modes, and nothing in
# software gets more out of it. Measured on the DGX (2026-12-08): the Arducam
# B0627 (IMX900) enumerated at 480 Mb/s advertised exactly ONE mode, YUYV
# 2064x1552 at 5 fps, where it is a 30+ fps camera on USB 3. The kernel says
# which link it got; say it here, before the slowness reads as a software bug.
# On the host only: the relayed copy would say it twice.
if ! in_container; then
  _seen=" "
  for _node in /sys/class/video4linux/video*; do
    [ -e "${_node}/device" ] || continue
    # One USB device registers two video nodes; warn once per camera.
    _usb="$(readlink -f "${_node}/device/.." 2>/dev/null || true)"
    case "${_seen}" in *" ${_usb} "*) continue ;; esac
    _seen="${_seen}${_usb} "
    _speed="$(cat "${_usb}/speed" 2>/dev/null || true)"
    _name="$(cat "${_usb}/product" 2>/dev/null || true)"
    if [ -n "${_speed}" ] && [ "${_speed%%.*}" -lt 5000 ] \
       && printf '%s' "${_name}" | grep -qi "usb3"; then
      warn "/dev/${_node##*/} (${_name}) is on a USB 2 link: ${_speed} Mb/s"
      step "there it offers only its slow modes (this Arducam: YUYV 2064x1552 at 5 fps)."
      step "a USB 3 cable straight into a DGX USB-C port, no USB 2 hub, extension or"
      step "adapter; then 'lsusb -t' shows the camera at 5000M or more."
    fi
  done
fi

# --list BEFORE anything else. It asks the kernel what each /dev/video node is,
# which needs no ROS, no workspace and no container — and it is the first thing
# you want when a camera will not open, which is exactly when the rest is least
# likely to be running.
if [ "${LIST}" = "1" ]; then
  heading "video devices"
  PY="$(find_python sys)" || die "no usable python3"
  exec "${PY}" \
    "${UGV_PROJECT}/src/high_level/sensing/ugv_camera/scripts/v4l2_devices.py"
fi

# ROS 2 is in the container.
if [ "${HOST}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

if [ "${GUI}" = "1" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  warn "no display — running without the window"
  GUI=0
fi

source_ros

ros2 pkg prefix ugv_camera >/dev/null 2>&1 \
  || die "ugv_camera is not built. Run: ./scripts/ugv.sh build"

CAM_ARGS=("devices:=${DEVICES}")
if [ -n "${SIZE}" ]; then
  W="${SIZE%x*}"; H="${SIZE#*x}"
  [ "${W}" != "${SIZE}" ] || die "--size wants WxH, e.g. 1280x720"
  CAM_ARGS+=("width:=${W}" "height:=${H}")
fi
FIRST_TOPIC="/ugv/cam/index_$(echo "${DEVICES}" | cut -d, -f1)/image_raw"
# The window reads the JPEG: 2064x1552 raw is 9.6 MB a frame, too much for DDS.
VIEW_TOPIC="${FIRST_TOPIC}/compressed"

heading "cameras: ${DEVICES}"
step "topics: /ugv/cam/index_<${DEVICES//,/,}>/image_raw"

ros2 launch ugv_camera cameras.launch.py "${CAM_ARGS[@]}" &
CAM_PID=$!
# ugv_release LAST, always. A later `trap` REPLACES an earlier one — it does
# not add to it — so every trap in this file has to carry it, or the module
# this script powered up keeps drawing current after the program is gone.
trap 'kill ${CAM_PID} 2>/dev/null || true; ugv_release' EXIT INT TERM

step "waiting for the first frames"
for _ in $(seq 1 20); do
  sleep 1
  out_matches "${FIRST_TOPIC}" ros2 topic list --no-daemon && break
done

if [ "${GUI}" = "0" ]; then
  wait "${CAM_PID}"
  exit 0
fi

PY="$(find_python PyQt5)" || die "no python3 here can import PyQt5"
step "close the window to stop"
"${PY}" "${UGV_PROJECT}/tools/gui/camera_gui.py" --device "${DEVICES}" --topic "${VIEW_TOPIC}"
