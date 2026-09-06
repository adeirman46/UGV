#!/usr/bin/env bash
# The cameras and what the model makes of them. Nodes 3 and 4.
#
#   ./scripts/run/module/camera_segmentation.sh                 capture + the window
#   ./scripts/run/module/camera_segmentation.sh --devices 0,2   two cameras
#   ./scripts/run/module/camera_segmentation.sh --seg-camera 2  segment camera 2
#   ./scripts/run/module/camera_segmentation.sh --no-seg        capture only
#   ./scripts/run/module/camera_segmentation.sh --no-gui        on a vehicle
#   ./scripts/run/module/camera_segmentation.sh --list          which /dev/video* capture
#   ./scripts/run/module/camera_segmentation.sh --size 1280x720
#
# One script because they are one thing: segmentation without a camera has
# nothing to look at, and a camera whose output nobody classifies is a webcam.
# Running them separately meant starting two scripts in the right order and
# discovering the wrong one had the device.
#
# ── What comes out ──────────────────────────────────────────────────────────
#
#   /ugv/cam/index_<n>/image_raw       the cameras, by the index you gave them
#                                      (index_0, index_2 — a topic token cannot
#                                       start with a digit)
#   /ugv/cam/<name>/image_raw/compressed   what crosses the satellite link
#   /ugv/segmentation/classes          SegFormer's OWN 150 ADE20K class ids
#   /ugv/segmentation/mask             mono8: 0 drivable, 255 not
#   /camera_costmap_layer              the mask projected onto the ground
#
# TWO segmentation topics, deliberately. `mask` is the two-value collapse the
# costmap consumes and must stay cheap and unambiguous. `classes` is what the
# model actually predicted, and it is the only thing you can judge the collapse
# against — tuning traversable_classes by staring at a binary mask is guesswork,
# because every wrong pixel is the same shade of wrong.
#
# ── The window ──────────────────────────────────────────────────────────────
#
# Tick what you want to see; the grid rearranges itself. One fills the window,
# two sit side by side, three or four make a 2x2.
#
#   0, 2 …          a camera by its kernel index, opened directly
#   front, left …   the same camera through its ROS topic
#   segmentation    SegFormer's classes, in colour, over the front camera
#   drivable        the green/red collapse the costmap sees
#
# A V4L2 device streams to ONE process at a time. With the capture nodes running
# they hold the devices, so the topics are the ones that work — the window says
# so rather than showing a frozen frame.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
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

# EVERY capture-capable camera by default, not just the first.
#
# The viewer's picker lists every camera the kernel reports, so starting a
# capture node for only one of them means picking any other shows "no frames"
# against a camera that is plugged in and working. Filled in below.
DEVICES=""; SIZE=""; GUI=1; SEG=1; MODEL=""; ENGINE=""; LIST=0; HOST=0
# WHICH camera the model looks at, by index. One engine instance processes one
# stream: 150-class inference is not free, and spreading it over four cameras
# would divide the rate by four for three views nobody drives from. Empty means
# the first one in --devices.
SEG_CAM=""
while [ $# -gt 0 ]; do
  case "${1}" in
    --list)      LIST=1 ;;
    --devices)   DEVICES="${2:?--devices needs a list, e.g. 0,2}"; shift ;;
    --size)      SIZE="${2:?--size needs WxH, e.g. 1280x720}"; shift ;;
    --no-gui)    GUI=0 ;;
    --no-seg)    SEG=0 ;;
    --seg-camera) SEG_CAM="${2:?--seg-camera needs a name or an index}"; shift ;;
    --engine)    ENGINE="${2:?--engine needs a path}"; shift ;;
    --model)     MODEL="${2:?--model needs a .onnx}"; shift ;;
    --host)      HOST=1 ;;
    -h|--help)   sed -n '2,42p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           die "unknown option: ${1}" ;;
  esac
  shift
done

# Default to every camera that can actually capture. A UVC webcam registers two
# /dev/video nodes and only one of them produces frames; v4l2_devices.py knows
# which, and guessing here would start a node on a metadata device that fails to
# open with exactly the message a missing camera gives.
if [ -z "${DEVICES}" ] && [ "${LIST}" != "1" ]; then
  PY_LIST="$(find_python sys 2>/dev/null || true)"
  if [ -n "${PY_LIST}" ]; then
    # v4l2_devices.py prints a table; the capture-capable rows are the ones
    # marked YES, and their index is what --devices wants.
    DEVICES="$("${PY_LIST}" \
      "${UGV_PROJECT}/src/high_level/sensing/ugv_camera/scripts/v4l2_devices.py" \
      2>/dev/null | awk '$1 ~ /^\/dev\/video[0-9]+$/ && $2 == "YES" {
        gsub(/[^0-9]/, "", $1); print $1 }' | paste -sd, -)"
  fi
  [ -n "${DEVICES}" ] || DEVICES="0"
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

# In the container, on the GPU. onnxruntime here is CPU-only; in the image it
# has TensorRT and CUDA, and segmentation runs several times faster for it.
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

# Which camera the model reads. An index, because that is what the capture
# nodes call them — no position words, nothing to drift out of step.
SEG_NAME="${SEG_CAM}"
case "${SEG_CAM}" in
  front) SEG_NAME="$(echo "${DEVICES}" | cut -d, -f1)" ;;
esac
[ -n "${SEG_NAME}" ] || SEG_NAME="$(echo "${DEVICES}" | cut -d, -f1)"
SEG_TOPIC="/ugv/cam/index_${SEG_NAME}/image_raw"

heading "cameras: ${DEVICES}"
step "topics: /ugv/cam/<${DEVICES//,/,}>/image_raw"

ros2 launch ugv_camera cameras.launch.py "${CAM_ARGS[@]}" &
CAM_PID=$!
# ugv_release LAST, always. A later `trap` REPLACES an earlier one — it does
# not add to it — so every trap in this file has to carry it, or the module
# this script powered up keeps drawing current after the program is gone.
trap 'kill ${CAM_PID} ${SEG_PID:-} 2>/dev/null || true; ugv_release' EXIT INT TERM

step "waiting for the first frames"
for _ in $(seq 1 20); do
  sleep 1
  out_matches "${SEG_TOPIC}" ros2 topic list --no-daemon && break
done

if [ "${SEG}" = "1" ]; then
  ros2 pkg prefix ugv_segmentation >/dev/null 2>&1 \
    || die "ugv_segmentation is not built. Run: ./scripts/ugv.sh build"

  # An EMPTY value is not the same as an absent one: `engine:=` with nothing
  # after it is rejected outright as a malformed launch argument.
  # The camera the model reads. Without this the node keeps whatever the YAML
  # default says, and segments a topic nobody is publishing — 0 Hz, no error.
  SEG_ARGS=(image_topic:="${SEG_TOPIC}")
  if [ -n "${ENGINE}" ]; then
    [ -f "${ENGINE}" ] || die "no such file: ${ENGINE}"
    SEG_ARGS+=(engine:="${ENGINE}")
  else
    # The default the fetch script writes. Falling back to "everything is an
    # obstacle" without saying so would look like a working segmentation node.
    DEFAULT="${UGV_PROJECT}/models/segformer_b0.onnx"
    if [ -f "${DEFAULT}" ]; then
      SEG_ARGS+=(engine:="${DEFAULT}")
      step "model: ${DEFAULT}"
    else
      warn "no model — every pixel will be reported as an OBSTACLE"
      step "fetch one:  ./scripts/setup/assets/fetch_models.sh"
    fi
  fi

  step "segmenting ${SEG_NAME} (${SEG_TOPIC})"
  step "classes: /ugv/segmentation/classes   mask: /ugv/segmentation/mask"
  ros2 launch ugv_segmentation segmentation.launch.py "${SEG_ARGS[@]}" &
  SEG_PID=$!
fi

if [ "${GUI}" = "0" ]; then
  wait "${CAM_PID}"
  exit 0
fi

PY="$(find_python PyQt5)" || die "no python3 here can import PyQt5"
GUI_ARGS=(--device "${DEVICES}" --topic "${SEG_TOPIC}")
[ "${SEG}" = "1" ] && GUI_ARGS+=(--mask /ugv/segmentation/mask) || true
[ -n "${MODEL}" ] && GUI_ARGS+=(--model "${MODEL}") || true

step "close the window to stop"
"${PY}" "${UGV_PROJECT}/tools/gui/camera_gui.py" "${GUI_ARGS[@]}"
