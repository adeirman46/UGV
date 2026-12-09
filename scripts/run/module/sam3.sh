#!/usr/bin/env bash
# SAM 3.1 on the camera, prompted by the VLM — the plan's semantic loop, no ROS.
#
#   ./scripts/run/module/sam3.sh                  LIVE window on the camera (VLM labels if its server is up)
#   ./scripts/run/module/sam3.sh --no-vlm         live, the fixed terrain labels only
#   ./scripts/run/module/sam3.sh --labels person chair=0.6 floor=0.1    live, your labels (=risk)
#   ./scripts/run/module/sam3.sh --device 2       another camera (a number, or a /dev path)
#   ./scripts/run/module/sam3.sh --frame          one camera frame: timed, overlay written, no window
#   ./scripts/run/module/sam3.sh --sample         the bundled photo, timed (no camera needed)
#   ./scripts/run/module/sam3.sh photo.jpg --labels "dirt trail=0.1" "mud puddle=0.8"
#
# camera -> VLM -> SAM 3.1 -> risk. Cosmos-Reason2 (start it once with
# ./scripts/run/module/vlm.sh, or run both with
# ./scripts/run/system/camera_autonomous.sh) looks at the camera when the scene changes and
# names the terrain in view, with a risk for each. SAM 3.1 segments exactly
# those labels on every frame. With no server, SAM uses the fixed labels in
# config/semantics.yaml, and switches to the VLM's by itself once it is up.
#
# The window: the VLM's answer along the top, the labels (risk, instances
# found; * = preferred surface) on the left, SAM's rate along the bottom, and a
# countdown while SAM loads (~15 s). Keys: v ask the VLM now, r colour by risk,
# a aligned (the exact frame SAM saw), s snapshot, q / Esc quit.
#
# No display (over SSH) means --frame; no camera means --sample.
# Writes outputs/sam3/<name>_overlay.png and _risk.png. Needs the SAM 3.1
# checkpoint (./scripts/setup/assets/fetch_semantic_models.sh --sam-only).
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

# ── What to look at ─────────────────────────────────────────────────────────
# An image, if one is given FIRST. Then this script's own options; everything
# else (--labels, --no-vlm, --from-vlm, --context, --width ...) goes to Python.
MODE=""; DEV=""; IMAGE=""; PASS=()
if [ -n "${1:-}" ] && [ "${1#-}" = "${1}" ]; then
  IMAGE="$1"; MODE=image; shift
fi
while [ $# -gt 0 ]; do
  case "$1" in
    --live)   MODE=live
              # `--live 2`, the older way of naming the camera
              if [ -n "${2:-}" ] && [ "${2#-}" = "$2" ]; then DEV="$2"; shift; fi ;;
    --frame)  MODE=frame ;;
    --sample) MODE=image ;;
    --device) DEV="${2:?--device needs a number or a /dev path}"; shift ;;
    *)        PASS+=("$1") ;;
  esac
  shift
done

# An image path given on the host means nothing inside the container, whose
# working directory is /workspace/ugv. Make it relative to the repository,
# which the container mounts at the same place under ${UGV_REPO}.
if [ -n "${IMAGE}" ] && ! in_container; then
  [ -f "${IMAGE}" ] || die "no such image: ${IMAGE}"
  img="$(realpath "${IMAGE}")"
  case "${img}" in
    "${UGV_REPO}"/*) IMAGE="@repo/${img#"${UGV_REPO}"/}" ;;
    *) die "put the image somewhere under ${UGV_REPO} (outputs/ is ignored by git) — the container only sees the repository" ;;
  esac
fi
if in_container && [ "${IMAGE#@repo/}" != "${IMAGE}" ]; then
  IMAGE="${UGV_REPO}/${IMAGE#@repo/}"
fi

# The camera, unless an image was asked for. Found here, before the relay, so
# the container is handed one exact device and never has to guess.
if [ "${MODE}" != "image" ]; then
  if [ -n "${DEV}" ]; then
    cam="$(camera_device "${DEV}")" || die "no camera at ${DEV} (ls /dev/video*)"
    DEV="${cam}"
  elif DEV="$(camera_device)"; then
    :
  elif [ -z "${MODE}" ]; then
    warn "no camera found — the sample photo instead (ls /dev/video*)"
    MODE=image
  else
    die "no camera found (ls /dev/video*)"
  fi
fi
if [ -z "${MODE}" ]; then
  if [ -n "${DISPLAY:-}" ]; then
    MODE=live
  else
    MODE=frame
    step "no display: one frame from the camera, no window"
  fi
fi

# The arguments as they will arrive in the container: explicit, nothing to redo.
ARGS=()
case "${MODE}" in
  image) if [ -n "${IMAGE}" ]; then ARGS+=("${IMAGE}"); else ARGS+=(--sample); fi ;;
  *)     ARGS+=("--${MODE}" --device "${DEV}") ;;
esac
ARGS+=("${PASS[@]}")

if [ "${UGV_HOST:-0}" != "1" ]; then
  relay_to_container "${ARGS[@]}" || true
  # Still here: the relay could not start the container. The host has no torch
  # and no SAM 3, so running on would only end in an ImportError.
  in_container || die "SAM 3.1 runs in the ugv:dgx container, and it could not be started (see above). UGV_HOST=1 runs it here anyway."
fi

# Offline: the checkpoint is either in the cache or this should say so now,
# not hang on a download over the vehicle's link.
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"
TOOLS="${UGV_PROJECT}/tools/semantics"
out="${UGV_REPO}/outputs/sam3"
mkdir -p "${out}"

case "${MODE}" in
  live)
    [ -n "${DISPLAY:-}" ] || die "no DISPLAY: the live window needs a desktop. --frame works without one."
    # The live window asks the VLM by itself; --from-vlm is what it already does.
    LIVE=()
    for a in "${PASS[@]}"; do [ "${a}" = "--from-vlm" ] || LIVE+=("${a}"); done
    heading "SAM 3.1 live on $(camera_label "${DEV}") — q / Esc closes it"
    exec python3 "${TOOLS}/sam3_live.py" --device "${DEV}" "${LIVE[@]}"
    ;;
  frame)
    heading "SAM 3.1 on one frame from $(camera_label "${DEV}")"
    exec python3 "${TOOLS}/sam3_check.py" --camera "${DEV}" "${PASS[@]}" --out "${out}/camera"
    ;;
  image)
    name="sample"
    [ -n "${IMAGE}" ] && name="$(basename "${IMAGE%.*}")"
    heading "SAM 3.1 check"
    if [ -n "${IMAGE}" ]; then
      exec python3 "${TOOLS}/sam3_check.py" "${IMAGE}" "${PASS[@]}" --out "${out}/${name}"
    fi
    exec python3 "${TOOLS}/sam3_check.py" "${PASS[@]}" --out "${out}/${name}"
    ;;
esac
