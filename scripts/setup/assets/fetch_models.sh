#!/usr/bin/env bash
# Fetch and export the neural networks the vehicle runs.
#
#   ./scripts/setup/assets/fetch_models.sh                 both
#   ./scripts/setup/assets/fetch_models.sh --segformer     Node 4 only
#   ./scripts/setup/assets/fetch_models.sh --engine        ...and build TensorRT engines
#
#   Node 4   SegFormer-B0    is the ground ahead drivable?
#
# Both land in ugv/models/ as ONNX. ONNX is what gets kept; a TensorRT .engine
# is built ON THE MACHINE THAT RUNS IT, because an engine is compiled for one
# GPU architecture, one TensorRT version and one precision. Copying one from the
# laptop to the Jetson fails at load with a message about serialisation rather
# than about architecture, which is a bad afternoon.
#
# ── Everything runs in the container ────────────────────────────────────────
#
# torch, transformers, onnx, ultralytics and trtexec are all in the image, so
# this needs nothing installed on the host and behaves identically on the
# laptop, the Jetson and the DGX. That is the point of the image: moving between
# devices for development or deployment should change nothing.
#
#     ./scripts/ugv.sh setup/fetch_models.sh
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

not_root

DO_SEG=1; DO_ENGINE=0
for a in "$@"; do
  case "${a}" in
    --engine)    DO_ENGINE=1 ;;
    -h|--help)   sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)           die "unknown option: ${a}" ;;
  esac
done

MODELS="${UGV_PROJECT}/models"
mkdir -p "${MODELS}"

# The image carries the whole export toolchain. Checked here rather than let to
# fail three commands later with a traceback about a missing module.
missing=""
for m in torch transformers onnx; do
  python3 -c "import ${m}" 2>/dev/null || missing="${missing} ${m}"
done
[ -z "${missing}" ] || die "missing:${missing}
       These live in the container. Run it there:
           ${UGV_REPO}/scripts/ugv.sh setup/fetch_models.sh $*
       If they are missing INSIDE the container, the image needs rebuilding:
           ${UGV_REPO}/scripts/ugv.sh image"

# ── Node 4 ──────────────────────────────────────────────────────────────────
if [ "${DO_SEG}" = "1" ]; then
  heading "SegFormer-B0  —  Node 4"
  if [ -f "${MODELS}/segformer_b0.onnx" ]; then
    ok "already exported (delete it to redo)"
  else
    python3 "${UGV_PROJECT}/tools/models/export_segformer.py" \
      "${MODELS}/segformer_b0.onnx" --width 640 --height 360 \
      || die "export failed"
  fi
fi

# ── The detector ────────────────────────────────────────────────────────────

# ── Engines ─────────────────────────────────────────────────────────────────
if [ "${DO_ENGINE}" = "1" ]; then
  heading "TensorRT engines"
  command -v trtexec >/dev/null 2>&1 || {
    warn "trtexec is not on this machine — engines are built ON THE VEHICLE"
    step "in the container:  ${UGV_REPO}/scripts/ugv.sh setup/fetch_models.sh --engine"
    exit 0
  }
  for m in segformer_b0; do
    [ -f "${MODELS}/${m}.onnx" ] || continue
    step "${m}: fp16"
    trtexec --onnx="${MODELS}/${m}.onnx" \
            --saveEngine="${MODELS}/${m}.engine" --fp16 >/dev/null 2>&1 \
      && ok "${MODELS}/${m}.engine" \
      || warn "${m}: trtexec failed — onnxruntime will be used instead"
  done
fi

echo
heading "use them"
step "./scripts/run/module/camera_segmentation.sh --engine ${MODELS}/segformer_b0.onnx"
step "./scripts/run/system/autonomy.sh --engine ${MODELS}/segformer_b0.onnx"
