#!/usr/bin/env bash
# The camera side of autonomy in one command: the VLM server, then SAM 3.1 live
# on the camera, prompted by it.
#
#   ./scripts/run/system/camera_autonomous.sh              vlm.sh, then sam3.sh's live window
#   ./scripts/run/system/camera_autonomous.sh --device 2   another camera
#   ./scripts/run/system/camera_autonomous.sh --frame      one camera frame, no window (over SSH)
#   ./scripts/run/system/camera_autonomous.sh --model nvidia/Cosmos-Reason2-2B   a smaller VLM
#
# camera -> Cosmos-Reason2 (vLLM) names the terrain in view, with a risk for
# each -> SAM 3.1 segments exactly those labels on every frame -> risk. Stages B
# and C of the plan; semantic_terrain.sh runs the same loop as ROS nodes, into
# the terrain map. Every option but --model goes to sam3.sh.
#
# The VLM server stays up when this exits: its first start compiles for
# minutes, and the next run then starts in seconds. Free its ~36 GB with
#   ./scripts/run/module/vlm.sh --stop
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
in_container && die "run this on the host: vlm.sh manages the VLM's own container"

VLM_ARGS=(); SAM_ARGS=(); prev=""
for a in "$@"; do
  if [ "${prev}" = "--model" ]; then VLM_ARGS+=(--model "${a}"); prev=""; continue; fi
  case "${a}" in
    --model)  prev="--model" ;;
    --no-vlm) die "without the VLM this is sam3.sh alone:  ./scripts/run/module/sam3.sh --no-vlm" ;;
    *)        SAM_ARGS+=("${a}") ;;
  esac
done
[ -n "${prev}" ] && die "--model needs a value"

# The server first, and only up-and-answering: vlm.sh's own check would hold
# the camera that SAM 3.1 is about to open.
heading "1/2  the VLM server"
"${UGV_REPO}/scripts/run/module/vlm.sh" --serve "${VLM_ARGS[@]}" \
  || die "the VLM server did not come up:  ./scripts/run/module/vlm.sh --logs"

heading "2/2  SAM 3.1 on the camera, prompted by the VLM"
exec "${UGV_REPO}/scripts/run/module/sam3.sh" "${SAM_ARGS[@]}"
