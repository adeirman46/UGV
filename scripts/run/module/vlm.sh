#!/usr/bin/env bash
# The VLM server — vLLM serving Cosmos-Reason2 on the DGX — and a check that it answers.
#
#   ./scripts/run/module/vlm.sh                    start it if needed, wait, ask it about the camera
#   ./scripts/run/module/vlm.sh --model nvidia/Cosmos-Reason2-2B     a smaller, faster model
#   ./scripts/run/module/vlm.sh --serve            start it if needed and wait; ask nothing
#   ./scripts/run/module/vlm.sh --check            ask a server that is already up
#   ./scripts/run/module/vlm.sh --device 2         ...about another camera (a number or a /dev path)
#   ./scripts/run/module/vlm.sh --sample           ...about the bundled photo instead
#   ./scripts/run/module/vlm.sh --logs             follow the server's log
#   ./scripts/run/module/vlm.sh --stop             stop it and free ~36 GB of unified memory
#
# The weights must be on disk first — the server runs OFFLINE, because one that
# reaches for huggingface.co at startup hangs in a field with no signal:
#   ./scripts/setup/assets/fetch_semantic_models.sh
#
# The first start compiles CUDA graphs and takes several minutes; later starts
# reuse the cache in the ugv-vllm-cache volume. It serves on 127.0.0.1:8000 only.
#
# The check sends one camera frame (kept as outputs/vlm/camera.jpg) and prints
# the terrain table the VLM answers: labels, risk, preferred. To watch the VLM
# drive SAM 3.1 on the camera, live:  ./scripts/run/module/sam3.sh
# Both in one command:  ./scripts/run/system/camera_autonomous.sh
#
# Any Qwen3-VL-family model works behind the same name (ugv-vlm), e.g.
#   --model Qwen/Qwen3-VL-8B-Instruct     the plan's fallback, not gated
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,26p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
in_container && die "run this on the host: it manages the vlm container itself"

MODE=start; MODEL="${UGV_VLM_MODEL:-nvidia/Cosmos-Reason2-8B}"; prev=""; DEV=""; SAMPLE=0
for a in "$@"; do
  if [ "${prev}" = "--model" ]; then MODEL="${a}"; prev=""; continue; fi
  if [ "${prev}" = "--device" ]; then DEV="${a}"; prev=""; continue; fi
  case "${a}" in
    --model)  prev="--model" ;;
    --device) prev="--device" ;;
    --sample) SAMPLE=1 ;;
    --check)  MODE=check ;;
    --serve)  MODE=serve ;;
    --logs)   MODE=logs ;;
    --stop)   MODE=stop ;;
    *)        die "unknown option: ${a}" ;;
  esac
done
[ -n "${prev}" ] && die "${prev} needs a value"

need_cmd docker
need_cmd curl
ensure_docker "$@" || die "cannot use docker from this terminal (see above)"
export UGV_VLM_MODEL="${MODEL}" HOST_UID HOST_GID
HOST_UID="$(id -u)"; HOST_GID="$(id -g)"
HF_CACHE="${UGV_HF_CACHE:-${HOME}/.cache/huggingface}"
mkdir -p "${HF_CACHE}"
PORT="${UGV_VLM_PORT:-8000}"
URL="http://127.0.0.1:${PORT}/v1"
cd "${UGV_DOCKER_DIR}"

case "${MODE}" in
  logs) exec docker compose logs -f vlm ;;
  stop) docker compose stop vlm && ok "stopped" ; exit 0 ;;
esac

if [ "${MODE}" = "start" ] || [ "${MODE}" = "serve" ]; then
  snapshot="${HF_CACHE}/hub/models--${MODEL//\//--}/snapshots"
  if [ ! -d "${snapshot}" ] || ! ls "${snapshot}"/*/config.json >/dev/null 2>&1; then
    die "${MODEL} is not downloaded. The server is offline by design:
       ./scripts/setup/assets/fetch_semantic_models.sh --vlm ${MODEL}"
  fi
  running="$(docker compose ps --status running --format '{{.Name}}' vlm 2>/dev/null || true)"
  if [ -n "${running}" ] && ! docker inspect ugv-vlm --format '{{join .Args " "}}' | grep -q -- "${MODEL}"; then
    step "the server is up with a different model — restarting with ${MODEL}"
    docker compose stop vlm >/dev/null
    running=""
  fi
  if [ -z "${running}" ]; then
    heading "starting vLLM: ${MODEL}"
    docker compose up -d vlm
  fi
  step "waiting for ${URL} (the first start compiles; several minutes)"
  for _ in $(seq 1 180); do
    curl -sf "${URL}/models" >/dev/null 2>&1 && break
    if [ -z "$(docker compose ps --status running --format '{{.Name}}' vlm 2>/dev/null)" ]; then
      docker compose logs --tail 40 vlm
      die "the vlm container exited — its log is above"
    fi
    sleep 5
  done
  curl -sf "${URL}/models" >/dev/null 2>&1 || die "no answer after 15 minutes: ./scripts/run/module/vlm.sh --logs"
  ok "serving ${MODEL} as ugv-vlm on ${URL}"
fi
# --serve: up and answering is all that was asked. camera_autonomous.sh uses
# it before SAM 3.1 takes the camera, which the check below would hold.
[ "${MODE}" = "serve" ] && exit 0

# What to ask about: the camera, found here on the host where udev is.
CHECK=()
if [ "${SAMPLE}" != "1" ]; then
  if cam="$(camera_device "${DEV}")"; then
    CHECK+=(--camera "${cam}")
    step "camera: ${cam}"
  elif [ -n "${DEV}" ]; then
    die "no camera at ${DEV} (ls /dev/video*)"
  else
    warn "no camera found — asking about the sample photo"
  fi
fi

if [ "${#CHECK[@]}" -gt 0 ]; then heading "asking it about the camera"; else heading "asking it about the sample photo"; fi
# In ugv:dgx: the check needs PIL, numpy and OpenCV, and nothing on the host has to.
# Twice: the first answer includes the image encoder's warm-up, the second is
# what every later one costs.
"${UGV_REPO}/scripts/ugv.sh" python3 /workspace/ugv/tools/semantics/vlm_check.py \
  --base-url "${URL}" --repeat 2 "${CHECK[@]}" || exit $?
echo
step "watch it drive SAM 3.1 on the camera:  ./scripts/run/module/sam3.sh"
