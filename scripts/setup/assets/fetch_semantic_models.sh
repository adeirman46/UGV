#!/usr/bin/env bash
# The semantic stack's weights: SAM 3.1 and the VLM, into ~/.cache/huggingface.
#
#   ./scripts/setup/assets/fetch_semantic_models.sh                       SAM 3.1 + Cosmos-Reason2-8B
#   ./scripts/setup/assets/fetch_semantic_models.sh --vlm nvidia/Cosmos-Reason2-2B
#   ./scripts/setup/assets/fetch_semantic_models.sh --sam-only
#   ./scripts/setup/assets/fetch_semantic_models.sh --with-sam3          also SAM 3, the fallback
#
# BOTH ARE GATED. Once, in a browser, logged in to Hugging Face:
#   https://huggingface.co/facebook/sam3.1            (manual approval — can take a while)
#   https://huggingface.co/nvidia/Cosmos-Reason2-8B    (approved on the spot)
# then `hf auth login` on this machine (or put a read token in ~/.cache/huggingface/token).
#
# Sizes: SAM 3.1 3.5 GB, Cosmos-Reason2-8B 17.5 GB, -2B 4.9 GB. On the vehicle's
# 4G link (~0.5 MB/s) the 8B is most of a day — do this on a wired network.
# Interrupted? Run it again: every download resumes where it stopped.
#
# Runs on the HOST with nothing but python3: the cache is the host's, and the
# containers mount it read-only.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,21p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

VLM="${UGV_VLM_MODEL:-nvidia/Cosmos-Reason2-8B}"; SAM=1; DO_VLM=1; SAM3=0; prev=""
for a in "$@"; do
  if [ "${prev}" = "--vlm" ]; then VLM="${a}"; prev=""; continue; fi
  case "${a}" in
    --vlm)       prev="--vlm" ;;
    --sam-only)  DO_VLM=0 ;;
    --vlm-only)  SAM=0 ;;
    --with-sam3) SAM3=1 ;;
    *)           die "unknown option: ${a}" ;;
  esac
done
[ -n "${prev}" ] && die "--vlm needs a value"

need_cmd python3
export HF_HOME="${UGV_HF_CACHE:-${HOME}/.cache/huggingface}"
mkdir -p "${HF_HOME}"
if [ -z "${HF_TOKEN:-}" ] && [ ! -s "${HF_HOME}/token" ]; then
  die "no Hugging Face token. Run \`hf auth login\`, or put a read token in ${HF_HOME}/token"
fi
FETCH=(python3 -u "${UGV_PROJECT}/tools/models/hf_fetch.py" --connections "${UGV_HF_CONNECTIONS:-12}")

if [ "${SAM}" = "1" ]; then
  heading "SAM 3.1 (facebook/sam3.1)"
  "${FETCH[@]}" facebook/sam3.1
fi
if [ "${SAM3}" = "1" ]; then
  heading "SAM 3 (facebook/sam3) — the fallback checkpoint"
  "${FETCH[@]}" facebook/sam3 sam3.pt config.json
fi
if [ "${DO_VLM}" = "1" ]; then
  heading "VLM (${VLM})"
  "${FETCH[@]}" "${VLM}"
fi
ok "done. Cache: ${HF_HOME}/hub"
