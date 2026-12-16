#!/usr/bin/env bash
# Set up a DGX Spark. Deployment target 3 of 3: Ubuntu 24.04 arm64, ROS 2 Jazzy.
#
#   ./scripts/setup/machine/dgx.sh              docker, GPU runtime, base image, ugv:dgx
#   ./scripts/setup/machine/dgx.sh --models     ...and SAM 3.1 + the VLM weights
#
# Every step is idempotent and every download resumes, so on a bad link the
# answer to any failure is: run it again. Measured on the vehicle's 4G link at
# ~0.5 MB/s, the base image (11.6 GB) and the models (~21 GB) are the better
# part of a day — on a wired network, minutes.
#
# What it does NOT do: anything with the flight controller's parameters, and
# nothing interactive. The Hugging Face licences (SAM 3.1, Cosmos-Reason2) must
# be accepted in a browser first — see fetch_semantic_models.sh.
# ── Load the shared library ─────────────────────────────────────────────────
# --help BEFORE the root check: reading the documentation does not need
# privileges, and being told "run this with sudo" when you asked what it does is
# the wrong answer to the question.
case "${1:-}" in
  -h|--help) sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
not_root

MODELS=0
for a in "$@"; do
  case "${a}" in
    --models) MODELS=1 ;;
    *)        die "unknown option: ${a}" ;;
  esac
done

heading "UGV — DGX Spark setup"
source "${UGV_REPO}/scripts/lib/platform.sh"
step "detected: ${UGV_PLATFORM} (${UGV_DETECT_REASON})"
step "arch ${UGV_ARCH}, ROS 2 ${UGV_ROS_DISTRO}"
[ "${UGV_ARCH}" = "aarch64" ] || warn "expected aarch64; this is ${UGV_ARCH} — the NGC base tag is arm64-tested"

BASE="${UGV_NGC_IMAGE:-nvcr.io/nvidia/vllm:26.11-py3}"

# ── 1. Docker ────────────────────────────────────────────────────────────────
heading "1/5  Docker"
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  ok "present"
else
  sudo "${UGV_REPO}/scripts/setup/machine/docker.sh"
fi
if ! docker info >/dev/null 2>&1; then
  # Not in the group yet: join it. This terminal does not get the group until
  # you log in again, so ensure_docker carries on under `sg docker` instead of
  # making you start over.
  id -nG "$(id -un)" | grep -qw docker || sudo usermod -aG docker "$(id -un)"
  ensure_docker || die "cannot reach the docker daemon"
fi

# ── 2. GPU ───────────────────────────────────────────────────────────────────
heading "2/5  GPU passthrough"
step "$(nvidia-smi --query-gpu=name,driver_version,compute_cap --format=csv,noheader 2>/dev/null | head -1)"
if docker info 2>/dev/null | grep -q 'Runtimes:.*nvidia'; then
  ok "nvidia runtime registered"
else
  sudo "${UGV_REPO}/scripts/setup/machine/nvidia.sh"
fi

# ── 3. Access to the Teensy (and a V6X on USB) ──────────────────────────────
# The drive Teensy (and a CUAV V6X on USB, at the bench) enumerate as /dev/ttyACM*,
# group dialout. No udev rule is needed: the by-id names are stable. On the vehicle
# the V6X is on Ethernet (since 2026-12-16): ./scripts/run/module/fcu.sh --setup-net, once.
heading "3/5  Serial access (the drive Teensy; a V6X on USB)"
if id -nG | grep -qw dialout; then
  ok "in group dialout"
else
  sudo usermod -aG dialout "$(id -un)" && warn "added to dialout — takes effect at next login"
fi
ls /dev/serial/by-id/ 2>/dev/null | grep -i -E 'px4|ardupilot|cuav|fmu' | sed 's/^/   • /' || step "no flight controller plugged in (fine for now)"

# ── 4. Base image, then ugv:dgx ──────────────────────────────────────────────
# Pulled explicitly, with retries, BEFORE the build: `docker compose build`
# gives up on the first dropped layer, and on 11.6 GB over 4G there is always
# one. A completed layer is kept, so each retry costs only what was in flight.
heading "4/5  Images (${BASE}, then ugv:dgx)"
if docker image inspect "${BASE}" >/dev/null 2>&1; then
  ok "base image present"
else
  for attempt in $(seq 1 30); do
    docker pull "${BASE}" && break
    warn "pull attempt ${attempt} failed — retrying in 30 s (completed layers are kept)"
    sleep 30
  done
  docker image inspect "${BASE}" >/dev/null 2>&1 || die "could not pull ${BASE}"
fi
mkdir -p "${UGV_HF_CACHE:-${HOME}/.cache/huggingface}"
( cd "${UGV_DOCKER_DIR}" && HOST_UID="$(id -u)" HOST_GID="$(id -g)" \
    UGV_NGC_IMAGE="${BASE}" docker compose build dgx )
ok "ugv:dgx built"

# ── 5. Models ────────────────────────────────────────────────────────────────
heading "5/5  Model weights"
if [ "${MODELS}" = "1" ]; then
  "${UGV_REPO}/scripts/setup/assets/fetch_semantic_models.sh"
else
  step "skipped — ./scripts/setup/assets/fetch_semantic_models.sh when ready"
fi

heading "Ready"
cat <<'NEXT'
   ./scripts/ugv.sh build                       the ROS 2 workspace
   ./scripts/run/module/fcu.sh --probe          is the CUAV V6X talking?
   ./scripts/run/module/vlm.sh                  start and test the VLM server
   ./scripts/run/module/sam3.sh                 SAM 3.1 on the sample image
   ./scripts/run/system/semantic_terrain.sh     everything
NEXT
