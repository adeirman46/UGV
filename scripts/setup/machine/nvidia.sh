#!/usr/bin/env bash
# Let containers see the GPU.
#
#   sudo scripts/setup/machine/nvidia.sh
#
# Needed on the workstation and on the DGX Spark. NOT needed on a Jetson running
# JetPack — L4T ships its own container runtime that mounts the host CUDA
# libraries in, which is why Dockerfile.jetson installs no CUDA at all.
# ── Load the shared library ─────────────────────────────────────────────────
# Resolved ABSOLUTELY, so this works from any working directory, and FATAL on
# failure — because `set -euo pipefail` lives inside common.sh. A source that
# quietly fails therefore leaves the script running with no error handling AND no
# helpers, which is how one missing file turns into a cascade of "command not
# found" and finally an stty on an empty device name. Fail here, loudly, once.
# --help BEFORE the root check: reading the documentation does not need
# privileges, and being told "run this with sudo" when you asked what it does is
# the wrong answer to the question.
case "${1:-}" in
  -h|--help) sed -n '2,8p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
need_root
source "${UGV_REPO}/scripts/lib/platform.sh"

heading "NVIDIA Container Toolkit"

if [ "${UGV_PLATFORM}" = "jetson" ]; then
  ok "Jetson: JetPack provides its own runtime — nothing to install"
  step "verify with: docker run --rm --runtime nvidia dustynv/ros:humble-ros-base-l4t-${UGV_L4T_TAG} nvidia-smi"
  exit 0
fi

if ! command -v nvidia-smi >/dev/null 2>&1; then
  warn "no NVIDIA driver found — skipping. The CPU paths all still work."
  exit 0
fi

if command -v nvidia-ctk >/dev/null 2>&1; then
  ok "already installed"
else
  step "adding the repository"
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
    | gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    > /etc/apt/sources.list.d/nvidia-container-toolkit.list
  apt-get update
  apt-get install -y nvidia-container-toolkit
fi

step "configuring the docker runtime"
nvidia-ctk runtime configure --runtime=docker
systemctl restart docker

ok "done. Verify: docker run --rm --gpus all nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi"
