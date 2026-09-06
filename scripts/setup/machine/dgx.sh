#!/usr/bin/env bash
# Set up a DGX Spark. Deployment target 3 of 3, Ubuntu 24.04 arm64, ROS 2 Jazzy.
#
#   ./scripts/setup/machine/dgx.sh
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
  -h|--help) sed -n '2,4p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
not_root

heading "UGV — DGX Spark setup"
source "${UGV_REPO}/scripts/lib/platform.sh"
step "detected: ${UGV_PLATFORM} (${UGV_DETECT_REASON})"
step "arch ${UGV_ARCH}, ROS 2 ${UGV_ROS_DISTRO}"

if [ "${UGV_ARCH}" != "aarch64" ]; then
  warn "expected aarch64; this is ${UGV_ARCH}. The image will still build,"
  warn "but the CUDA_TAG default assumes Blackwell arm64."
fi

# ── 1. Docker ────────────────────────────────────────────────────────────────
heading "1/5  Docker"
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  ok "present"
else
  sudo "${UGV_REPO}/scripts/setup/machine/docker.sh"
fi
docker info >/dev/null 2>&1 || die "cannot reach the docker daemon — add yourself to the docker group and log back in"

# ── 2. GPU ───────────────────────────────────────────────────────────────────
heading "2/5  GPU passthrough"
if command -v nvidia-smi >/dev/null 2>&1; then
  step "$(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>/dev/null | head -1)"
else
  warn "nvidia-smi not found"
fi
sudo "${UGV_REPO}/scripts/setup/machine/nvidia.sh"

# GB10 is compute capability 12.x and needs CUDA 13. A CUDA 12 image builds
# cleanly and then fails at the first kernel launch, which is a bad way to find
# out.
heading "3/5  CUDA version"
step "CUDA_TAG defaults to ${CUDA_TAG:-13.0.1-devel-ubuntu24.04}"
warn "GB10 is Blackwell (sm_12x) and REQUIRES CUDA 13. A CUDA 12 image builds"
warn "fine and fails at the first kernel launch. Override with:"
warn "  CUDA_TAG=<tag> ./scripts/setup/machine/dgx.sh"

# ── 4. Serial ────────────────────────────────────────────────────────────────
heading "4/5  Serial access to the board"
sudo "${UGV_REPO}/scripts/setup/machine/udev.sh"

# ── 5. Image ─────────────────────────────────────────────────────────────────
heading "5/5  Container image"
( cd "${UGV_DOCKER_DIR}" && UID="$(id -u)" GID="$(id -g)" \
    CUDA_TAG="${CUDA_TAG:-13.0.1-devel-ubuntu24.04}" docker compose build dgx )
ok "ugv:dgx built"

heading "Ready"
cat <<'NEXT'
   ./scripts/ugv.sh build              build the workspace
   ./scripts/run/operate/vehicle.sh        bring the vehicle up

   docs/algorithms.md §5 is the heavy profile: FAST-LIVO2 + nvblox + GPU MPPI.
   Confirm nvblox's arm64 / CUDA 13 packaging before committing to it.
NEXT
