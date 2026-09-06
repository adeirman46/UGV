#!/usr/bin/env bash
# Set up a Jetson Xavier NX. Deployment target 2 of 3, JetPack 5.1.x.
#
#   ./scripts/setup/machine/jetson.sh
#
# Assumes JetPack is already flashed — this sets up everything above it.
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
  -h|--help) sed -n '2,6p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
not_root

heading "UGV — Jetson Xavier NX setup"
source "${UGV_REPO}/scripts/lib/platform.sh"

if [ "${UGV_PLATFORM}" != "jetson" ]; then
  warn "this does not look like a Jetson (${UGV_DETECT_REASON})"
  warn "continuing anyway — set UGV_SERVICE=jetson to force the image"
fi

step "L4T ${UGV_L4T_TAG}"
if [ -f /etc/nv_tegra_release ]; then
  step "$(head -1 /etc/nv_tegra_release)"
fi

# ── 1. Docker + NVIDIA runtime ───────────────────────────────────────────────
heading "1/6  Docker"
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  ok "present"
else
  sudo "${UGV_REPO}/scripts/setup/machine/docker.sh"
fi
docker info >/dev/null 2>&1 || die "cannot reach the docker daemon — add yourself to the docker group and log back in"

# JetPack installs nvidia-container-runtime as part of the BSP. If it is missing
# the image will build and then fail to see the GPU at run time, which is a much
# more confusing failure than checking here.
if grep -q '"nvidia"' /etc/docker/daemon.json 2>/dev/null; then
  ok "the nvidia runtime is registered"
else
  warn "the nvidia container runtime is not registered with docker."
  warn "  sudo apt-get install -y nvidia-container-toolkit nvidia-container-runtime"
  warn "  then add \"default-runtime\": \"nvidia\" to /etc/docker/daemon.json and restart docker"
fi

# ── 2. Power and clocks ──────────────────────────────────────────────────────
heading "2/6  Power mode"
if command -v nvpmodel >/dev/null 2>&1; then
  step "current: $(sudo nvpmodel -q 2>/dev/null | tail -1)"
  warn "for autonomy, use the 6-core mode and pin the clocks:"
  warn "  sudo nvpmodel -m 2 && sudo jetson_clocks"
  warn "docs/algorithms.md budgets the edge profile at ~3 of 6 cores."
else
  warn "nvpmodel not found — is this really a Jetson?"
fi

# ── 3. Swap ──────────────────────────────────────────────────────────────────
heading "3/6  Swap"
swap_mb=$(free -m | awk '/^Swap:/ {print $2}')
if [ "${swap_mb:-0}" -lt 4000 ]; then
  warn "only ${swap_mb} MB of swap. 8 GB of RAM plus a colcon build is tight;"
  warn "linking rclcpp packages is where it runs out. To add 8 GB:"
  warn "  sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile"
  warn "  sudo mkswap /swapfile && sudo swapon /swapfile"
  warn "  echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab"
else
  ok "${swap_mb} MB of swap"
fi

# ── 4. Serial ────────────────────────────────────────────────────────────────
heading "4/6  Serial access to the board"
sudo "${UGV_REPO}/scripts/setup/machine/udev.sh"

# ── 5. Image ─────────────────────────────────────────────────────────────────
heading "5/6  Container image"
warn "building on the Jetson itself takes a while. A faster route is to build"
warn "on an x86 machine with 'docker buildx --platform linux/arm64' and push."
( cd "${UGV_DOCKER_DIR}" && UID="$(id -u)" GID="$(id -g)" L4T_TAG="${UGV_L4T_TAG}" \
    docker compose build jetson )
ok "ugv:jetson built against L4T ${UGV_L4T_TAG}"

# ── 6. Autostart ─────────────────────────────────────────────────────────────
heading "6/6  Start on boot"
step "the compose service restarts after a power cut, so:"
step "  ./scripts/ugv.sh up"
step "brings the vehicle back after a power cut. To disable: docker compose stop jetson"

heading "Ready"
cat <<'NEXT'
   ./scripts/ugv.sh build            build the workspace (on the Jetson)
   ./scripts/run/operate/vehicle.sh      bring the vehicle up
   ./scripts/run/inspect/diagnose.sh  is everything healthy?
NEXT
