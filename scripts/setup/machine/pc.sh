#!/usr/bin/env bash
# Set up a laptop or workstation from nothing. Development machine, target 1 of 3.
#
#   ./scripts/setup/machine/pc.sh
#
# Idempotent: safe to re-run after any step, which matters because the docker
# group change needs a logout in the middle and people re-run rather than
# remember where they were.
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
not_root

heading "UGV — development machine setup"
source "${UGV_REPO}/scripts/lib/platform.sh"
step "detected: ${UGV_PLATFORM} (${UGV_DETECT_REASON})"
[ "${UGV_PLATFORM}" = "dev" ] || warn "this looks like a ${UGV_PLATFORM}. You probably want setup_${UGV_PLATFORM}.sh"

# ── 1. Docker ────────────────────────────────────────────────────────────────
heading "1/5  Docker"
if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  ok "present"
else
  step "installing (needs sudo)"
  sudo "${UGV_REPO}/scripts/setup/machine/docker.sh"
fi
if ! docker info >/dev/null 2>&1; then
  warn "cannot talk to the docker daemon as $(id -un)."
  warn "  sudo usermod -aG docker $(id -un)   then log out and back in"
  die "re-run this script afterwards"
fi

# ── 2. GPU (optional) ────────────────────────────────────────────────────────
heading "2/5  GPU passthrough"
if [ "${UGV_HAS_GPU}" = "1" ]; then
  if docker run --rm --gpus all nvidia/cuda:12.4.1-base-ubuntu22.04 nvidia-smi >/dev/null 2>&1; then
    ok "containers can see the GPU"
  else
    step "installing the NVIDIA container toolkit (needs sudo)"
    sudo "${UGV_REPO}/scripts/setup/machine/nvidia.sh"
  fi
else
  ok "no NVIDIA GPU — skipping. Everything except CUDA inference still works."
fi

# ── 3. Serial ────────────────────────────────────────────────────────────────
heading "3/5  Serial access to the board"
sudo "${UGV_REPO}/scripts/setup/machine/udev.sh"

# ── 4. Image ─────────────────────────────────────────────────────────────────
heading "4/5  Container image"
step "building ugv:dev — several minutes the first time"
( cd "${UGV_DOCKER_DIR}" && UID="$(id -u)" GID="$(id -g)" docker compose build dev )
ok "ugv:dev built"

# ── 5. Prove it ──────────────────────────────────────────────────────────────
heading "5/5  Verifying"
"${UGV_REPO}/scripts/ugv.sh" test

heading "Ready"
cat <<'NEXT'
   ./scripts/ugv.sh                 shell inside the container
   ./scripts/ugv.sh build           build the ROS 2 workspace
   ./scripts/run/system/terrain.sh --check   the semantic map, no hardware
   ./scripts/run/system/autonomy.sh --check  what is built, what is publishing

   docs/semantic_navigation.md      the plan's stages, and how each is checked
NEXT
