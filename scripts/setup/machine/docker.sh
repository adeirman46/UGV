#!/usr/bin/env bash
# Install Docker Engine + the compose plugin from Docker's own repository.
#
#   sudo scripts/setup/machine/docker.sh
#
# Ubuntu's `docker.io` package is usually old enough to lack `docker compose`
# (the plugin) while providing `docker-compose` (the deprecated python one), and
# the two take different arguments. Installing from upstream avoids a whole class
# of "works on my machine".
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
  -h|--help) sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
need_root

heading "Docker Engine + compose plugin"

if command -v docker >/dev/null 2>&1 && docker compose version >/dev/null 2>&1; then
  ok "already installed: $(docker --version), $(docker compose version)"
  exit 0
fi

step "removing distro packages that conflict"
apt-get remove -y docker docker-engine docker.io containerd runc 2>/dev/null || true

step "adding Docker's apt repository"
apt-get update
apt-get install -y ca-certificates curl gnupg
install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg \
  | gpg --dearmor -o /etc/apt/keyrings/docker.gpg
chmod a+r /etc/apt/keyrings/docker.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] \
https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}") stable" \
  > /etc/apt/sources.list.d/docker.list

step "installing"
apt-get update
apt-get install -y docker-ce docker-ce-cli containerd.io \
                   docker-buildx-plugin docker-compose-plugin

# Without this every docker command needs sudo, and a sudo'd container writes
# root-owned files into the checkout.
if [ -n "${SUDO_USER:-}" ]; then
  step "adding ${SUDO_USER} to the docker group"
  usermod -aG docker "${SUDO_USER}"
  warn "log out and back in for the group change to take effect"
fi

ok "$(docker --version)"
ok "$(docker compose version)"
