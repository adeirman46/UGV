#!/usr/bin/env bash
# Put rosbridge into the workspace volume, when the image does not have it.
#
#   ./scripts/setup/machine/link_packages.sh            install
#   ./scripts/setup/machine/link_packages.sh --check     is it there?
#   ./scripts/setup/machine/link_packages.sh --remove    take it out again
#
# ── Why this exists ─────────────────────────────────────────────────────────
#
# rosbridge_server belongs in the image. Dockerfile.dev stage 7c installs it,
# and on an image built from that Dockerfile this script has nothing to do —
# --check says so and exits.
#
# What it is for is the case in between. An earlier ugv:dev had rosbridge; a
# rebuild replaced it; and the stage that puts it back had been written but was
# never wired into the Dockerfile. The result is a machine where tablet_teleop.sh
# used to work and now stops with "rosbridge is not in this image" — with a
# 33 GB image whose only defect is 13 MB.
#
# Rebuilding for that means re-running every stage above it, PyTorch and CUDA
# included. Instead the .debs are unpacked into
#
#     ugv/install/_link
#
# which lives in the ugv-install NAMED VOLUME — the same one the colcon overlay
# uses, already mounted by every service in docker-compose.yml. So there is
# still exactly one image: the camera, the IMU, the GNSS, fastlio2, voxel and
# the console all run ugv:dev, and all of them see this through source_ros in
# scripts/lib/common.sh.
#
# It is a bridge and it is meant to be temporary. Once the image is rebuilt,
# --remove it: two copies of a package on AMENT_PREFIX_PATH is a debugging
# session nobody enjoys.
set -euo pipefail

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

MODE=install
while [ $# -gt 0 ]; do
  case "${1}" in
    --check)   MODE=check ;;
    --remove)  MODE=remove ;;
    -h|--help) sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

IMAGE="ugv:${UGV_SERVICE:-dev}"
DISTRO="${ROS_DISTRO:-humble}"
# The volume, by its full name. compose prefixes it with the project name, which
# is `ugv` from the `name:` key in docker-compose.yml — not from the directory,
# so this is stable no matter where the checkout sits.
VOL="ugv_ugv-install"
LINK="/install/_link"

# The packages. Kept here rather than in the script body so that --check, the
# install and the message all name the same set.
PKGS="ros-${DISTRO}-rosbridge-suite python3-tornado python3-bson tailscale"

in_container && die "run this on the host: it works on the volume, not inside a container"
command -v docker >/dev/null 2>&1 || die "docker is not installed"
ensure_docker || die "cannot use docker from this terminal (see above)"

heading "link packages"

# ── Is it needed at all? ────────────────────────────────────────────────────
if docker run --rm --entrypoint bash "${IMAGE}" -lc \
     "[ -d /opt/ros/${DISTRO}/share/rosbridge_server ]" 2>/dev/null; then
  ok "${IMAGE} already has rosbridge — nothing to do"
  step "if ${LINK} exists from before, remove it: $(basename "$0") --remove"
  [ "${MODE}" = "remove" ] || exit 0
fi

case "${MODE}" in
  check)
    if docker run --rm -v "${VOL}:/install" --entrypoint bash "${IMAGE}" -lc \
         "[ -d ${LINK}/opt/ros/${DISTRO}/share/rosbridge_server ]" 2>/dev/null; then
      ok "installed in the volume: ugv/install/_link"
    else
      warn "not installed — neither in the image nor in the volume"
      step "install it: $(basename "$0")"
      exit 1
    fi
    ;;

  remove)
    step "removing ${LINK}"
    docker run --rm --user root -v "${VOL}:/install" --entrypoint bash "${IMAGE}" \
      -lc "rm -rf ${LINK}"
    ok "removed"
    ;;

  install)
    step "unpacking ${PKGS// /, } into the workspace volume"
    # One container for the whole job: apt's cache lives in the container's
    # writable layer, so downloading in one `docker run` and extracting in the
    # next would extract nothing.
    #
    # --download-only, then dpkg -x. `apt-get install` would write into
    # /opt/ros inside the container, which is the image's layer and is thrown
    # away with the container — the exact mistake this script exists to avoid.
    docker run --rm --user root --network host -v "${VOL}:/install" \
      --entrypoint bash "${IMAGE}" -lc "
        set -e
        # Tailscale ships from its own repository, the same one
        # docker/deps/install_link.sh uses inside the image.
        install -d -m 0755 /usr/share/keyrings
        curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/jammy.noarmor.gpg \
          -o /usr/share/keyrings/tailscale-archive-keyring.gpg
        curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/jammy.tailscale-keyring.list \
          -o /etc/apt/sources.list.d/tailscale.list
        apt-get update -qq >/dev/null
        rm -f /var/cache/apt/archives/*.deb
        apt-get install -y --no-install-recommends --download-only ${PKGS} >/dev/null
        rm -rf ${LINK}; mkdir -p ${LINK}
        for d in /var/cache/apt/archives/*.deb; do dpkg -x \"\$d\" ${LINK}; done

        # dpkg -x unpacks; it does not run postinst. iptables gets its plain
        # names from update-alternatives in postinst, so an extracted tree has
        # iptables-nft and no iptables — and tailscaled, which shells out to
        # `iptables` by name for kernel-mode routing, comes up and cannot route.
        # nft, not legacy: that is the Ubuntu 22.04 default.
        S=${LINK}/usr/sbin
        if [ -x \"\$S/xtables-nft-multi\" ]; then
          for n in iptables ip6tables; do
            ln -sfn \"\$n-nft\"         \"\$S/\$n\"
            ln -sfn \"\$n-nft-save\"    \"\$S/\$n-save\"
            ln -sfn \"\$n-nft-restore\" \"\$S/\$n-restore\"
          done
        fi
        # Owned by the operator, not root: the volume is shared with a container
        # that runs as HOST_UID, and root-owned files in it are the thing that
        # makes the next colcon build fail.
        chown -R ${HOST_UID:-1000}:${HOST_GID:-1000} ${LINK}
        du -sh ${LINK}
      "
    ok "installed — source_ros picks it up, so every script sees it"
    step "verify: ./scripts/ugv.sh 'ros2 pkg prefix rosbridge_server'"
    ;;
esac
