#!/usr/bin/env bash
# Everything the satellite link needs, inside the image.
#
#   tailscale              the tunnel through Starlink's carrier-grade NAT
#   zenoh-bridge-ros2dds   ROS 2 to ROS 2, for the operator laptop
#   rosbridge_server       WebSocket, for a phone or tablet — ROS Mobile and
#                          Foxglove speak this and cannot speak DDS
#
# TAILSCALE RUNS IN THE CONTAINER, in kernel mode. It needs /dev/net/tun and
# NET_ADMIN, and because the container shares the host network namespace the
# tailscale0 interface it creates IS the host's. The binary and the state live
# here; nothing is installed on the machine.
#
# ZENOH IS THE MUSL BUILD, not the .deb. Eclipse's package wants libc6 >= 2.38
# and this image is Ubuntu 22.04 with 2.35, so it cannot be installed at all:
#   zenoh-bridge-ros2dds : Depends: libc6 (>= 2.38) but 2.35 is to be installed
# The musl standalone is statically linked and does not care.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set}"
ZENOH_VERSION="${ZENOH_VERSION:-1.10.0}"

apt-get update
apt-get install -y --no-install-recommends \
    unzip ca-certificates curl gnupg iproute2 iptables \
    "ros-${ROS_DISTRO}-rosbridge-suite"

# ── Tailscale, from its own repository ──────────────────────────────────────
install -d -m 0755 /usr/share/keyrings
curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/jammy.noarmor.gpg \
  -o /usr/share/keyrings/tailscale-archive-keyring.gpg
curl -fsSL https://pkgs.tailscale.com/stable/ubuntu/jammy.tailscale-keyring.list \
  -o /etc/apt/sources.list.d/tailscale.list
apt-get update
apt-get install -y --no-install-recommends tailscale

# ── Zenoh: NOT INSTALLED, and here is why ───────────────────────────────────
# Every prebuilt zenoh-bridge-ros2dds fails on this base image:
#
#   .deb           Depends: libc6 (>= 2.38); this is Ubuntu 22.04 with 2.35
#   gnu standalone /lib/x86_64-linux-gnu/libc.so.6: version `GLIBC_2.38' not found
#   musl standalone dynamically linked against musl, not static — needs
#                  /lib/ld-musl-x86_64.so.1 AND musl's libgcc_s.so.1
#
# ROS 2 Humble is tied to 22.04, so the base cannot simply move forward. The
# remaining options are building it from source with a Rust toolchain, or doing
# without — and for the client that actually needs the link today, a tablet
# running ROS Mobile, Zenoh is not the path anyway: that speaks WebSocket, which
# is rosbridge above.
#
# Zenoh is for ROS 2 to ROS 2, laptop to vehicle. When that is needed, build it
# here rather than trusting another release archive.
rm -rf /var/lib/apt/lists/*

echo "tailscale  $(tailscale version 2>/dev/null | head -1)"
echo "rosbridge  installed"
