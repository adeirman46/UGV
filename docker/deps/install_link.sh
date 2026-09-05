#!/usr/bin/env bash
# Everything the satellite link needs, inside the image.
#
#   tailscale          the tunnel through Starlink's carrier-grade NAT
#   rosbridge_server   WebSocket, for a phone or tablet — the console, ROS
#                      Mobile and Foxglove all speak this and none speak DDS
#
# TAILSCALE RUNS IN THE CONTAINER, in kernel mode. It needs /dev/net/tun and
# NET_ADMIN, and because the container shares the host network namespace the
# tailscale0 interface it creates IS the host's. The binary and the state live
# here; nothing is installed on the machine.
#
# There is no DDS-to-DDS bridge here. Nothing on this path needs one — a tablet
# has no DDS stack — and the one the architecture originally called for cannot
# be installed on Ubuntu 22.04 at all. docs/network.md records why, and what
# joining a second ROS 2 machine would actually take.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set}"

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

rm -rf /var/lib/apt/lists/*

echo "tailscale  $(tailscale version 2>/dev/null | head -1)"
echo "rosbridge  installed"
