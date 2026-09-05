#!/usr/bin/env bash
# Install the packages listed in a deps/*.txt file for the current ROS_DISTRO.
#
#   install_ros_deps.sh ros_base.txt [ros_full.txt ...]
#
# Exists so the package list is data rather than a Dockerfile RUN line repeated
# three times with three sets of typos.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set}"

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
pkgs=()

for list in "$@"; do
  [ -f "${here}/${list}" ] || { echo "no such list: ${list}" >&2; exit 1; }
  while IFS= read -r line; do
    line="${line%%#*}"
    line="$(echo "$line" | xargs || true)"
    [ -z "$line" ] && continue
    pkgs+=("ros-${ROS_DISTRO}-${line}")
  done < "${here}/${list}"
done

echo "installing ${#pkgs[@]} packages for ROS 2 ${ROS_DISTRO}"
apt-get update
# --no-install-recommends keeps the image to what was asked for. Without it,
# rviz2 alone pulls in a desktop's worth of suggestions.
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${pkgs[@]}"
rm -rf /var/lib/apt/lists/*
