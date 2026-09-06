#!/usr/bin/env bash
# Gazebo, for developing autonomy without a vehicle.
#
# IGNITION FORTRESS, not Harmonic and not Gazebo Classic. Humble's ros_gz is
# built against Fortress in the ROS apt repository; pairing it with anything
# else means building ros_gz from source against a different gz-transport, and
# the symptom of getting that wrong is a bridge that starts, reports nothing,
# and passes no messages.
#
# DEVELOPMENT IMAGE ONLY. The Jetson and the DGX carry a vehicle, not a
# simulation of one, and this is roughly 1.5 GB of renderer they would never
# open. docker-compose builds it for `dev` and passes WITH_SIM=0 elsewhere.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set}"

apt-get update
apt-get install -y --no-install-recommends \
    "ros-${ROS_DISTRO}-ros-gz" \
    "ros-${ROS_DISTRO}-ros-gz-sim" \
    "ros-${ROS_DISTRO}-ros-gz-bridge" \
    "ros-${ROS_DISTRO}-ros-gz-image" \
    "ros-${ROS_DISTRO}-gz-ros2-control" \
    "ros-${ROS_DISTRO}-ros2-control" \
    "ros-${ROS_DISTRO}-ros2-controllers" \
    "ros-${ROS_DISTRO}-xacro"

# The terrain generator's only dependencies. Pillow writes the heightmap PNG
# that Gazebo reads; noise is not used — the fractal sum is thirty lines and one
# fewer wheel to fail on a platform.
pip3 install --no-cache-dir --break-system-packages pillow 2>/dev/null \
  || pip3 install --no-cache-dir pillow

rm -rf /var/lib/apt/lists/*

echo "gz          $(gz sim --versions 2>/dev/null | head -1 || echo '?')"
echo "ros_gz      installed"
