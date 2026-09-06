#!/usr/bin/env bash
# Build the micro-ROS agent into /opt/microros_ws.
#
# The agent is the HOST half of micro-ROS: it speaks XRCE-DDS over a serial port
# or UDP to a microcontroller, and bridges it onto the normal ROS 2 graph. It is
# built from source because micro-ROS publishes no binary for every distro/arch
# pair we target, and because building it here means the Jetson and the Spark get
# the same agent rather than whichever one happened to be packaged.
#
# ── The vehicle runs BOTH links, on two wires ────────────────────────────────
#
#   USART2  /dev/ttyACM0   $UGV... ASCII        needs nothing
#   UART4   /dev/ttyUSB0   micro-ROS XRCE-DDS   needs this agent
#
# The ASCII protocol is not a stepping stone to this one; they coexist. micro-ROS
# is the integration — real topics, real types, real services. The ASCII line is
# what you debug the integration with, because `cat /dev/ttyACM0` works on a
# vehicle in a field with no agent, no discovery and no ROS built at all.
#
# Flash the micro-ROS firmware with:
#     ./scripts/ugv.sh flash sensor_hub_uros
#
# Then start the agent — or just use ./scripts/run/module/uros.sh, which checks the port
# and the firmware first:
#     ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
#
# See docs/microros.md and modules/ugv_uros/README.md.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set}"
WS=/opt/microros_ws

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

mkdir -p "${WS}/src"
cd "${WS}"

git clone --depth 1 -b "${ROS_DISTRO}" \
  https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup

apt-get update
rosdep update --rosdistro "${ROS_DISTRO}" || true
rosdep install --from-paths src --ignore-src -y --rosdistro "${ROS_DISTRO}" || true

colcon build --packages-select micro_ros_setup

set +u
source install/local_setup.bash
set -u

ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh

# The build tree is a gigabyte of object files that nothing needs again.
rm -rf "${WS}/build" "${WS}/log" /var/lib/apt/lists/*
echo "micro-ROS agent built into ${WS}"
