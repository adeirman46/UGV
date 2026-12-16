"""The CUAV V6X as ROS 2 sensors.

    ros2 launch ugv_fcu fcu.launch.py                              # Ethernet: eth:10.41.10.2:14540
    ros2 launch ugv_fcu fcu.launch.py url:=/dev/ttyACM0            # USB
    ros2 launch ugv_fcu fcu.launch.py url:=udpin:0.0.0.0:14540 gcs_url:=none

An argument overrides config/fcu.yaml only when given; `none` blanks a string
(gcs_url:=none turns the QGroundControl relay off).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_ARGS = (
    ("url", "eth:<V6X IP>:<port> (Ethernet), a serial device, or a pymavlink URL such as udpin:0.0.0.0:14540"),
    ("gcs_url", "QGroundControl relay, e.g. udpout:127.0.0.1:14550; none = off"),
)


def _node(context):
    params = os.path.join(get_package_share_directory("ugv_fcu"), "config", "fcu.yaml")
    overrides = {}
    for name, _ in _ARGS:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = "" if value == "none" else value
    return [Node(package="ugv_fcu", executable="fcu_node.py", name="fcu_node",
                 output="screen", emulate_tty=True, parameters=[params, overrides])]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value="", description=d) for n, d in _ARGS]
        + [OpaqueFunction(function=_node)])
