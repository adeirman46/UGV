"""The UGV's dashboard (RS485) on /ugv/vehicle/status.

    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py
    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py port:=/dev/ttyUSB1 log_dir:=/workspace/scripts/high_level_control/RE_Speed_and_Battery/logs
    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py replay:=<an RE.py log> replay_rate:=2

An argument overrides config/vehicle_bus.yaml only when given.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_ARGS = (
    ("port", "the USB485 adapter (default: the only /dev/ttyUSB*)"),
    ("log_dir", "write live_<time>.log / .csv here, as stream.sh does"),
    ("replay", "an RE.py log to play instead of the adapter"),
    ("replay_rate", "replay speed, 1 = as recorded"),
)


def _node(context):
    params = os.path.join(get_package_share_directory("ugv_vehicle_bus"), "config", "vehicle_bus.yaml")
    overrides = {}
    for name, _ in _ARGS:
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = float(value) if name == "replay_rate" else value
    return [Node(package="ugv_vehicle_bus", executable="vehicle_bus_node.py", name="vehicle_bus_node",
                 output="screen", emulate_tty=True, parameters=[params, overrides])]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value="", description=d) for n, d in _ARGS]
        + [OpaqueFunction(function=_node)])
