"""Android GCS -> Teensy + CUAV V6X.

    ros2 launch ugv_gcs_bridge gcs_bridge.launch.py
    ros2 launch ugv_gcs_bridge gcs_bridge.launch.py log_channels:=true

Run ugv_fcu too (fcu.launch.py): it owns the V6X's serial port, so it is the
one that turns /ugv/fcu/manual_control into MAVLink MANUAL_CONTROL.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_gcs_bridge"), "config", "gcs_bridge.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("log_channels", default_value="false"),
        Node(package="ugv_gcs_bridge", executable="gcs_bridge_node.py", name="gcs_bridge_node",
             output="screen", emulate_tty=True,
             parameters=[params, {"log_channels": ParameterValue(
                 LaunchConfiguration("log_channels"), value_type=bool)}]),
    ])
