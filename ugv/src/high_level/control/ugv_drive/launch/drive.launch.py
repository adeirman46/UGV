"""The operator console and Nav2 -> the drive Teensy.

    ros2 launch ugv_drive drive.launch.py
    ros2 launch ugv_drive drive.launch.py calibration_file:=/workspace/ugv/src/high_level/control/ugv_drive/config/calibration.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_drive"), "config", "drive.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("calibration_file", default_value=""),
        DeclareLaunchArgument("port", default_value="auto"),
        Node(package="ugv_drive", executable="drive_node.py", name="drive_node", output="screen",
             parameters=[params, {"calibration_file": LaunchConfiguration("calibration_file"),
                                  "port": LaunchConfiguration("port")}]),
    ])
