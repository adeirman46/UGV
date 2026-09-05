"""The chassis CAN bus on the graph. Receive only."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_can_driver"),
                          "config", "can.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("interface", default_value="can0"),
        Node(package="ugv_can_driver", executable="can_telemetry_node.py",
             name="can_telemetry_node", output="screen", emulate_tty=True,
             parameters=[params, {"interface": LaunchConfiguration("interface")}]),
    ])
