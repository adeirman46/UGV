"""Missions: the operator's points -> a route -> Nav2.

    ros2 launch ugv_mission mission.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_mission"), "config", "mission.yaml")
    return LaunchDescription([
        Node(package="ugv_mission", executable="mission_node.py", name="mission_node", output="screen",
             parameters=[params]),
        # Vision navigation: SAM's road mask -> /ugv/vision/path, which the mission follows (follow_source).
        Node(package="ugv_mission", executable="vision_path_node.py", name="vision_path_node", output="screen",
             parameters=[params]),
    ])
