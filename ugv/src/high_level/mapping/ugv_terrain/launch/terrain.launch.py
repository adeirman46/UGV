"""The semantic elevation map.

    ros2 launch ugv_terrain terrain.launch.py
    ros2 launch ugv_terrain terrain.launch.py cloud_topic:=/livox/lidar   # driver in PointCloud2 mode
    ros2 launch ugv_terrain terrain.launch.py use_sim_time:=true          # on the simulator

Needs TF odom -> base_link (FAST-LIO2 via fastlio2.sh) and the URDF's
static frames (robot_state_publisher). Without the camera nodes it is a purely
geometric map — phase 2 of the plan.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_terrain"), "config", "terrain.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("cloud_topic", default_value="/cloud_registered_body"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="ugv_terrain", executable="terrain_map_node.py", name="terrain_map_node",
             output="screen", emulate_tty=True,
             parameters=[params, {"cloud_topic": LaunchConfiguration("cloud_topic"),
                                  "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"),
                                                                 value_type=bool)}]),
    ])
