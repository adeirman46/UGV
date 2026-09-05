"""The vehicle in rviz, with nothing else running.

    ros2 launch ugv_description display.launch.py
    ros2 launch ugv_description display.launch.py use_meshes:=true

What it is for: checking the URDF before anything depends on it. If the sensors
are in the wrong place here, every obstacle they report will be in the wrong
place too — consistently, and with nothing reporting a fault.

Look at:
  * the tracks' separation against the real vehicle
  * the camera's height and its downward tilt
  * that `base_footprint` sits ON the ground, not inside the hull
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("ugv_description")
    xacro_file = os.path.join(share, "urdf", "ugv.urdf.xacro")
    rviz_cfg = os.path.join(share, "launch", "display.rviz")

    # ParameterValue(..., value_type=str) is not optional. Without it the
    # expanded XML is parsed as YAML, and a URDF that happens to contain a colon
    # becomes a dict — robot_state_publisher then reports a type error that says
    # nothing about xacro.
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " use_meshes:=",
                 LaunchConfiguration("use_meshes")]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("use_meshes", default_value="false",
                              description="draw the tessellated CAD instead of boxes"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen",
             parameters=[{"robot_description": robot_description}]),

        # NO joint_state_publisher. Every joint in this URDF is FIXED, and
        # robot_state_publisher puts fixed joints straight onto /tf_static
        # without needing any joint states at all.
        #
        # It was here on the assumption that rviz waits for /joint_states before
        # drawing. It does not — and the package is not installed everywhere, so
        # the whole launch died with "package 'joint_state_publisher' not found"
        # for a node that had nothing to do.

        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", rviz_cfg]),
    ])
