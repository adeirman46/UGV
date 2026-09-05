"""Nodes 3, 6, 7 and 8: costmaps, planner, controller.

    ros2 launch ugv_navigation navigation.launch.py

Expects a TF tree already — `map -> odom -> base_link` from
`ugv_localization`, and `/livox/lidar` from the driver. Nav2 does not tell you
that clearly when they are missing: the lifecycle manager simply never reaches
`active`, and the costmaps stay empty.

    ros2 run tf2_tools view_frames        # what the tree actually looks like
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

#: Started in this order and managed as one. `autostart` walks them through
#: configure -> activate; if one fails to configure the manager stops there, and
#: the node it stopped at is the one to look at.
LIFECYCLE_NODES = [
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
    "waypoint_follower",
]


def generate_launch_description():
    share = get_package_share_directory("ugv_navigation")
    params = os.path.join(share, "config", "nav2.yaml")
    params_file = LaunchConfiguration("params_file")

    common = {"use_sim_time": False}

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=params),
        DeclareLaunchArgument("autostart", default_value="true"),

        Node(package="nav2_controller", executable="controller_server",
             name="controller_server", output="screen",
             parameters=[params_file, common],
             # The smoother is between the controller and the vehicle, so the
             # controller's raw output must NOT go straight to /cmd_vel.
             remappings=[("cmd_vel", "cmd_vel_nav")]),

        Node(package="nav2_planner", executable="planner_server",
             name="planner_server", output="screen",
             parameters=[params_file, common]),

        Node(package="nav2_behaviors", executable="behavior_server",
             name="behavior_server", output="screen",
             parameters=[params_file, common]),

        Node(package="nav2_bt_navigator", executable="bt_navigator",
             name="bt_navigator", output="screen",
             parameters=[params_file, common]),

        # The last thing before the motors. It bounds acceleration, which is what
        # stops a 3 m/s command arriving as a step and tearing the tracks.
        Node(package="nav2_velocity_smoother", executable="velocity_smoother",
             name="velocity_smoother", output="screen",
             parameters=[params_file, common],
             remappings=[("cmd_vel", "cmd_vel_nav"),
                         ("cmd_vel_smoothed", "cmd_vel")]),

        Node(package="nav2_waypoint_follower", executable="waypoint_follower",
             name="waypoint_follower", output="screen",
             parameters=[params_file, common]),

        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False,
                          "autostart": LaunchConfiguration("autostart"),
                          "node_names": LIFECYCLE_NODES}]),
    ])
