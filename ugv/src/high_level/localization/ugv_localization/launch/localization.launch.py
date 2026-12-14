"""Node 1 and Node 2: odometry, and where that odometry is on the earth.

    ros2 launch ugv_localization localization.launch.py                 odom from the V6X (dead reckoning)
    ros2 launch ugv_localization localization.launch.py fastlio:=true   odom from FAST-LIO2 (as before 2026-12-13)

Two estimators, one tree:

    map ──► odom ──► base_link
     ▲        ▲
     │        └── odom_node: the V6X's speed along its compass heading, 50 Hz (default since
     │            2026-12-13: FAST-LIO2 diverged when the LiDAR's scans came empty, "dont use fast lio2");
     │            or FAST-LIO2 with fastlio:=true
     └── robot_localization, from the GNSS fix and the filter's heading

EXACTLY ONE PUBLISHER PER EDGE. Two is a TF conflict, and in rviz it presents as
a vehicle vibrating in place rather than as a configuration error — which is why
`navsat_transform` here has `broadcast_utm_transform: false`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("ugv_localization")
    ekf_params = os.path.join(share, "config", "ekf.yaml")
    lio_params = os.path.join(share, "config", "fastlio_mid360.yaml")

    use_fastlio = LaunchConfiguration("fastlio")
    use_gnss = LaunchConfiguration("gnss")

    return LaunchDescription([
        DeclareLaunchArgument(
            "fastlio", default_value="false",
            description="odom from FAST-LIO2 (true) or from the V6X's speed and heading (false, the default)"),
        DeclareLaunchArgument(
            "gnss", default_value="true",
            description="anchor to the earth; false to run odom-only indoors"),

        # ── Node 1 ────────────────────────────────────────────────────────
        GroupAction(condition=IfCondition(use_fastlio), actions=[
            Node(
                package="fast_lio",
                executable="fastlio_mapping",
                name="fast_lio",
                output="screen",
                parameters=[lio_params, {"use_sim_time": False}],
                # NO remap. It sent /Odometry to /odom, while ekf.yaml listens
                # on /Odometry — which its own comment says is the one name that
                # works — so the EKF started and published nothing.
            ),
        ]),

        GroupAction(condition=UnlessCondition(use_fastlio), actions=[
            Node(
                package="ugv_localization",
                executable="odom_node.py",
                name="odom_node",
                output="screen",
            ),
        ]),

        # ── Node 2 ────────────────────────────────────────────────────────
        # ekf.yaml's odom0 is /odometry/local (odom_node); under FAST-LIO2 that name is /Odometry.
        GroupAction(condition=UnlessCondition(use_fastlio), actions=[
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_map",
                output="screen",
                parameters=[ekf_params],
                remappings=[("odometry/filtered", "/odometry/filtered")],
            ),
        ]),
        GroupAction(condition=IfCondition(use_fastlio), actions=[
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_map",
                output="screen",
                parameters=[ekf_params],
                remappings=[("odometry/filtered", "/odometry/filtered"), ("/odometry/local", "/Odometry")],
            ),
        ]),

        GroupAction(condition=IfCondition(use_gnss), actions=[
            Node(
                package="robot_localization",
                executable="navsat_transform_node",
                name="navsat_transform",
                output="screen",
                parameters=[ekf_params],
                remappings=[
                    ("imu", "/ugv/imu/data"),
                    ("gps/fix", "/ugv/gnss/fix"),
                    ("odometry/filtered", "/odometry/filtered"),
                    ("odometry/gps", "/odometry/gps"),
                ],
            ),
        ]),
    ])
