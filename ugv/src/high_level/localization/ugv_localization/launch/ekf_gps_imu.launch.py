"""GNSS + IMU fusion. No LiDAR, no wheel odometry.

    ros2 launch ugv_localization ekf_gps_imu.launch.py

Two nodes:

    ekf_gps_imu        fuses /odometry/gps and /ugv/imu/data -> /odometry/filtered
    navsat_transform   turns /ugv/gnss/fix into /odometry/gps, and the fused
                       estimate back into /gps/filtered for the map

The order matters and is circular on purpose: navsat_transform needs the filter
output to know which way the vehicle is facing, and the filter needs
navsat_transform's metres to know where it is. robot_localization is built for
that; both start together and settle within a few fixes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("ugv_localization")
    params = os.path.join(share, "config", "ekf_gps_imu.yaml")

    return LaunchDescription([
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_gps_imu",
            output="screen",
            parameters=[params],
            remappings=[("odometry/filtered", "/odometry/filtered")],
        ),
        Node(
            package="robot_localization",
            executable="navsat_transform_node",
            name="navsat_transform",
            output="screen",
            parameters=[params],
            remappings=[
                ("imu", "/ugv/imu/data"),
                ("gps/fix", "/ugv/gnss/fix"),
                ("odometry/filtered", "/odometry/filtered"),
                ("odometry/gps", "/odometry/gps"),
                ("gps/filtered", "/gps/filtered"),
            ],
        ),
    ])
