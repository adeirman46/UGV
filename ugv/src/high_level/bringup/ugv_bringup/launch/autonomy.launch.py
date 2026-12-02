"""The whole vehicle.

    ros2 launch ugv_bringup autonomy.launch.py
    ros2 launch ugv_bringup autonomy.launch.py semantics:=false      # LiDAR geometry only
    ros2 launch ugv_bringup autonomy.launch.py use_vlm:=false        # SAM 3.1, fixed labels

The plan's stages A-E, in the order they depend on each other — camera ->
VLM -> SAM 3.1 -> semantic elevation map -> Nav2 Smac + MPPI:

     A  FAST-LIO2              LiDAR + its own IMU   ->  odom -> base_link
     A  robot_localization     + GPS from the V6X    ->  map -> odom
     B  VLM (Cosmos-Reason2)   camera -> terrain labels + risk table, 0.5-2 Hz
     C  SAM 3.1                those labels -> per-pixel risk -> /ugv/semantics/risk
     D  elevation_mapping_cupy LiDAR elevation + that risk -> /ugv/terrain/costmap
     E  Nav2 Smac + MPPI       a path a skid-steer can drive; v and omega

The VLM SERVER is not in here: it is the `vlm` compose service
(./scripts/run/module/vlm.sh). Without it SAM 3.1 segments the fixed labels.

Every stage can be run alone — see `scripts/run/`. That is not a convenience:
bringing them up one at a time is how a fault gets one suspect instead of all.

EVERY ARGUMENT DEFAULTS TO TRUE EXCEPT THE ONES THAT NEED HARDWARE YOU MAY NOT
HAVE. A launch that half-starts and reports success is worse than one that
refuses, so each stage says on /diagnostics whether it is actually working.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, launch_file, condition=None, arguments=None):
    src = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), "launch", launch_file))
    inc = IncludeLaunchDescription(src, launch_arguments=(arguments or {}).items())
    return GroupAction(condition=condition, actions=[inc]) if condition else inc


def generate_launch_description():
    args = [
        DeclareLaunchArgument("lidar", default_value="true"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("localization", default_value="true"),
        DeclareLaunchArgument("semantics", default_value="true",
                              description="VLM + SAM 3.1 risk, and the terrain map"),
        DeclareLaunchArgument("use_vlm", default_value="true",
                              description="false = SAM 3.1 with the fixed labels only"),
        DeclareLaunchArgument("navigation", default_value="true"),
        DeclareLaunchArgument("terrain", default_value="true",
                              description="the semantic elevation map Nav2 reads"),
        DeclareLaunchArgument("can", default_value="false",
                              description="chassis CAN telemetry; needs can0 up"),
        DeclareLaunchArgument("camera_device", default_value="0"),
        DeclareLaunchArgument("use_meshes", default_value="false",
                              description="draw the tessellated CAD in rviz"),
    ]

    return LaunchDescription(args + [
        # The transform tree FIRST. Everything below resolves frames against it,
        # and a node that starts before it exists spends its first seconds
        # logging transform failures that are not the real problem.
        #
        # The URDF lives in ugv_description, not here: one file describes where
        # things are bolted, and a second copy is a second thing to update when
        # a sensor moves.
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(
                Command(["xacro ", os.path.join(
                    get_package_share_directory("ugv_description"),
                    "urdf", "ugv.urdf.xacro"),
                    " use_meshes:=", LaunchConfiguration("use_meshes")]),
                value_type=str)}],
        ),

        _include("ugv_lidar", "lidar.launch.py",
                 IfCondition(LaunchConfiguration("lidar")),
                 {"rviz": "false"}),

        # names: front, the topic the semantic nodes read.
        _include("ugv_camera", "cameras.launch.py",
                 IfCondition(LaunchConfiguration("camera")),
                 {"devices": LaunchConfiguration("camera_device"), "names": "front",
                  "width": "640", "height": "360"}),

        _include("ugv_localization", "localization.launch.py",
                 IfCondition(LaunchConfiguration("localization"))),

        _include("ugv_semantics", "semantics.launch.py",
                 IfCondition(LaunchConfiguration("semantics")),
                 {"use_vlm": LaunchConfiguration("use_vlm")}),

        # The terrain map reads FAST-LIO2's deskewed scan, which localization
        # brings up; geometry alone still works with semantics:=false, because
        # it is the risk image, not the map, that the flag turns off.
        _include("ugv_terrain", "terrain.launch.py",
                 IfCondition(LaunchConfiguration("terrain"))),

        _include("ugv_navigation", "navigation.launch.py",
                 IfCondition(LaunchConfiguration("navigation"))),

        _include("ugv_can_driver", "can.launch.py",
                 IfCondition(LaunchConfiguration("can"))),
    ])
