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
        ugv_mission            the operator's GPS points -> OSM / off-road route -> Nav2 sub-goals
        ugv_drive              /cmd_vel (AUTO) or the console joystick (MANUAL) -> the drive Teensy
        ugv_vehicle_bus        the UGV's RS485 dashboard (RE.py) -> /ugv/vehicle/status
        ipcams                 driver / rear IP cameras -> /ugv/cam/<name>/image_raw/compressed
        rosbridge              ws://<dgx>:9090 for the operator console (ugv/tools/gcs)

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
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, launch_file, condition=None, arguments=None):
    src = AnyLaunchDescriptionSource(          # .py and .xml (rosbridge's) alike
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
        DeclareLaunchArgument("drive", default_value="true",
                              description="ugv_drive: the Teensy (RE_UGV_UART/combined firmware) on USB"),
        DeclareLaunchArgument("mission", default_value="true",
                              description="ugv_mission: GPS missions, OSM roads, off-road"),
        DeclareLaunchArgument("rosbridge", default_value="true",
                              description="WebSocket 9090 for the operator console"),
        DeclareLaunchArgument("vehicle_bus", default_value="true",
                              description="the UGV's own dashboard over RS485 (RE.py): "
                                          "speed, gear, battery for the console"),
        DeclareLaunchArgument("vehicle_bus_port", default_value="",
                              description="its USB485 adapter (empty: the only /dev/ttyUSB*)"),
        DeclareLaunchArgument("ipcams", default_value="true",
                              description="the driver / rear IP cameras, as JPEG for the console"),
        DeclareLaunchArgument("calibration_file", default_value="",
                              description="ugv_drive's measured calibration (empty: the package's)"),
        DeclareLaunchArgument("camera_device", default_value="0"),
        DeclareLaunchArgument("use_meshes", default_value="false",
                              description="draw the tessellated CAD in rviz"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="open rviz2 on everything (autonomy.sh does, with a display)"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(
            get_package_share_directory("ugv_bringup"), "config", "autonomy.rviz")),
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

        # xfer_format 1 (Livox CustomMsg): FAST-LIO2 (lidar_type 1) reads ONLY that. With the driver's default
        # PointCloud2 it subscribes, says nothing and never publishes /Odometry: no odom frame, and the EKF,
        # navsat_transform, the terrain map and rviz all fail on it (2026-12-10).
        _include("ugv_lidar", "lidar.launch.py",
                 IfCondition(LaunchConfiguration("lidar")),
                 {"rviz": "false", "xfer_format": "1"}),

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

        _include("ugv_mission", "mission.launch.py",
                 IfCondition(LaunchConfiguration("mission"))),

        # The only node that talks to the tracks. The remote can always take
        # the drive back from it, and it never takes it back by itself.
        _include("ugv_drive", "drive.launch.py",
                 IfCondition(LaunchConfiguration("drive")),
                 {"calibration_file": LaunchConfiguration("calibration_file")}),

        # What the UGV's own dashboard shows (speed, gear, battery), read off
        # its RS485 display bus. Read-only: it never sends a byte to the bus.
        _include("ugv_vehicle_bus", "vehicle_bus.launch.py",
                 IfCondition(LaunchConfiguration("vehicle_bus")),
                 {"port": LaunchConfiguration("vehicle_bus_port")}),

        # The IP cameras, decoded here and sent on as JPEG: the console cannot
        # play their H.264. Each one opens only while someone is watching it.
        _include("ugv_camera", "ipcams.launch.py",
                 IfCondition(LaunchConfiguration("ipcams"))),

        _include("rosbridge_server", "rosbridge_websocket_launch.xml",
                 IfCondition(LaunchConfiguration("rosbridge"))),

        # Everything in one window: the scan, the terrain coloured by the camera's risk, the SAM overlay and the
        # camera, Nav2's plan and sub-goal, GPS and the fused odometry, the frames (config/autonomy.rviz).
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", LaunchConfiguration("rviz_config")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
