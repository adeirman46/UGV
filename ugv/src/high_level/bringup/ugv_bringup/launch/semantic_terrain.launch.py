"""The VLM-guided terrain stack: sensors -> localisation -> semantics -> one costmap.

    ros2 launch ugv_bringup semantic_terrain.launch.py
    ros2 launch ugv_bringup semantic_terrain.launch.py use_vlm:=false      # SAM 3.1, fixed prompts
    ros2 launch ugv_bringup semantic_terrain.launch.py semantics:=false    # geometry only

Normally started by ./scripts/run/system/semantic_terrain.sh, which first brings
up FAST-LIO2 through fastlio2.sh. That order matters: FAST-LIO2 needs the LiDAR
driver in CustomMsg mode, and odom -> camera_init -> body -> base_link comes from
the static TF bridge fastlio2.sh starts. So `lidar` and `localization` default to
OFF here, and the terrain map reads FAST-LIO2's motion-compensated
/cloud_registered_body.

    0  robot_state_publisher   the URDF: every sensor's extrinsics
    1  ugv_fcu                 CUAV V6X -> /ugv/imu/data, /ugv/gnss/fix
    2  ugv_lidar               MID-360 -> /livox/lidar
    3  ugv_camera              IMX900 -> /ugv/cam/front/image_raw
    4  ugv_localization        FAST-LIO2 + robot_localization -> map -> odom -> base_link
    5  ugv_semantics           VLM table (slow) + SAM 3.1 risk image (fast)
    6  ugv_terrain             elevation + slope/step/roughness + risk -> /ugv/terrain/costmap
    7  ugv_gcs_bridge          Android GCS -> Teensy (what the Pi did)

The VLM SERVER is not in here: it is the `vlm` compose service
(./scripts/run/module/vlm.sh). Without it vlm_node publishes nothing and
risk_segmentation_node keeps segmenting the fixed label set — slower to learn
the scene, never blind.

Bring the stages up one at a time first (scripts/run/module/*), then all of it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, launch_file, flag, arguments=None):
    src = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), "launch", launch_file))
    return GroupAction(condition=IfCondition(LaunchConfiguration(flag)),
                       actions=[IncludeLaunchDescription(
                           src, launch_arguments=(arguments or {}).items())])


def generate_launch_description():
    flags = [
        ("description", "true", "robot_state_publisher with the URDF"),
        ("fcu", "true", "CUAV V6X IMU + GNSS"),
        ("lidar", "false", "MID-360 driver in PointCloud2 mode (NOT for FAST-LIO2)"),
        ("camera", "true", "front camera"),
        ("localization", "false", "ugv_localization (FAST-LIO2 + robot_localization)"),
        ("semantics", "true", "VLM + SAM 3.1"),
        ("terrain", "true", "the semantic elevation map"),
        ("use_vlm", "true", "false = SAM 3.1 with the fixed labels only"),
        # ON: the DGX is the only thing that talks to the Teensy now. It sends
        # "stop" at 20 Hz while no operator is connected, which is the point.
        ("gcs", "true", "the Android GCS bridge to the Teensy"),
        # An index or a path. semantic_terrain.sh passes the camera's
        # /dev/v4l/by-id name: a UVC camera that drops off USB comes back as
        # another /dev/videoN, and only the by-id link follows it.
        ("camera_device", "0", "front camera: /dev/video index or /dev/v4l/by-id path"),
        ("cloud_topic", "/cloud_registered_body", "the terrain map's point cloud"),
        ("rviz", "false", "open config/semantic_terrain.rviz"),
    ]
    args = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in flags]
    urdf = os.path.join(get_package_share_directory("ugv_description"), "urdf", "ugv.urdf.xacro")
    rviz_config = os.path.join(get_package_share_directory("ugv_bringup"), "config",
                               "semantic_terrain.rviz")

    return LaunchDescription(args + [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="robot_state_publisher", output="screen",
             condition=IfCondition(LaunchConfiguration("description")),
             parameters=[{"robot_description": ParameterValue(
                 Command(["xacro ", urdf]), value_type=str)}]),
        _include("ugv_fcu", "fcu.launch.py", "fcu"),
        _include("ugv_lidar", "lidar.launch.py", "lidar", {"rviz": "false", "xfer_format": "1"}),  # FAST-LIO2: CustomMsg
        # names: front. Without it the capture node is named by its index
        # (/ugv/cam/index_0/image_raw), and the semantic nodes, which read
        # /ugv/cam/front/image_raw, wait for frames that never come.
        _include("ugv_camera", "cameras.launch.py", "camera",
                 {"devices": LaunchConfiguration("camera_device"), "names": "front",
                  "width": "640", "height": "360"}),
        _include("ugv_localization", "localization.launch.py", "localization"),
        _include("ugv_semantics", "semantics.launch.py", "semantics",
                 {"use_vlm": LaunchConfiguration("use_vlm")}),
        _include("ugv_terrain", "terrain.launch.py", "terrain",
                 {"cloud_topic": LaunchConfiguration("cloud_topic")}),
        _include("ugv_gcs_bridge", "gcs_bridge.launch.py", "gcs"),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", rviz_config],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
