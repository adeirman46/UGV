"""Livox MID-360: the vendor driver plus the health node.

    ros2 launch ugv_lidar lidar.launch.py
    ros2 launch ugv_lidar lidar.launch.py rviz:=false        # on a vehicle
    ros2 launch ugv_lidar lidar.launch.py driver:=false      # health node only,
                                                             # e.g. against a bag

If livox_ros_driver2 is not installed this refuses to start and says how to get
it, rather than launching a health node that will report "no point cloud at all"
and send you looking at the sensor.
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


DRIVER_MISSING = """
livox_ros_driver2 is not in this workspace.

It is vendored rather than reimplemented: it speaks Livox's UDP protocol, and a
second implementation of that would be a second thing to keep correct for no
gain. Two commands:

    cd ugv/src/high_level/sensing
    git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git
    cmake -S Livox-SDK2 -B Livox-SDK2/build && sudo cmake --build Livox-SDK2/build --target install
    git clone --depth 1 -b humble https://github.com/Livox-SDK/livox_ros_driver2.git

then rebuild:  ./scripts/ugv.sh build

Check the network first — it is the more common fault:
    ./scripts/run/module/lidar.sh --check
"""


def _setup(context, *args, **kwargs):
    share = get_package_share_directory('ugv_lidar')
    params = os.path.join(share, 'config', 'lidar.yaml')
    livox_config = os.path.join(share, 'config', 'MID360_config.json')

    want_driver = LaunchConfiguration('driver').perform(context) == 'true'
    nodes = []

    if want_driver:
        try:
            get_package_share_directory('livox_ros_driver2')
        except PackageNotFoundError:
            raise RuntimeError(DRIVER_MISSING)

        nodes.append(Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_lidar_publisher',
            output='screen',
            parameters=[params, {
                'user_config_path': livox_config,
                # 0 = sensor_msgs/PointCloud2, 1 = livox_ros_driver2/CustomMsg.
                # FAST-LIO2 with lidar_type 1 accepts ONLY CustomMsg; given a
                # PointCloud2 topic it subscribes, says nothing, and emits no
                # odometry. ./scripts/run/module/lidar.sh --for-lio sets this to 1.
                'xfer_format': ParameterValue(
                    LaunchConfiguration('xfer_format'), value_type=int),
                # How the sensor's fixed ~200 000 points/s are cut into
                # messages. 10 Hz is ~20 000 a message; 5 Hz is ~40 000 and
                # twice the latency. It does not change how much the sensor
                # sees. ./scripts/run/module/lidar.sh --hz N sets this.
                'publish_freq': ParameterValue(
                    LaunchConfiguration('publish_freq'), value_type=float),
            }],
            # The driver's own topic names are fine; they are remapped here only
            # so that everything this vehicle publishes is reachable by a name
            # that does not depend on which driver produced it.
            remappings=[
                ('/livox/lidar', '/livox/lidar'),
                ('/livox/imu', '/livox/imu'),
            ],
        ))

    nodes.append(Node(
        package='ugv_lidar',
        executable='lidar_health_node',
        name='ugv_lidar_health',
        output='screen',
        parameters=[params],
        remappings=[('points', '/livox/lidar'), ('imu', '/livox/imu')],
    ))

    nodes.append(Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(share, 'config', 'lidar.rviz')],
    ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true',
                              description='Start the Livox driver. false to run '
                                          'the health node against a bag.'),
        DeclareLaunchArgument(
            'publish_freq', default_value='10.0',
            description='Messages per second. The point budget is fixed by the '
                        'sensor; this only changes how it is packaged.'),
        DeclareLaunchArgument(
            'xfer_format', default_value='0',
            description='0 = PointCloud2 (rviz, Nav2). 1 = Livox CustomMsg, '
                        'which is the only format FAST-LIO2 accepts.'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open rviz2. Set false on a vehicle — '
                                          'the Jetson image is headless.'),
        OpaqueFunction(function=_setup),
    ])
