"""Nodes 4 and 5: the camera's opinion of what is drivable.

    ros2 launch ugv_segmentation segmentation.launch.py engine:=segformer_b0.engine

Node 4 turns each frame into a mask: traversable or not.
Node 5 projects that mask onto the ground and publishes it as a point cloud,
which `ugv_navigation`'s `camera_layer` reads.

A POINT CLOUD, not an OccupancyGrid, because Nav2's ObstacleLayer consumes
clouds and would need a separate plugin for a grid. The cloud carries only the
cells the camera calls lethal.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("ugv_segmentation")
    params = os.path.join(share, "config", "segmentation.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("engine", default_value="",
                              description="a .engine, or a .onnx to compile once"),
        DeclareLaunchArgument("overlay", default_value="false",
                              description="publish a colour overlay to look at"),
        # WHICH camera. One engine instance processes one stream: 150-class
        # inference is not free, and spreading it over four cameras would divide
        # the rate by four for three views nobody drives from. Point it at the
        # one that matters, or run a second instance in its own namespace.
        DeclareLaunchArgument("image_topic",
                              default_value="/ugv/cam/front/image_raw",
                              description="the camera the model looks at"),

        Node(package="ugv_segmentation", executable="segmentation_node.py",
             name="segmentation_node", output="screen", emulate_tty=True,
             parameters=[params, {
                 "engine_path": LaunchConfiguration("engine"),
                 # The node calls it input_topic; the launch argument is
                 # image_topic because that is what it is from outside.
                 "input_topic": LaunchConfiguration("image_topic"),
                 "publish_overlay": LaunchConfiguration("overlay"),
             }]),

        Node(package="ugv_segmentation", executable="ground_projection_node.py",
             name="ground_projection_node", output="screen", emulate_tty=True,
             parameters=[params]),
    ])
