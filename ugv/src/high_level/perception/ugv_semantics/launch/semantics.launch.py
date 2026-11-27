"""The semantic loop: the VLM and SAM 3.1.

    ros2 launch ugv_semantics semantics.launch.py
    ros2 launch ugv_semantics semantics.launch.py use_vlm:=false      # phase 3: fixed prompts
    ros2 launch ugv_semantics semantics.launch.py backend:=transformers  # no vLLM server

The VLM SERVER is not started here: it is the `vlm` compose service, a separate
container (scripts/run/module/vlm.sh). A ROS launch that also owned a 16 GB
model would make every restart of a node a two-minute model load.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_semantics"), "config", "semantics.yaml")
    image = LaunchConfiguration("image_topic")
    use_vlm = LaunchConfiguration("use_vlm")
    return LaunchDescription([
        # The JPEG: see image_topic in config/semantics.yaml.
        DeclareLaunchArgument("image_topic", default_value="/ugv/cam/front/image_raw/compressed"),
        DeclareLaunchArgument("use_vlm", default_value="true",
                              description="false = SAM 3.1 with the fixed label set only"),
        DeclareLaunchArgument("backend", default_value="openai",
                              description="openai (vLLM server) | transformers (in-process)"),

        Node(package="ugv_semantics", executable="vlm_node.py", name="vlm_node",
             output="screen", emulate_tty=True, condition=IfCondition(use_vlm),
             parameters=[params, {"image_topic": image,
                                  "backend": LaunchConfiguration("backend")}]),

        Node(package="ugv_semantics", executable="risk_segmentation_node.py",
             name="risk_segmentation_node", output="screen", emulate_tty=True,
             parameters=[params, {"image_topic": image,
                                  "use_vlm": ParameterValue(use_vlm, value_type=bool)}]),
    ])
