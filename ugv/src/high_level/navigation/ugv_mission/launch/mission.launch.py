"""Missions: the operator's points -> a route -> Nav2.

    ros2 launch ugv_mission mission.launch.py
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("ugv_mission"), "config", "mission.yaml")
    nodes = [
        # Died (a bug): started again in 2 s, idle, the mission cleared. The console's GPS, position and AUTONOMOUS all
        # come through it; on 2026-12-22 it died and they were gone until the next restart of the stack.
        Node(package="ugv_mission", executable="mission_node.py", name="mission_node", output="screen",
             parameters=[params], respawn=True, respawn_delay=2.0),
        # Vision navigation: SAM's road mask -> /ugv/vision/path, which the mission follows (follow_source).
        Node(package="ugv_mission", executable="vision_path_node.py", name="vision_path_node", output="screen",
             parameters=[params]),
    ]
    # Every override of AUTO from the console, kept to learn from (outputs/overrides/LOG.md). Added 2026-12-15: an
    # install built before that has no such executable, and a missing one would stop the whole launch, so it is
    # started only once built (./scripts/ugv.sh build ugv_mission).
    recorder = os.path.join(get_package_prefix("ugv_mission"), "lib", "ugv_mission", "override_recorder_node.py")
    if os.path.exists(recorder):
        nodes.append(Node(package="ugv_mission", executable="override_recorder_node.py", name="override_recorder_node",
                          output="screen", parameters=[params]))
    else:
        nodes.append(LogInfo(msg="ugv_mission: no override_recorder_node.py installed yet: overrides are not kept. "
                                 "./scripts/ugv.sh build ugv_mission"))
    return LaunchDescription(nodes)
