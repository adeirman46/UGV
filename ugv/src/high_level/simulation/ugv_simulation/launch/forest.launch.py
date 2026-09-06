"""The vehicle in a forest.

Gazebo, the URDF, and a bridge that renames gz topics to the ones the real
vehicle publishes — so fastlio2.sh, voxel.sh and the costmaps run against this
without knowing it is a simulation.

The bridge is the part worth reading. gz and ROS 2 do not share a transport,
and every topic has to be listed with its type on both sides. A missing line is
not an error: the topic simply never appears, and the node waiting for it waits
forever.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    sim = get_package_share_directory("ugv_simulation")
    world = os.path.join(sim, "worlds", "forest.sdf")
    xacro_file = os.path.join(sim, "urdf", "sensors.gazebo.xacro")

    headless = LaunchConfiguration("headless")
    paused = LaunchConfiguration("paused")

    robot_description = Command(["xacro ", xacro_file, " use_meshes:=false"])

    # gz resolves a heightmap's file:// URI against its resource path, not
    # against the world file. Without this the world loads with a flat void
    # where the terrain should be — and says nothing about why.
    resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.join(sim, "worlds") + os.pathsep + sim)

    gz = ExecuteProcess(
        cmd=["gz", "sim", "-v", "2", world,
             # -r starts the clock. Without it the world loads paused and
             # every sensor is silent, which reads as a broken bridge.
             "-r"],
        additional_env={"GZ_SIM_RESOURCE_PATH":
                        os.path.join(sim, "worlds") + os.pathsep + sim},
        output="screen",
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": True}],
        output="screen",
    )

    # Spawned from the /robot_description topic rather than a file, so what gz
    # simulates and what TF describes are the same string.
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "/robot_description",
                   "-name", "ugv",
                   "-x", "0", "-y", "0", "-z", "1.2",
                   "-Y", "0"],
        output="screen",
    )

    # ── The bridge ──────────────────────────────────────────────────────────
    #
    # Each entry is  gz_topic@ros_type[gz_type  ( [ = gz to ROS, ] = ROS to gz ).
    # The names on the left are what the SDF publishes; the ROS side keeps the
    # names the hardware uses, which is what makes the rest of the stack
    # portable between the two.
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/livox/lidar@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            "/livox/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/ugv/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/ugv/gnss/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat",
            "/sim/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            # ROS -> gz. This is the one that makes teleop work, and the only
            # entry with a closing bracket.
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # Images go through their own bridge: parameter_bridge carries them, but
    # image_bridge does the conversion in one copy instead of three.
    image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/ugv/cam/index_0/image_raw"],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("paused", default_value="false"),
        resource_path,
        gz,
        rsp,
        spawn,
        bridge,
        image_bridge,
    ])
