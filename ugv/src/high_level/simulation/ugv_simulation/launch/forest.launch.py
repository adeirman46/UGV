"""The vehicle in a forest.

Gazebo, the URDF, and a bridge that renames gz topics to the ones the real
vehicle publishes — so fastlio2.sh, terrain.sh and the costmaps run against this
without knowing it is a simulation.

The bridge is the part worth reading. gz and ROS 2 do not share a transport,
and every topic has to be listed with its type on both sides. A missing line is
not an error: the topic simply never appears, and the node waiting for it waits
forever.
"""
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = get_package_share_directory("ugv_simulation")
    world = os.path.join(sim, "worlds", "forest.sdf")

    # Where to put the vehicle. The generator writes this because the launch
    # cannot know it: only the thing that made the terrain knows how high the
    # ground is at the origin. Dropping from a fixed guess either buries the
    # hull or bounces it off a hill.
    spawn_z = 1.5
    try:
        with open(os.path.join(sim, "worlds", "spawn.yaml")) as f:
            for line in f:
                if line.startswith("spawn_z:"):
                    spawn_z = float(line.split(":", 1)[1])
    except OSError:
        pass
    xacro_file = os.path.join(sim, "urdf", "sensors.gazebo.xacro")

    headless = LaunchConfiguration("headless")
    paused = LaunchConfiguration("paused")

    # ParameterValue(..., value_type=str), not the bare Command.
    #
    # A parameter's value is parsed as YAML by default, and a URDF is not YAML:
    # launch fails with "Unable to parse the value of parameter
    # robot_description as yaml" and never starts anything. Declaring the type
    # tells it to keep the string as a string.
    robot_description = ParameterValue(
                # use_meshes:=TRUE. The vehicle in the simulator has to be the vehicle:
        # with primitives it spawned as a plain white box, which is a
        # simulation of a crate. The CAD mesh is 39 MB and ~800k triangles, so
        # it is heavier to render — that is the right trade for a view whose
        # entire purpose is to show what the sensors are mounted on.
        Command(["xacro ", xacro_file, " use_meshes:=true"]),
        value_type=str)

    # Fortress resolves a heightmap's file:// URI against its resource path,
    # not against the world file. Without this the world loads with a flat void
    # where the terrain should be — and says nothing about why.
    #
    # IGN_GAZEBO_RESOURCE_PATH, not GZ_SIM_RESOURCE_PATH: the latter is Garden's
    # name and Fortress ignores it silently.
    # The URDF says package://ugv_description/meshes/..., which Gazebo rewrites
    # to model://ugv_description/... and then cannot find: it searches the
    # resource path for a DIRECTORY of that name. Adding the parent of every
    # installed share/ makes package:// and model:// mean the same thing.
    desc_parent = os.path.dirname(get_package_share_directory("ugv_description"))

    resources = os.pathsep.join([os.path.join(sim, "worlds"),
                                 os.path.join(sim, "models"), sim, desc_parent])
    resource_path = SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resources)

    # Fortress (Humble: `ign gazebo`, ignition.msgs) or Harmonic (Jazzy, the
    # DGX: `gz sim`, gz.msgs) — whichever this image has. Harmonic still loads
    # the SDF's "ignition-gazebo-*" plugin names, mapping them to gz-sim; the
    # command and the bridge's message names it does NOT map.
    harmonic = shutil.which("gz") is not None and shutil.which("ign") is None
    gz_cmd = ["gz", "sim"] if harmonic else ["ign", "gazebo"]
    env = {"IGN_GAZEBO_RESOURCE_PATH": resources, "GZ_SIM_RESOURCE_PATH": resources}
    # -r starts the clock. Without it the world loads paused and every sensor is
    # silent, which reads as a broken bridge. Headless = the server alone (-s);
    # Harmonic then renders the LiDAR through EGL (--headless-rendering), with
    # no window and no X server.
    base_cmd = gz_cmd + ["-v", "2", world, "-r"]
    headless_cmd = base_cmd + ["-s"] + (["--headless-rendering"] if harmonic else [])
    gz = ExecuteProcess(cmd=base_cmd, additional_env=env, output="screen",
                        condition=UnlessCondition(headless))
    gz_server = ExecuteProcess(cmd=headless_cmd, additional_env=env, output="screen",
                               condition=IfCondition(headless))
    msgs = "gz.msgs" if harmonic else "ignition.msgs"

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
                   "-x", "0", "-y", "0", "-z", f"{spawn_z:.3f}",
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
            "/clock@rosgraph_msgs/msg/Clock[" + msgs + ".Clock",
            # /livox/lidar/points, NOT /livox/lidar.
            #
            # A gpu_lidar publishes TWO topics: the LaserScan on the name given
            # in the SDF, and the PointCloudPacked on that name + "/points".
            # Bridging the first as a PointCloud2 produces a bridge that starts,
            # reports nothing, and never passes a message — and FAST-LIO2 then
            # waits forever for a cloud that is being published one topic over.
            # The remapping below puts it back on /livox/lidar for ROS.
            "/livox/lidar/points@sensor_msgs/msg/PointCloud2[" + msgs + ".PointCloudPacked",
            "/livox/imu@sensor_msgs/msg/Imu[" + msgs + ".IMU",
            "/ugv/imu/data@sensor_msgs/msg/Imu[" + msgs + ".IMU",
            "/ugv/gnss/fix@sensor_msgs/msg/NavSatFix[" + msgs + ".NavSat",
            "/sim/odom@nav_msgs/msg/Odometry[" + msgs + ".Odometry",
            # ROS -> gz. This is the one that makes teleop work, and the only
            # entry with a closing bracket.
            "/cmd_vel@geometry_msgs/msg/Twist]" + msgs + ".Twist",
        ],
        parameters=[{"use_sim_time": True}],
        remappings=[("/livox/lidar/points", "/livox/lidar")],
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
        gz_server,
        rsp,
        spawn,
        bridge,
        image_bridge,
    ])
