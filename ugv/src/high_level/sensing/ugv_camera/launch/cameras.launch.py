"""Start one capture node per camera.

    ros2 launch ugv_camera cameras.launch.py                      # /dev/video0
    ros2 launch ugv_camera cameras.launch.py devices:=0,2,4,6     # four cameras
    ros2 launch ugv_camera cameras.launch.py devices:=0 width:=1280 height:=720

`devices` is a comma-separated list. Each entry is either a bare index for
/dev/videoN, or a path:

    devices:=0,1
    devices:=/dev/v4l/by-id/usb-Arducam-video-index0,/dev/video2

Prefer the by-id paths on the vehicle. Indices are handed out in enumeration
order, so plugging in one extra device renumbers the rest, and the front camera
silently becomes the rear one.

ONE NODE PER CAMERA, not one node for four. A USB camera that hangs takes its
whole process down with it, and three working cameras must not stop because the
fourth did.
"""

import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

#: Position names, ONLY when asked for with names:=. Cameras are numbered by
#: the index they were given otherwise — see the loop below.
#: Extra cameras
#: beyond these fall back to cam4, cam5, ...
DEFAULT_NAMES = ["front", "left", "right", "rear"]


def make_nodes(context, *args, **kwargs):
    devices = [d.strip() for d in
               LaunchConfiguration("devices").perform(context).split(",") if d.strip()]
    names_arg = LaunchConfiguration("names").perform(context).strip()
    names = [n.strip() for n in names_arg.split(",") if n.strip()] if names_arg else []

    width = int(LaunchConfiguration("width").perform(context))
    height = int(LaunchConfiguration("height").perform(context))
    fps = float(LaunchConfiguration("fps").perform(context))
    fourcc = LaunchConfiguration("fourcc").perform(context)
    namespace = LaunchConfiguration("namespace").perform(context)
    compressed = LaunchConfiguration("compressed").perform(context).lower() in (
        "1", "true", "yes")
    jpeg_quality = int(LaunchConfiguration("jpeg_quality").perform(context))

    nodes = []
    for i, device in enumerate(devices):
        if i < len(names):
            name = names[i]
        else:
            # THE DEVICE'S OWN INDEX, not a position word.
            #
            # "front" and "left" are a second naming layer over something that
            # already has a name, and the two drift: the operator picks camera 2
            # in a viewer and gets /ugv/cam/left, which is camera 2 only until
            # someone changes the order of --devices. An index cannot disagree
            # with itself.
            #
            # Positions still work when you want them — pass names:=front,left —
            # but nothing invents them for you.
            # "index_0", not "0". A ROS topic name token MAY NOT START WITH A
            # DIGIT — /ugv/cam/0/image_raw is rejected outright:
            #   InvalidTopicNameException: topic name token must not start
            #   with a number
            # The index is still the whole name; it just needs a letter first.
            name = "index_" + re.sub(r"[^0-9a-zA-Z]", "_", str(device).lstrip("/"))

        nodes.append(Node(
            package="ugv_camera",
            executable="capture_node.py",
            # Distinct node names, or the second one to start renames the first
            # and `ros2 node list` shows a single camera for four processes.
            name=f"camera_{name}",
            namespace=namespace,
            output="screen",
            emulate_tty=True,
            parameters=[{
                "device": device,
                "name": name,
                "frame_id": f"{name}_camera_optical_frame",
                "width": width,
                "height": height,
                "fps": fps,
                "fourcc": fourcc,
                # EVERY camera gets one, not just the first.
                #
                # It used to be `compressed and i == 0`, to keep four JPEG
                # encoders off the uplink budget. But the console offers a raw
                # view PER CAMERA — /ugv/cam/index_<n>/image_raw/compressed —
                # so on a two-camera vehicle picking the second one showed a
                # black panel and no error anywhere: the topic simply did not
                # exist, and `ros2 topic list` is not the first place an
                # operator looks.
                #
                # The budget is still respected, one level down: capture_node
                # encodes only while something is subscribed, so a camera
                # nobody is watching costs a topic in the graph and no bytes on
                # the link. It still costs the capture itself — see the note on
                # subscription counts in capture_node.py.
                "compressed": compressed,
                "jpeg_quality": jpeg_quality,
                # The lens, by camera NAME: front.yaml for the front camera (the
                # one the terrain map projects). Absent = uncalibrated, said so.
                "calibration": f"package://ugv_camera/config/calibration/{name}.yaml",
            }],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "devices", default_value="0",
            description="comma-separated indices or /dev paths, e.g. 0,1,2,3"),
        DeclareLaunchArgument(
            "names", default_value="",
            description="comma-separated names; defaults to front,left,right,rear"),
        DeclareLaunchArgument("width", default_value="640"),
        DeclareLaunchArgument("height", default_value="480"),
        DeclareLaunchArgument("fps", default_value="30.0"),
        DeclareLaunchArgument(
            "fourcc", default_value="MJPG",
            description="MJPG for USB cameras above 640x480; YUYV if MJPG is unsupported"),
        DeclareLaunchArgument("namespace", default_value="/ugv/cam"),
        DeclareLaunchArgument(
            "compressed", default_value="true",
            description="Publish a compressed copy of every camera, encoded "
                        "only while someone is subscribed. This is what "
                        "crosses the satellite link; raw never does."),
        DeclareLaunchArgument(
            "jpeg_quality", default_value="30",
            description="1-100. 30 is watchable and ~8x smaller than 90."),
        OpaqueFunction(function=make_nodes),
    ])
