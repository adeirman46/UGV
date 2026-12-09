"""The vehicle's IP cameras (RTSP) as JPEG topics for the operator console, one ipcam_node per camera.

    ros2 launch ugv_camera ipcams.launch.py                    every camera in config/ipcams.yaml
    ros2 launch ugv_camera ipcams.launch.py cameras:=rear      just that one

config/ipcams.yaml names the cameras and their addresses; the logins are in ipcams.local.yaml beside it (not in
git), read from the source tree, so editing it needs no rebuild. One node per camera: a stream that hangs takes
only its own process with it.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

KEYS = ("url", "host", "user", "password", "onvif_port", "profile", "ptz", "fps", "width", "jpeg_quality",
        "idle_close_s")


def _bool(v) -> bool:
    """YAML's true / false, and a quoted "false" as false (bool("false") is True)."""
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "yes", "on")
    return bool(v)


def _config_dirs():
    """The installed config, then the source tree's (the symlink install points there; $UGV_REPO otherwise)."""
    share = os.path.join(get_package_share_directory("ugv_camera"), "config")
    dirs = [share, os.path.dirname(os.path.realpath(os.path.join(share, "ipcams.yaml")))]
    if os.environ.get("UGV_REPO"):
        dirs.append(os.path.join(os.environ["UGV_REPO"], "ugv/src/high_level/sensing/ugv_camera/config"))
    return list(dict.fromkeys(dirs))


def _load():
    cams, read = {}, []
    for name in ("ipcams.yaml", "ipcams.local.yaml"):
        for d in _config_dirs():
            path = os.path.join(d, name)
            if os.path.isfile(path):
                with open(path) as f:
                    for cam, conf in ((yaml.safe_load(f) or {}).get("cameras") or {}).items():
                        cams.setdefault(cam, {}).update(conf or {})
                read.append(path)
                break
    return cams, read


def _nodes(context):
    cams, read = _load()
    only = [c.strip() for c in LaunchConfiguration("cameras").perform(context).split(",") if c.strip()]
    out = [LogInfo(msg=f"ipcams: {', '.join(read) or 'no config'}")]
    for cam, conf in cams.items():
        if only and cam not in only:
            continue
        params = {"name": cam}
        params.update({k: conf[k] for k in KEYS if k in conf and conf[k] is not None})
        # ROS parameters are typed: "fps: 10" in YAML is an int, and the node declares a float
        for keys, typ in ((("url", "host", "user", "password"), str), (("fps", "idle_close_s"), float),
                          (("onvif_port", "profile", "width", "jpeg_quality"), int), (("ptz",), _bool)):
            for k in keys:
                if k in params or typ is str:
                    params[k] = typ(params.get(k, ""))
        out.append(Node(package="ugv_camera", executable="ipcam_node.py", name=f"ipcam_{cam}",
                        output="screen", emulate_tty=True, parameters=[params]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cameras", default_value="", description="comma-separated subset; empty = all"),
        OpaqueFunction(function=_nodes),
    ])
