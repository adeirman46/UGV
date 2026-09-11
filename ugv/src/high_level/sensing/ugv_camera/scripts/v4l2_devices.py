#!/usr/bin/env python3
"""What is each /dev/video* actually, according to the kernel?

    ./scripts/run/module/camera_segmentation.sh --list
    python3 v4l2_devices.py

STANDARD LIBRARY ONLY — no ROS, no OpenCV, no numpy. That is the entire point:
this is what you run when a camera will not open, which is exactly the moment
the rest of the stack is least likely to be importable. A diagnostic that needs
the thing it is diagnosing is not a diagnostic.
"""

import fcntl
import glob
import os
import struct
import sys

# ── V4L2 capability probe ──────────────────────────────────────────────────
#
# A UVC webcam usually registers TWO /dev/video nodes: one that produces frames
# and one that produces metadata. They look identical in `ls`, and opening the
# metadata one fails with exactly the message a missing camera gives — which is
# why "I have video0 and video1 but only one works" is the most common first
# hour with a USB camera. Asking the kernel what a node actually is turns that
# into one clear sentence.
#
# VIDIOC_QUERYCAP, from linux/videodev2.h.
_VIDIOC_QUERYCAP = 0x80685600
_CAP_VIDEO_CAPTURE = 0x00000001
_CAP_META_CAPTURE = 0x00800000
_CAP_DEVICE_CAPS = 0x80000000


def v4l2_probe(path: str):
    """(card_name, is_capture, is_metadata), or None if it cannot be queried."""
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return None
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, _VIDIOC_QUERYCAP, buf, True)
        card = buf[16:48].split(b"\x00")[0].decode("ascii", "replace")
        caps, device_caps = struct.unpack_from("<II", buf, 84)
        # device_caps describes THIS node; capabilities describes the whole
        # physical device, so a metadata node reports video-capture in the
        # latter and only DEVICE_CAPS tells them apart.
        effective = device_caps if (caps & _CAP_DEVICE_CAPS) else caps
        return (card,
                bool(effective & _CAP_VIDEO_CAPTURE),
                bool(effective & _CAP_META_CAPTURE))
    except OSError:
        return None
    finally:
        os.close(fd)


def list_devices() -> int:
    """Print every video node and what it actually is. Used by camera.sh --list.

    udev symlinks come FIRST and are listed by their name, because that is what
    should end up in a launch file — /dev/video0 is whichever camera enumerated
    first, and on a vehicle with four of them the order is not yours to choose.
    """
    stable = sorted(glob.glob("/dev/ugv_cam_*"))
    paths = stable + sorted(
        glob.glob("/dev/video*"),
        key=lambda p: int("".join(c for c in p if c.isdigit()) or 0))
    if not paths:
        print("no /dev/video* at all.")
        print("  on the host      : is the camera plugged in?  lsusb")
        print("  in the container : docker-compose must bind /dev and allow 'c 81:* rmw'")
        return 1

    print(f"{'device':<16} {'usable':<8} name")
    usable = []
    for path in paths:
        info = v4l2_probe(path)
        if info is None:
            kind, name = "no access", "(cannot query — permission?)"
        else:
            name, is_capture, is_meta = info
            if is_capture:
                kind, = ("YES",)
                usable.append(path)
            elif is_meta:
                kind = "metadata"
            else:
                kind = "no"
        print(f"{path:<16} {kind:<8} {name}")

    print()
    if usable:
        named = [p for p in usable if p.startswith("/dev/ugv_cam_")]
        if named:
            print("start them with:  ros2 launch ugv_camera cameras.launch.py "
                  f"devices:={','.join(named)}")
            print("  (those names follow the camera whatever number the kernel gives it)")
        else:
            idx = ",".join("".join(c for c in p if c.isdigit()) for p in usable)
            print(f"start them with:  ros2 launch ugv_camera cameras.launch.py devices:={idx}")
            print("  for names that survive a replug:  sudo scripts/setup/machine/udev.sh")
    else:
        print("nothing here can capture video.")
    return 0



if __name__ == "__main__":
    sys.exit(list_devices())
