#!/usr/bin/env python3
"""Watch an RTSP camera (the Dahua on the vehicle), reconnecting when it drops.

    python3 ugv/tools/gui/rtsp_view.py --url 'rtsp://USER:PASS@192.168.1.108:554/cam/realmonitor?channel=1&subtype=1'
    UGV_RTSP_URL='rtsp://...' python3 ugv/tools/gui/rtsp_view.py
    python3 ugv/tools/gui/rtsp_view.py --no-gui        # frame rate only, for ssh

The Raspberry Pi's gstreamer_stream.py, on the DGX. Same pipeline (RTSP over
TCP, H.264, low latency, drop late frames) with the FFmpeg backend as fallback,
plus what it lacked: the URL — and its password — come from the command line or
the environment instead of the source file, and a dropped stream is reopened
instead of ending the program. q or Esc quits.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time


def _import_cv2():
    """Ubuntu's OpenCV first, when it is installed: it is built with GStreamer
    and a GUI. A pip wheel (opencv-python-headless, as in NVIDIA's containers)
    has neither, and would fail on the pipeline AND on the window."""
    system = "/usr/lib/python3/dist-packages"
    if os.path.isdir(os.path.join(system, "cv2")) and system not in sys.path[:1]:
        sys.path.insert(0, system)
    import cv2 as _cv2
    return _cv2


cv2 = _import_cv2()


def _redact(url: str) -> str:
    return re.sub(r"//[^@/]*@", "//***@", url)


def open_stream(url: str, latency_ms: int):
    pipeline = (f"rtspsrc location={url} latency={latency_ms} protocols=tcp ! "
                "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! appsink drop=true sync=false")
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if cap.isOpened():
        return cap, "gstreamer"
    os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    return (cap, "ffmpeg") if cap.isOpened() else (None, "")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default=os.environ.get("UGV_RTSP_URL", ""))
    ap.add_argument("--latency", type=int, default=100, help="rtspsrc jitter buffer, ms")
    ap.add_argument("--no-gui", action="store_true")
    args = ap.parse_args()
    if not args.url:
        print("no URL: pass --url or set UGV_RTSP_URL")
        return 2

    gui = not args.no_gui and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    title = f"RTSP {_redact(args.url)}"
    while True:
        cap, backend = open_stream(args.url, args.latency)
        if cap is None:
            print(f"cannot open {_redact(args.url)} — retrying in 3 s", flush=True)
            time.sleep(3)
            continue
        print(f"connected ({backend})", flush=True)
        frames, t0 = 0, time.monotonic()
        while True:
            ok, frame = cap.read()
            if not ok:
                print("stream dropped — reconnecting", flush=True)
                break
            frames += 1
            if time.monotonic() - t0 >= 2.0:
                print(f"{frames / (time.monotonic() - t0):5.1f} fps  {frame.shape[1]}x{frame.shape[0]}", flush=True)
                frames, t0 = 0, time.monotonic()
            if gui:
                try:
                    cv2.imshow(title, frame)
                    key = cv2.waitKey(1) & 0xFF
                except cv2.error:
                    print("this OpenCV has no GUI — showing the frame rate only", flush=True)
                    gui = False
                    continue
                if key in (ord("q"), 27):
                    cap.release()
                    cv2.destroyAllWindows()
                    return 0
        cap.release()
        time.sleep(1)


if __name__ == "__main__":
    sys.exit(main())
