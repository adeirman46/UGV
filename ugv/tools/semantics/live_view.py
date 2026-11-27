#!/usr/bin/env python3
"""A live OpenCV window on a ROS image topic — SAM 3.1's overlay by default.

    python3 ugv/tools/semantics/live_view.py                          # /ugv/semantics/overlay
    python3 ugv/tools/semantics/live_view.py /ugv/cam/index_0/image_raw/compressed

The title bar says how often a frame arrives and how old it is (camera stamp
to now): the two numbers that decide whether the semantic loop keeps up with
the vehicle. q or Esc closes it.

Uses Ubuntu's OpenCV (Qt5 GUI). NVIDIA's pip OpenCV, which shadows it in the
container, is built headless and cannot open a window at all.
"""

from __future__ import annotations

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gui_cv2 import load  # noqa: E402  (Ubuntu's cv2 by file: it has a GUI)

cv2 = load()
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CompressedImage, Image  # noqa: E402


def main() -> int:
    topic = sys.argv[1] if len(sys.argv) > 1 else "/ugv/semantics/overlay"
    rclpy.init()
    node = rclpy.create_node("live_view")
    state = {"img": None, "stamp": None, "times": []}

    def on_image(msg) -> None:
        if isinstance(msg, CompressedImage):
            img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        else:
            buf = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            ch = 1 if msg.encoding == "mono8" else 3
            img = buf[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
            if msg.encoding == "rgb8":
                img = img[..., ::-1]
        state["img"] = np.ascontiguousarray(img)
        state["stamp"] = msg.header.stamp
        state["times"] = (state["times"] + [time.monotonic()])[-20:]

    msg_type = CompressedImage if topic.endswith("/compressed") else Image
    node.create_subscription(msg_type, topic, on_image, qos_profile_sensor_data)
    title = f"UGV live: {topic}"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)  # no toolbar
    cv2.resizeWindow(title, 960, 720)
    waiting = np.zeros((480, 640, 3), np.uint8)
    cv2.putText(waiting, f"waiting for {topic} ...", (20, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    print(f"showing {topic} — q or Esc to close", flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            img = state["img"]
            if img is not None:
                t = state["times"]
                hz = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
                now = node.get_clock().now().nanoseconds * 1e-9
                st = state["stamp"]
                age = now - (st.sec + st.nanosec * 1e-9) if st and st.sec else float("nan")
                cv2.setWindowTitle(title, f"UGV live: {topic}  |  {hz:.1f} Hz  |  {age * 1000:.0f} ms old")
            cv2.imshow(title, img if img is not None else waiting)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
