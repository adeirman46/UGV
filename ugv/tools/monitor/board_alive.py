#!/usr/bin/env python3
"""Exit 0 if a message actually arrives from the board, 1 if not.

    python3 board_alive.py [timeout_seconds]

The only honest test of "is the agent up".

`ros2 topic list` keeps showing a topic after its publisher dies, and
`ros2 topic info` keeps counting that publisher — both linger in the discovery
cache for a while. So a script that checks either one declares a dead agent
healthy, declines to start a new one, and every window shows NO DATA against a
graph that looks perfectly fine. That happened here twice.

A message arriving is the thing actually being asked about.
"""

import sys


def main():
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init(args=None)
    node = Node("ugv_board_alive")
    got = []
    # BEST EFFORT: the board publishes best-effort, and a reliable subscription
    # to a best-effort publisher matches nothing at all.
    node.create_subscription(
        Imu, "/ugv/imu/data", lambda _m: got.append(1), qos_profile_sensor_data)

    import time
    t0 = time.monotonic()
    while not got and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        pass
    return 0 if got else 1


if __name__ == "__main__":
    sys.exit(main())
