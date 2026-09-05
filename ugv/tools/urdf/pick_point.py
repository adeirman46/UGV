#!/usr/bin/env python3
"""Print where you clicked, in base_link, ready to paste into the URDF.

RViz's "Publish Point" tool puts a `geometry_msgs/PointStamped` on /clicked_point
in whatever the fixed frame is. This transforms it into base_link and prints it
as an <origin> line — because the question being answered is always "where does
this sensor go", and the answer has to end up in the URDF.

Guessing a mount position off an annotated screenshot does not converge. Two
clicks does.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import tf2_ros
from tf2_geometry_msgs import do_transform_point

HULL_Z = 0.149          # base_link above the ground, from the URDF


class Pick(Node):
    def __init__(self):
        super().__init__("pick_point")
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        self.get_logger().info(
            "click the model with rviz's 'Publish Point' tool — "
            "each click prints an <origin> line")
        self.n = 0

    def on_click(self, msg):
        frame = msg.header.frame_id
        p = msg.point
        if frame not in ("base_link", ""):
            try:
                tf = self.buf.lookup_transform(
                    "base_link", frame, rclpy.time.Time())
                p = do_transform_point(msg, tf).point
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().warn(
                    f"no transform {frame} -> base_link yet ({exc}); "
                    f"printing raw {frame} coordinates")
        self.n += 1
        print(f"\n  [{self.n}] clicked in {frame}")
        print(f"      x = {p.x:+.3f}   y = {p.y:+.3f}   z = {p.z:+.3f}   (base_link)")
        print(f"      {p.z + HULL_Z:.3f} m over ground")
        print(f'      <origin xyz="{p.x:.3f} {p.y:.3f} {p.z:.3f}" rpy="0 0 0"/>',
              flush=True)


def main():
    rclpy.init()
    try:
        rclpy.spin(Pick())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
