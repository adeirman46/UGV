#!/usr/bin/env python3
"""odom -> base_link from the V6X, without FAST-LIO2 (ugv_localization/dead_reckoning.py says why and how).

    in   /ugv/imu/data          sensor_msgs/Imu         the V6X's orientation (ENU, compass) and yaw rate
         /ugv/fcu/velocity      TwistWithCovarianceStamped, base_link: the V6X EKF2's forward speed
         /ugv/drive/state       std_msgs/String JSON    the Teensy's throttle: is the vehicle being driven
         /ugv/vehicle/status    std_msgs/String JSON    the UGV dashboard's speed (whole km/h)
    out  TF odom -> base_link   at rate_hz
         /odometry/local        nav_msgs/Odometry       the same, with the speed (ekf_map, the drive's PID)
"""

from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from ugv_localization.dead_reckoning import DeadReckoning, pitch_of, yaw_of


class OdomNode(Node):
    def __init__(self) -> None:
        super().__init__("odom_node")
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.odom_frame = p("odom_frame", "odom")
        self.base_frame = p("base_frame", "base_link")
        self.dr = DeadReckoning(tau_s=float(p("speed_tau_s", 0.3)), hold_s=float(p("coast_s", 1.5)),
                                max_speed_mps=float(p("max_speed_mps", 11.5)))
        self.tfb = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, p("odom_topic", "/odometry/local"), 10)
        self.create_subscription(Imu, p("imu_topic", "/ugv/imu/data"), self._on_imu, qos_profile_sensor_data)
        self.create_subscription(TwistWithCovarianceStamped, p("velocity_topic", "/ugv/fcu/velocity"),
                                 self._on_velocity, 20)
        self.create_subscription(String, "/ugv/drive/state", self._on_drive, 10)
        self.create_subscription(String, "/ugv/vehicle/status", self._on_bus, 10)
        self.create_timer(1.0 / float(p("rate_hz", 50.0)), self._tick)
        self._said = False
        # Heading only (z 0): the V6X's roll and pitch made the LiDAR's ground MORE tilted when applied as
        # published (3.8 deg against 1.9 unleveled; with both signs flipped 1.25: 2026-12-13, the apron), so
        # its attitude conversion (ugv_fcu) needs checking before they level anything. use_attitude: true to try.
        self.use_attitude = bool(p("use_attitude", False))
        self._q = None
        self.get_logger().info("odometry: dead reckoning from the V6X (speed along the compass heading), "
                               "no FAST-LIO2")

    def _on_imu(self, m: Imu) -> None:
        q = m.orientation
        if m.orientation_covariance[0] < 0 or (q.x == q.y == q.z == 0.0 and q.w == 0.0):
            return                                   # no orientation in this message
        n = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        self._q = (q.x / n, q.y / n, q.z / n, q.w / n) if self.use_attitude else None
        qq = (q.x / n, q.y / n, q.z / n, q.w / n)
        self.dr.heading(yaw_of(*qq), m.angular_velocity.z, pitch_of(*qq) if self.use_attitude else 0.0)

    def _on_velocity(self, m: TwistWithCovarianceStamped) -> None:
        self.dr.speed(m.twist.twist.linear.x, time.monotonic())

    def _on_drive(self, m: String) -> None:
        try:
            thr = (json.loads(m.data).get("teensy") or {}).get("thr")
        except (ValueError, AttributeError):
            return
        if isinstance(thr, (int, float)):
            self.dr.throttle(float(thr), time.monotonic())

    def _on_bus(self, m: String) -> None:
        try:
            kmh = json.loads(m.data).get("speed_kmh")
        except (ValueError, AttributeError):
            return
        if isinstance(kmh, (int, float)):
            self.dr.dashboard(float(kmh), time.monotonic())

    def _tick(self) -> None:
        x, y, yaw, v = self.dr.step(time.monotonic())
        if yaw is None:
            if not self._said:
                self.get_logger().warn("odometry: waiting for the V6X's heading (/ugv/imu/data)",
                                       throttle_duration_sec=10.0)
            return
        if not self._said:
            self._said = True
            self.get_logger().info(f"odometry: heading {math.degrees(yaw):.0f} deg ENU; publishing "
                                   f"{self.odom_frame} -> {self.base_frame}")
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = self._q if self._q is not None else (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        z = self.dr.z
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.x, t.transform.rotation.y = qx, qy
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tfb.sendTransform(t)
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = qx, qy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.pose.covariance[0] = o.pose.covariance[7] = 0.1
        o.pose.covariance[14] = o.pose.covariance[21] = o.pose.covariance[28] = 1e3
        o.pose.covariance[35] = 0.01
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = self.dr.wz
        o.twist.covariance[0] = 0.02
        o.twist.covariance[7] = 0.01                  # sideways: none (tracks)
        o.twist.covariance[14] = o.twist.covariance[21] = o.twist.covariance[28] = 1e3
        o.twist.covariance[35] = 0.01
        self.pub.publish(o)


def main() -> None:
    rclpy.init()
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
