#!/usr/bin/env python3
"""The operator's link to the tracks: Android GCS (UDP) -> Teensy (UDP) + CUAV V6X (MAVLink).

    ros2 launch ugv_gcs_bridge gcs_bridge.launch.py

What the Raspberry Pi's listener.py did, on the DGX that replaces it — same
ports, same packets, same channel arithmetic (ugv_gcs_bridge/channels.py, tested
against the original line for line). What is different is what happens when
something goes quiet:

  listener.py                          this node
  ───────────────────────────────────  ──────────────────────────────────────────
  sends to the Teensy only when a GCS  sends at a FIXED rate (send_rate_hz), so the
  packet arrives                       Teensy hears "stop" even when the GCS is gone
  repeats the last throttle to the V6X GCS silent > gcs_timeout_s -> STOP: gear N,
  forever when the GCS goes silent     throttle 0, fire off. The turret holds.
  —                                    /ugv/estop (Bool, latched): stop until an
                                       explicit release, never self-clearing
  —                                    /cmd_vel (Nav2, the tablet console) when
                                       enabled and the GCS is silent; any GCS packet
                                       takes over at once

Topics:
  in   /ugv/estop                std_msgs/Bool   true = stop, false = release
       /cmd_vel                  geometry_msgs/Twist (only with accept_cmd_vel)
  out  /ugv/fcu/manual_control   sensor_msgs/Joy  axes [x, y, z, r] in -1..1 -> ugv_fcu
       /diagnostics              source, gear, throttle, steering, packet age
"""

from __future__ import annotations

import socket
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

from ugv_gcs_bridge.channels import DriveCommand, from_twist, map_channels, parse_packet


class GcsBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("gcs_bridge_node")
        p = self.declare_parameter
        self.listen = (p("listen_host", "0.0.0.0").value, p("listen_port", 4210).value)
        self.teensy = (p("teensy_host", "192.168.8.177").value, p("teensy_port", 8888).value)
        self.send_period = 1.0 / p("send_rate_hz", 20.0).value
        self.gcs_timeout = p("gcs_timeout_s", 0.5).value
        self.accept_cmd_vel = p("accept_cmd_vel", False).value
        self.cmd_vel_timeout = p("cmd_vel_timeout_s", 0.5).value
        self.full_speed = p("full_speed_m_s", 0.0).value
        self.full_yaw_rate = p("full_yaw_rate_rad_s", 0.0).value
        self.pivot_below = p("pivot_below_m_s", 0.05).value
        self.right_positive = p("steering_right_positive", True).value
        self.log_channels = p("log_channels", False).value
        if self.accept_cmd_vel and (self.full_speed <= 0 or self.full_yaw_rate <= 0):
            self.get_logger().error("accept_cmd_vel needs full_speed_m_s and full_yaw_rate_rad_s "
                                    "(measured on the vehicle) — /cmd_vel stays OFF")
            self.accept_cmd_vel = False

        self._lock = threading.Lock()
        self._cmd = DriveCommand()            # the turret pose persists across sources
        self._gcs_cmd: DriveCommand | None = None
        self._gcs_t = -1e9
        self._gcs_addr = None
        self._twist: Twist | None = None
        self._twist_t = -1e9
        self._estop = False
        self._packets = self._bad = 0
        self._source = "none"

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/ugv/estop", self._on_estop, latched)
        if self.accept_cmd_vel:
            self.create_subscription(Twist, "/cmd_vel", self._on_twist, 10)
        self.pub_joy = self.create_publisher(Joy, p("manual_control_topic", "/ugv/fcu/manual_control").value, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(self.listen)
        self.rx.settimeout(0.1)
        self._running = True
        self._rx_thread = threading.Thread(target=self._receive, name="gcs_rx", daemon=True)
        self._rx_thread.start()

        self.create_timer(self.send_period, self._send)
        self.create_timer(1.0, self._diagnostics)
        self.get_logger().info(
            f"GCS on udp {self.listen[0]}:{self.listen[1]} -> Teensy {self.teensy[0]}:{self.teensy[1]} "
            f"at {1.0 / self.send_period:.0f} Hz; stop after {self.gcs_timeout:.1f} s of silence; "
            f"/cmd_vel {'ON' if self.accept_cmd_vel else 'off'}")

    # ── inputs ──────────────────────────────────────────────────────────────

    def _receive(self) -> None:
        while self._running:
            try:
                data, addr = self.rx.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            parsed = parse_packet(data.decode("utf-8", errors="ignore"))
            if parsed is None:
                self._bad += 1
                continue
            kind, values = parsed
            if kind == "R":                      # the physical RC: logged, never obeyed
                if self.log_channels:
                    self.get_logger().info("REMOTE  " + " ".join(f"CH{i + 1}:{v}" for i, v in enumerate(values[:12])))
                continue
            with self._lock:
                prev = self._gcs_cmd or self._cmd
                cmd = map_channels(values, prev)
                if cmd is None:
                    self._bad += 1
                    continue
                self._gcs_cmd, self._gcs_t, self._gcs_addr = cmd, time.monotonic(), addr
                self._packets += 1
            if self.log_channels:
                self.get_logger().info("VIRTUAL " + " ".join(f"CH{i + 1}:{v}" for i, v in enumerate(values[:12])))

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            if msg.data != self._estop:
                self.get_logger().warn("E-STOP" if msg.data else "e-stop released")
            self._estop = bool(msg.data)

    def _on_twist(self, msg: Twist) -> None:
        with self._lock:
            self._twist, self._twist_t = msg, time.monotonic()

    # ── output ──────────────────────────────────────────────────────────────

    def _decide(self, now: float) -> DriveCommand:
        """Priority: e-stop > GCS (fresh) > /cmd_vel (fresh, enabled) > stop."""
        if self._estop:
            self._source = "e-stop"
            return self._cmd.stopped()
        if self._gcs_cmd is not None and now - self._gcs_t < self.gcs_timeout:
            self._source = "gcs"
            return self._gcs_cmd
        if self.accept_cmd_vel and self._twist is not None and now - self._twist_t < self.cmd_vel_timeout:
            self._source = "cmd_vel"
            return from_twist(self._twist.linear.x, self._twist.angular.z, self._cmd,
                              self.full_speed, self.full_yaw_rate, self.pivot_below, self.right_positive)
        self._source = "silent -> stop"
        return self._cmd.stopped()

    def _send(self) -> None:
        now = time.monotonic()
        with self._lock:
            cmd = self._decide(now)
            self._cmd = cmd
        try:
            self.tx.sendto(cmd.teensy_packet(), self.teensy)
        except OSError as exc:
            self.get_logger().error(f"Teensy {self.teensy}: {exc}", throttle_duration_sec=5.0)
        x, y, z, r = cmd.manual_control()
        joy = Joy()
        joy.header.stamp = self.get_clock().now().to_msg()
        joy.axes = [x / 1000.0, y / 1000.0, z / 1000.0, r / 1000.0]
        joy.buttons = []
        self.pub_joy.publish(joy)

    def _diagnostics(self) -> None:
        with self._lock:
            cmd, src, age = self._cmd, self._source, time.monotonic() - self._gcs_t
            pkts, bad = self._packets, self._bad
            self._packets = self._bad = 0
        st = DiagnosticStatus(name="ugv_gcs_bridge", hardware_id=f"teensy {self.teensy[0]}")
        if src == "e-stop":
            st.level, st.message = DiagnosticStatus.WARN, "E-STOP"
        elif src.startswith("silent"):
            st.level, st.message = DiagnosticStatus.WARN, "no operator: stopped"
        else:
            st.level, st.message = DiagnosticStatus.OK, f"driving from {src}"
        st.values = [KeyValue(key=k, value=str(v)) for k, v in (
            ("source", src), ("gear", cmd.gear), ("throttle", cmd.throttle),
            ("steering", cmd.steering), ("pan_deg", f"{cmd.pan_deg:.1f}"),
            ("tilt_deg", f"{cmd.tilt_deg:.1f}"), ("fire", int(cmd.fire)), ("camera", cmd.camera),
            ("gcs_packets_per_s", pkts), ("bad_packets_per_s", bad),
            ("gcs_age_s", f"{age:.2f}" if age < 1e6 else "never"),
            ("gcs_addr", self._gcs_addr))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_diag.publish(arr)

    def destroy_node(self) -> None:
        # Last words to the Teensy: stop. A node that is being shut down must not
        # leave the last throttle as the final thing the tracks heard.
        try:
            for _ in range(3):
                self.tx.sendto(self._cmd.stopped().teensy_packet(), self.teensy)
        except OSError:
            pass
        self._running = False
        self.rx.close()
        self._rx_thread.join(timeout=1.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = GcsBridgeNode()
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
