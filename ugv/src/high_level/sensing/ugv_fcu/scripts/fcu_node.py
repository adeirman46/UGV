#!/usr/bin/env python3
"""The CUAV V6X's IMU and GNSS, as standard ROS 2 messages.

    ros2 launch ugv_fcu fcu.launch.py                       # USB, /dev/ttyACM0
    ros2 launch ugv_fcu fcu.launch.py url:=udpin:0.0.0.0:14540   # via a router

Publishes exactly what the STM32 sensor hub used to, on the same topics, so
robot_localization and everything downstream works with no change:

    /ugv/imu/data      sensor_msgs/Imu        HIGHRES_IMU + ATTITUDE_QUATERNION, FLU
    /ugv/gnss/fix      sensor_msgs/NavSatFix  GPS_RAW_INT — the receiver, unfused
    /ugv/fcu/fix_fused sensor_msgs/NavSatFix  GLOBAL_POSITION_INT — PX4's own EKF
    /diagnostics       diagnostic_msgs/DiagnosticArray

and takes, for the V6X:

    /ugv/fcu/manual_control  sensor_msgs/Joy  axes [x, y, z, r] in -1..1
                             -> MAVLink MANUAL_CONTROL at manual_control_rate_hz.
                             From ugv_gcs_bridge: what the Raspberry Pi's
                             listener.py used to send through MAVProxy. Stale
                             (> manual_control_timeout_s) -> zeros, never the
                             last value. Never heard at all -> nothing is sent.

Frames: the attitude is the FCU's estimate of the VEHICLE, already rotated by
the board-orientation parameter (SENS_BOARD_ROT on PX4, AHRS_ORIENTATION on
ArduPilot). So imu_link only needs a translation from base_link in the URDF —
if a level vehicle shows roll or pitch here, fix the FCU parameter, not the
URDF. The GNSS fix is reported at the ANTENNA; gnss_link must be where the
V6X's GPS puck actually sits.

Raw GNSS (not PX4's fused position) feeds the EKF on purpose: fusing PX4's
output would fuse the same IMU twice and make the filter overconfident.
"""

from __future__ import annotations

import math
import threading

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, Joy, NavSatFix, NavSatStatus

from ugv_fcu import conversions as cv
from ugv_fcu.link import FcuLink


class FcuNode(Node):
    def __init__(self) -> None:
        super().__init__("fcu_node")
        p = self.declare_parameter
        self.url = p("url", "/dev/ttyACM0").value
        self.baud = p("baud", 921600).value
        self.gcs_url = p("gcs_url", "udpout:127.0.0.1:14550").value
        self.source_system = p("source_system", 1).value
        self.source_component = p("source_component", 191).value
        self.imu_frame = p("imu_frame_id", "imu_link").value
        self.gnss_frame = p("gnss_frame_id", "gnss_link").value
        self.imu_hz = p("imu_rate_hz", 100.0).value
        self.gps_hz = p("gps_rate_hz", 10.0).value
        # Noise figures, 1 sigma. The orientation numbers are what PX4's EKF2
        # typically achieves with a good magnetometer; with a poor one, yaw
        # is the first thing to go, so raise yaw_stddev_deg before anything else.
        self.rp_sigma = math.radians(p("roll_pitch_stddev_deg", 1.0).value)
        self.yaw_sigma = math.radians(p("yaw_stddev_deg", 3.0).value)
        self.gyro_sigma = p("gyro_stddev_rad_s", 0.005).value
        self.accel_sigma = p("accel_stddev_m_s2", 0.1).value
        self.uere = p("gnss_uere_m", 3.0).value
        self.attitude_timeout = p("attitude_timeout_s", 0.5).value
        self.manual_timeout = p("manual_control_timeout_s", 0.5).value

        # RELIABLE, so both reliable and best-effort subscribers can connect. A
        # best-effort PUBLISHER is invisible to a reliable subscriber — no
        # error, just no data — and robot_localization's defaults vary by
        # version.
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub_imu = self.create_publisher(Imu, p("imu_topic", "/ugv/imu/data").value, qos)
        self.pub_fix = self.create_publisher(NavSatFix, p("fix_topic", "/ugv/gnss/fix").value, 10)
        self.pub_fused = self.create_publisher(
            NavSatFix, p("fused_fix_topic", "/ugv/fcu/fix_fused").value, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.link = FcuLink(
            self.url, baud=self.baud,
            source_system=self.source_system, source_component=self.source_component,
            gcs_url=self.gcs_url,
            streams_hz={
                "HIGHRES_IMU": self.imu_hz,
                "ATTITUDE_QUATERNION": self.imu_hz,
                "GPS_RAW_INT": self.gps_hz,
                "GLOBAL_POSITION_INT": self.gps_hz,
                "SYS_STATUS": 2.0,
            },
            log=lambda s: self.get_logger().info(s),
        )

        self._orientation = None          # FLU-in-ENU quaternion
        self._orientation_t = None
        self._gnss: cv.GnssFix | None = None
        self._battery_v = float("nan")
        self._battery_pct = -1
        self._have_highres = False
        self._lock = threading.Lock()

        self._running = True
        self._thread = threading.Thread(target=self._reader, name="fcu_reader", daemon=True)
        self._thread.start()
        self.create_timer(1.0, self._publish_diagnostics)
        self._manual = None               # (axes, time) from ugv_gcs_bridge
        self._manual_sent = 0
        self.create_subscription(Joy, p("manual_control_topic", "/ugv/fcu/manual_control").value,
                                 self._on_manual, 10)
        self.create_timer(1.0 / p("manual_control_rate_hz", 20.0).value, self._send_manual)
        self.get_logger().info(f"FCU on {self.url}; IMU -> {self.pub_imu.topic_name}, "
                               f"GNSS -> {self.pub_fix.topic_name}")

    # ── reading ─────────────────────────────────────────────────────────────

    def _reader(self) -> None:
        while self._running and rclpy.ok():
            for msg in self.link.poll(0.02):
                try:
                    self._dispatch(msg)
                except Exception as exc:  # one malformed message must not kill the reader
                    self.get_logger().warn(f"{msg.get_type()}: {exc}", throttle_duration_sec=5.0)

    def _dispatch(self, msg) -> None:
        t = msg.get_type()
        if t == "ATTITUDE_QUATERNION":
            q = cv.attitude_ned_frd_to_enu_flu((msg.q1, msg.q2, msg.q3, msg.q4))
            with self._lock:
                self._orientation, self._orientation_t = q, self.get_clock().now()
        elif t == "ATTITUDE" and self.link.age("ATTITUDE_QUATERNION") > self.attitude_timeout:
            q_ned = cv.quat_from_euler(msg.roll, msg.pitch, msg.yaw)
            q = cv.attitude_ned_frd_to_enu_flu(q_ned)
            with self._lock:
                self._orientation, self._orientation_t = q, self.get_clock().now()
        elif t == "HIGHRES_IMU":
            self._have_highres = True
            acc, gyr = cv.imu_from_highres(msg.xacc, msg.yacc, msg.zacc,
                                           msg.xgyro, msg.ygyro, msg.zgyro)
            self._publish_imu(acc, gyr)
        elif t in ("SCALED_IMU", "RAW_IMU") and not self._have_highres:
            # ArduPilot: no HIGHRES_IMU by default. Its SCALED_IMU and RAW_IMU
            # are both in mG and mrad/s.
            acc, gyr = cv.imu_from_scaled(msg.xacc, msg.yacc, msg.zacc,
                                          msg.xgyro, msg.ygyro, msg.zgyro)
            self._publish_imu(acc, gyr)
        elif t == "GPS_RAW_INT":
            fix = cv.gnss_from_gps_raw(
                msg.fix_type, msg.lat, msg.lon, msg.alt, msg.eph, msg.epv,
                msg.satellites_visible,
                alt_ellipsoid_mm=getattr(msg, "alt_ellipsoid", 0),
                h_acc_mm=getattr(msg, "h_acc", 0), v_acc_mm=getattr(msg, "v_acc", 0),
                uere_m=self.uere)
            self._gnss = fix
            self._publish_fix(fix)
        elif t == "GLOBAL_POSITION_INT":
            self._publish_fused(msg)
        elif t == "SYS_STATUS":
            self._battery_v = msg.voltage_battery / 1000.0 if msg.voltage_battery != 65535 else float("nan")
            self._battery_pct = msg.battery_remaining

    # ── MANUAL_CONTROL ──────────────────────────────────────────────────────

    def _on_manual(self, msg: Joy) -> None:
        if len(msg.axes) >= 4:
            self._manual = (list(msg.axes[:4]), self.get_clock().now())

    def _send_manual(self) -> None:
        if self._manual is None:
            return                        # no bridge running: leave the V6X alone
        axes, t = self._manual
        if (self.get_clock().now() - t).nanoseconds * 1e-9 > self.manual_timeout:
            axes = [0.0, 0.0, 0.0, 0.0]   # the bridge went quiet: neutral, not the last value
        if self.link.manual_control(*(a * 1000.0 for a in axes)):
            self._manual_sent += 1

    # ── publishing ──────────────────────────────────────────────────────────

    def _publish_imu(self, acc, gyr) -> None:
        now = self.get_clock().now()
        m = Imu()
        m.header.stamp = now.to_msg()
        m.header.frame_id = self.imu_frame
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr
        m.linear_acceleration_covariance = cv.diagonal_covariance((self.accel_sigma,) * 3)
        m.angular_velocity_covariance = cv.diagonal_covariance((self.gyro_sigma,) * 3)

        with self._lock:
            q, qt = self._orientation, self._orientation_t
        fresh = q is not None and (now - qt).nanoseconds * 1e-9 < self.attitude_timeout
        if fresh:
            m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = q
            m.orientation_covariance = cv.diagonal_covariance(
                (self.rp_sigma, self.rp_sigma, self.yaw_sigma))
        else:
            # REP 145: -1 in element 0 means "no orientation in this message".
            # Better than a stale quaternion with a confident covariance.
            m.orientation_covariance[0] = -1.0
        self.pub_imu.publish(m)

    def _publish_fix(self, fix: cv.GnssFix) -> None:
        m = NavSatFix()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.gnss_frame
        m.status.status = fix.status
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude, m.altitude = fix.latitude, fix.longitude, fix.altitude
        m.position_covariance = fix.position_covariance
        m.position_covariance_type = fix.position_covariance_type
        self.pub_fix.publish(m)

    def _publish_fused(self, msg) -> None:
        m = NavSatFix()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"   # the FCU reports the vehicle, not the antenna
        ok = self._gnss is not None and self._gnss.status >= NavSatStatus.STATUS_FIX
        m.status.status = NavSatStatus.STATUS_FIX if ok else NavSatStatus.STATUS_NO_FIX
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude = msg.lat * 1e-7, msg.lon * 1e-7
        m.altitude = msg.alt / 1000.0
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub_fused.publish(m)

    def _publish_diagnostics(self) -> None:
        link = self.link
        rates = link.rates()
        imu_rate = rates.get("HIGHRES_IMU", rates.get("SCALED_IMU", 0.0))
        gps_rate = rates.get("GPS_RAW_INT", 0.0)

        st = DiagnosticStatus(name="ugv_fcu: link", hardware_id=self.url)
        if not link.is_open:
            st.level, st.message = DiagnosticStatus.ERROR, "port not open"
        elif not link.connected:
            st.level, st.message = DiagnosticStatus.ERROR, "no heartbeat"
        elif imu_rate < 0.5 * self.imu_hz:
            st.level, st.message = DiagnosticStatus.WARN, f"IMU slow: {imu_rate:.0f} Hz"
        else:
            st.level, st.message = DiagnosticStatus.OK, f"{link.autopilot} {link.mode}"

        g = self._gnss
        kv = {
            "autopilot": link.autopilot, "vehicle_type": link.vehicle_type,
            "mode": link.mode, "armed": str(link.armed),
            "imu_hz": f"{imu_rate:.1f}", "attitude_hz": f"{rates.get('ATTITUDE_QUATERNION', 0.0):.1f}",
            "gps_hz": f"{gps_rate:.1f}",
            "gps_fix": cv.fix_type_name(g.fix_type) if g else "none",
            "satellites": str(g.satellites) if g else "0",
            "hdop": f"{g.hdop:.2f}" if g and g.hdop is not None else "n/a",
            "sigma_h_m": f"{g.sigma_h:.2f}" if g and g.sigma_h is not None else "n/a",
            "battery_v": f"{self._battery_v:.2f}", "battery_pct": str(self._battery_pct),
            "relayed_to_gcs": str(link.relayed_to_gcs),
            "relayed_from_gcs": str(link.relayed_from_gcs),
            "manual_control_sent": str(self._manual_sent),
        }
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]

        gst = DiagnosticStatus(name="ugv_fcu: gnss", hardware_id=self.url)
        if g is None or g.status < NavSatStatus.STATUS_FIX:
            gst.level, gst.message = DiagnosticStatus.WARN, "no fix"
        else:
            gst.level, gst.message = DiagnosticStatus.OK, f"{cv.fix_type_name(g.fix_type)}, {g.satellites} sats"

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st, gst]
        self.pub_diag.publish(arr)

    def destroy_node(self) -> None:
        self._running = False
        self._thread.join(timeout=1.0)
        self.link.shutdown()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = FcuNode()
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
