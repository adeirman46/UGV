#!/usr/bin/env python3
"""The CUAV V6X's IMU and GNSS, as standard ROS 2 messages.

    ros2 launch ugv_fcu fcu.launch.py                       # Ethernet (config/fcu.yaml: eth:10.41.10.2:14540)
    ros2 launch ugv_fcu fcu.launch.py url:=/dev/serial/by-id/usb-Auterion_PX4_FMU_v6X.x_0-if00   # USB
    ros2 launch ugv_fcu fcu.launch.py url:=udpin:0.0.0.0:14540   # via a router

The vehicle's IMU and GNSS, for robot_localization and everything downstream:

    /ugv/imu/data      sensor_msgs/Imu        HIGHRES_IMU + ATTITUDE_QUATERNION, FLU
    /ugv/gnss/fix      sensor_msgs/NavSatFix  GPS_RAW_INT — the receiver, unfused
    /ugv/fcu/fix_fused sensor_msgs/NavSatFix  GLOBAL_POSITION_INT — PX4's own EKF
    /ugv/fcu/velocity  geometry_msgs/TwistWithCovarianceStamped, base_link (FLU):
                       linear = EKF2's velocity (IMU + the NEO 3 Pro's GNSS Doppler)
                       turned into forward / left / up — the vehicle's speed, signed
                       (reverse < 0) — and angular.z = the gyro's yaw rate. Without a
                       GNSS fix the linear part is NaN: the IMU alone drifts within
                       seconds, so no speed is better than a made-up one.
    /diagnostics       diagnostic_msgs/DiagnosticArray

It READS the V6X — the GPS + IMU sensor, not in the drive path; the tracks are
driven by the Teensy (ugv_drive), never through the FCU — and on each connection
sets the few PX4 parameters a GPS needs (ugv_fcu/px4_setup.py: SYS_HAS_GPS,
EKF2_GPS_CTRL, GPS_SAT_INFO), rebooting the V6X once if one of them needs it.
No QGroundControl. px4_setup: false leaves the parameters alone.

The GPS is watched as well, and what is wrong is said in words: no receiver at all,
a receiver that hears no satellites (antenna, interference), or one that hears them
but has no fix yet.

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

import json
import math
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from ugv_fcu import conversions as cv
from ugv_fcu.link import FcuLink
from ugv_fcu.px4_setup import Px4Setup
from ugv_fcu.compass import Compasses

GPS_PATIENCE_S = 120.0       # a clear sky gives a cold start a fix in well under this


class FcuNode(Node):
    def __init__(self) -> None:
        super().__init__("fcu_node")
        p = self.declare_parameter
        self.url = p("url", "eth:10.41.10.2:14540").value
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
        self.px4_setup = bool(p("px4_setup", True).value)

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
        self.pub_vel = self.create_publisher(
            TwistWithCovarianceStamped, p("velocity_topic", "/ugv/fcu/velocity").value, 10)
        self.vel_sigma = p("velocity_stddev_m_s", 0.1).value      # EKF2 with a good GNSS: ~0.05-0.1 m/s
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
                "GPS_STATUS": 1.0,        # per-satellite signal; only with GPS_SAT_INFO = 1 (px4_setup)
            },
            log=lambda s: self.get_logger().info(s),
        )
        self.setup = Px4Setup(self.link, log=lambda s: self.get_logger().info(s), enabled=self.px4_setup)
        # The heading from the NEO 3's compass, not the V6X's internal one (ugv_fcu/compass.py, 2026-12-14);
        # /ugv/fcu/mag_cal_yaw (deg, the vehicle's TRUE heading): PX4's fixed-heading compass calibration.
        # How the calibration went, on /ugv/fcu/mag_cal (String JSON {state, text, yaw, t}, the last one latched):
        # for the console's Calibrate and the mission's check (ugv_mission/heading_cal.py), 2026-12-17.
        from std_msgs.msg import Float64, String
        from rclpy.qos import DurabilityPolicy
        self.pub_mag_cal = self.create_publisher(
            String, "/ugv/fcu/mag_cal", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._mag_cal_yaw = None

        def said(state: str, text: str) -> None:
            self.pub_mag_cal.publish(String(data=json.dumps(
                {"state": state, "text": text, "yaw": self._mag_cal_yaw, "t": round(time.time(), 1)})))

        def mag_cal(m) -> None:
            self._mag_cal_yaw = round(m.data % 360.0, 1) if math.isfinite(m.data) else None
            if self._mag_cal_yaw is not None:
                self.compasses.quick_cal(m.data)

        self.compasses = Compasses(self.link, log=lambda s: self.get_logger().info(s),
                                   prefer_external=bool(p("mag_prefer_external", True).value), on_cal=said)
        self.create_subscription(Float64, "/ugv/fcu/mag_cal_yaw", mag_cal, 1)

        self._orientation = None          # FLU-in-ENU quaternion
        self._orientation_t = None
        self._gnss: cv.GnssFix | None = None
        self._battery_v = float("nan")
        self._battery_pct = -1
        self._have_highres = False
        self._yaw_rate = float("nan")     # rad/s, FLU z, from the last IMU sample
        self._speed = float("nan")        # m/s forward, for the diagnostics
        self._sats_heard = None           # GPS_STATUS: satellites with any signal; None = not reported
        self._best_snr = None
        self._sats_t = 0.0
        self._gps_state, self._gps_since, self._gps_warned = "", 0.0, False
        self._started, self._said_problem = time.monotonic(), ""
        self._lock = threading.Lock()

        self._running = True
        self._thread = threading.Thread(target=self._reader, name="fcu_reader", daemon=True)
        self._thread.start()
        self.create_timer(1.0, self._publish_diagnostics)
        self.get_logger().info(f"FCU on {self.url}; IMU -> {self.pub_imu.topic_name}, "
                               f"GNSS -> {self.pub_fix.topic_name}")

    # ── reading ─────────────────────────────────────────────────────────────

    def _reader(self) -> None:
        while self._running and rclpy.ok():
            for msg in self.link.poll(0.02):
                try:
                    self.setup.feed(msg)
                    self.compasses.feed(msg)
                    self._dispatch(msg)
                except Exception as exc:  # one malformed message must not kill the reader
                    self.get_logger().warn(f"{msg.get_type()}: {exc}", throttle_duration_sec=5.0)
            try:
                self.setup.tick()
                if self.setup.state == "done" or not self.px4_setup:
                    self.compasses.tick()        # after the GPS parameters (and their reboot, if any)
            except Exception as exc:
                self.get_logger().warn(f"PX4 setup: {exc}", throttle_duration_sec=10.0)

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
        elif t == "GPS_STATUS":
            snr = [s for s in list(msg.satellite_snr)[:max(0, min(20, msg.satellites_visible))] if s > 0]
            self._sats_heard, self._best_snr = len(snr), (max(snr) if snr else 0)
            self._sats_t = time.monotonic()
        elif t == "GLOBAL_POSITION_INT":
            self._publish_fused(msg)
            self._publish_velocity(msg)
        elif t == "SYS_STATUS":
            self._battery_v = msg.voltage_battery / 1000.0 if msg.voltage_battery != 65535 else float("nan")
            self._battery_pct = msg.battery_remaining

    # ── publishing ──────────────────────────────────────────────────────────

    def _publish_imu(self, acc, gyr) -> None:
        now = self.get_clock().now()
        m = Imu()
        m.header.stamp = now.to_msg()
        m.header.frame_id = self.imu_frame
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr
        self._yaw_rate = gyr[2]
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

    def _publish_velocity(self, msg) -> None:
        """The vehicle's speed from the V6X: EKF2's NED velocity (cm/s) turned into the body frame."""
        with self._lock:
            q = self._orientation
        m = TwistWithCovarianceStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        have_fix = self._gnss is not None and self._gnss.status >= NavSatStatus.STATUS_FIX
        if q is not None and have_fix:
            fwd, left, up = cv.body_velocity_from_ned(msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0, q)
            v_var = self.vel_sigma ** 2
        else:
            fwd = left = up = float("nan")
            v_var = -1.0
        self._speed = fwd
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = fwd, left, up
        m.twist.twist.angular.z = self._yaw_rate
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = v_var
        cov[21] = cov[28] = 1e6                    # roll / pitch rates: not provided
        cov[35] = self.gyro_sigma ** 2
        m.twist.covariance = cov
        self.pub_vel.publish(m)

    def _publish_diagnostics(self) -> None:
        link = self.link
        rates = link.rates()
        imu_rate = rates.get("HIGHRES_IMU", rates.get("SCALED_IMU", 0.0))
        gps_rate = rates.get("GPS_RAW_INT", 0.0)

        st = DiagnosticStatus(name="ugv_fcu: link", hardware_id=self.url)
        problem = link.problem()
        # Said in the log too, once it has lasted 10 s (the V6X boots slower than this node) and when it changes.
        if problem != self._said_problem and (not problem or time.monotonic() - self._started > 10.0):
            if problem:
                self.get_logger().warn(f"no V6X: {problem}")
            elif self._said_problem:
                self.get_logger().info(f"V6X back: {link.where()}")
            self._said_problem = problem
        if problem:
            st.level, st.message = DiagnosticStatus.ERROR, problem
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
            "speed_m_s": f"{self._speed:.2f}" if self._speed == self._speed else "no fix",
            "where": link.where(),
            "relayed_to_gcs": str(link.relayed_to_gcs),
            "relayed_from_gcs": str(link.relayed_from_gcs),
            "px4_setup": self.setup.summary if self.px4_setup else "off",
            "compasses": self.compasses.summary,
            "sats_heard": str(self._heard()) if self._heard() is not None else "not reported",
            "best_snr_dbhz": str(self._best_snr) if self._heard() is not None else "n/a",
        }
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]

        gst = DiagnosticStatus(name="ugv_fcu: gnss", hardware_id=self.url)
        state, text = self._gps_watch(gps_rate)
        gst.level = DiagnosticStatus.OK if state == "fix" else DiagnosticStatus.WARN
        gst.message = text

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st, gst]
        self.pub_diag.publish(arr)

    def _heard(self):
        return self._sats_heard if time.monotonic() - self._sats_t < 5.0 else None

    def _gps_watch(self, gps_rate: float):
        """What the GPS is doing, in words; said in the log when it changes, and once more, with what to
        check, when it has had no fix for GPS_PATIENCE_S."""
        g, heard, now = self._gnss, self._heard(), time.monotonic()
        if not self.link.connected:
            state, text = "", "no V6X"
        elif gps_rate < 0.5:
            state, text = "none", "no GPS messages from the V6X: is the GPS module plugged in (CAN1 or GPS1)?"
        elif g is not None and g.status >= NavSatStatus.STATUS_FIX:
            state, text = "fix", f"{cv.fix_type_name(g.fix_type)}, {g.satellites} satellites"
        elif heard == 0:
            state, text = "deaf", "no fix: the receiver hears NO satellites"
        elif heard is not None:
            state, text = "search", f"no fix yet: hears {heard} satellites (best {self._best_snr} dB-Hz)"
        elif g is not None and int(getattr(g, "fix_type", -1)) == 0:
            # GPS_RAW_INT fix_type 0 = GPS_FIX_TYPE_NO_GPS: PX4 has NO receiver (it still sends the message at
            # 1 Hz). 2026-12-14 after the V6X dropped off USB and came back, with the parameters all right.
            state, text = "absent", ("PX4 sees NO GPS receiver: check the GPS module's cable on the V6X "
                                     "(GPS1 / CAN1) and its LED, then power the V6X off and on once")
        else:
            state, text = "nofix", "no fix: the receiver talks, 0 satellites used"
        if state != self._gps_state:
            if state:
                if state == "fix":          # two call sites: rclpy refuses one that changes severity
                    self.get_logger().info(f"GPS: {text}")
                else:
                    self.get_logger().warn(f"GPS: {text}")
            self._gps_state, self._gps_since, self._gps_warned = state, now, False
        if state in ("deaf", "nofix", "search") and not self._gps_warned and now - self._gps_since > GPS_PATIENCE_S:
            self._gps_warned = True
            weak = state == "search" and (self._best_snr or 0) < 30
            if state == "search" and not weak:
                hint = "the signals are good: give it another minute, or check the sky view to one side"
            else:
                hint = ("a clear sky gives a fix within a minute, so the receiver is not getting the signal. "
                        "Most often: interference near the GPS — USB 3 cables and devices (the camera's), the "
                        "DGX, the 4G modem / Starlink router; move the GPS away from them and up, on the "
                        "roof, nothing metal above it. To prove it: everything else off, only the V6X on.")
            self.get_logger().warn(f"GPS: {text} for {GPS_PATIENCE_S / 60:.0f} min. {hint}")
        return state, text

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
