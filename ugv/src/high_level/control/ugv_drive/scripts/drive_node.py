#!/usr/bin/env python3
"""The DGX's hands on the tracks: the operator console and Nav2 -> the drive Teensy (USB).

    ros2 launch ugv_drive drive.launch.py

The Teensy runs scripts/low_level_control/RE_UGV_UART/combined/ (moved into
RE_UGV_UART's src/ for autonomy). The remote (RC) is the safety pilot: the Teensy lets the DGX drive only while the remote is on and
hands-off, and gives the drive back the moment a stick or the gear switch moves.
This node never takes it back by itself — only an operator's mode request does.

Modes (/ugv/drive/mode, std_msgs/String):

    RC       the remote drives; the DGX has let go ("H 0")
    MANUAL   the console's remote: /ugv/drive/sticks (String, JSON
             {"gear": "D", "thr": 40, "steer": -20, "speed": 0, "rotate": 0}),
             the remote's own channels in stick %, as sbus_to_uart gets them
             from the radio: gear switch R N D, throttle 0..100 (D and R),
             steering -100..100 (+ right), rotation speed 0..100 (N), rotate
             -100..100 (+ right). Sent as they come: the firmware's guards
             (limits, ramps, the gear cut) treat them as the remote's.
             Needs no calibration.
    AUTO     Nav2: /cmd_vel (Twist, m/s and rad/s), through the calibration
             (config/calibration.yaml, written by drive.sh --calibrate)
    HOLD     the DGX holds the vehicle stopped

Asking for MANUAL / AUTO / HOLD from RC sends "H 1" for up to engage_timeout_s;
the Teensy refuses it (and says why) unless the remote is hands-off. After
taking the drive it arms (gear N, stop, 2 s) and then drives.

Safety, in this node (the Teensy has its own, which do not depend on this one):
  - /ugv/estop true: "S" (disarm, drive to the remote) until an explicit false;
    the mode drops to RC and stays there.
  - MANUAL input or /cmd_vel older than its timeout: stop (gear kept, sticks 0).
  - AUTO changes gear only with the speed sticks at zero AND the Teensy
    reporting zero output (GearSequencer), never as a step. In MANUAL the
    operator changes gear as on the remote; a change with a speed stick up is
    the firmware's gear cut: it stops until the stick comes back to stop.
  - no status from the Teensy for status_timeout_s: nothing is sent; its own
    0.5 s silence stop takes over.

Topics:
  in   /ugv/drive/mode    std_msgs/String     RC | MANUAL | AUTO | HOLD
       /ugv/drive/sticks  std_msgs/String     the console's remote, JSON (above), 10 Hz, zeros included
       /cmd_vel           geometry_msgs/Twist Nav2 (velocity_smoother output)
       /ugv/estop         std_msgs/Bool       true = stop, false = release
       /ugv/fcu/velocity  TwistWithCovarianceStamped  measured speed from the CUAV V6X (default;
                          speed_source: odom reads odom_topic, nav_msgs/Odometry, instead)
  out  /ugv/drive/state   std_msgs/String     JSON, 10 Hz: mode, Teensy status (with the remote's own
                                              sticks, teensy.remote), what is sent, events
       /diagnostics
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from ugv_drive.link import TeensyLink
from ugv_drive.mixer import STOP, Calibration, GearSequencer, TwistMapper
from ugv_drive.protocol import NativeCmd, why_text

MODES = ("RC", "MANUAL", "AUTO", "HOLD")


class DriveNode(Node):
    def __init__(self) -> None:
        super().__init__("drive_node")
        p = self.declare_parameter
        self.port = p("port", "auto").value
        self.rate_hz = p("rate_hz", 25.0).value
        self.speed_limit = int(p("speed_limit_pct", 0).value)      # "L" at connect; 0 = leave the firmware's
        self.rotate_limit = int(p("rotate_limit_pct", 0).value)    # "T" at connect; 0 = leave
        self.manual_max = float(p("manual_max_pct", 100.0).value)  # console: most throttle / rotation-speed stick %
        default_cal = os.path.join(get_package_share_directory("ugv_drive"), "config", "calibration.yaml")
        self.cal_file = p("calibration_file", default_cal).value or default_cal
        self.cmd_vel_timeout = p("cmd_vel_timeout_s", 0.5).value
        self.manual_timeout = p("manual_timeout_s", 0.5).value
        self.engage_timeout = p("engage_timeout_s", 3.0).value
        self.status_timeout = p("status_timeout_s", 1.0).value
        self.odom_timeout = p("odom_timeout_s", 0.5).value
        self.closed_loop = bool(p("closed_loop", False).value)
        # Measured speed: the V6X's EKF velocity (IMU + GNSS) by default, so nothing about the UGV's own
        # speed has to be reverse-engineered; "odom" uses FAST-LIO2 / the EKF's odometry instead.
        self.speed_source = p("speed_source", "fcu").value
        speed_topic = p("speed_topic", "/ugv/fcu/velocity").value
        odom_topic = p("odom_topic", "/odometry/filtered").value

        self._lock = threading.Lock()
        self.mode = "RC"
        self.estop = False
        self.engage_until = 0.0
        self.sticks = (NativeCmd(), -1e9)  # the console's remote, time
        self.twist = (0.0, 0.0, -1e9)      # v, w, time
        self.odom = (0.0, 0.0, -1e9)       # v, w, time
        self.events: deque = deque(maxlen=8)
        self.sent = NativeCmd()
        self.source = "none"
        self._last = {"S": 0.0, "H0": 0.0, "H1": 0.0}

        self.cal, self.cal_problems = self._load_calibration()
        self.mapper = TwistMapper(self.cal, closed_loop=self.closed_loop)
        self.seq = GearSequencer()

        self.link = TeensyLink(self.port, on_line=self._on_teensy_line,
                               log=lambda s: self.get_logger().info(s), on_connect=self._on_connect)
        self.link.start()

        self.create_subscription(String, "/ugv/drive/mode", self._on_mode, 10)
        self.create_subscription(String, "/ugv/drive/sticks", self._on_sticks, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        # VOLATILE + RELIABLE matches both a latched publisher (the tablet, rosbridge latch) and a plain one.
        self.create_subscription(Bool, "/ugv/estop", self._on_estop,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.VOLATILE))
        if self.speed_source == "odom":
            self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        else:
            self.create_subscription(TwistWithCovarianceStamped, speed_topic, self._on_fcu_velocity, 20)
        self.pub_state = self.create_publisher(String, "/ugv/drive/state", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.create_timer(0.1, self._publish_state)
        self.create_timer(1.0, self._diagnostics)
        self.get_logger().info(
            f"drive: Teensy {self.port}, {self.rate_hz:.0f} Hz; AUTO "
            f"{'ready' if not self.cal_problems else 'OFF: ' + '; '.join(self.cal_problems)}")

    # ── helpers ─────────────────────────────────────────────────────────────

    def _event(self, text: str, warn: bool = False) -> None:
        self.events.append({"t": time.time(), "text": text})
        (self.get_logger().warn if warn else self.get_logger().info)(text)

    def _load_calibration(self):
        try:
            with open(self.cal_file) as f:
                cal = Calibration.from_dict(yaml.safe_load(f) or {})
        except OSError as exc:
            cal = Calibration.from_dict({})
            return cal, [f"no calibration file {self.cal_file}: {exc.strerror}"]
        return cal, cal.problems()

    def _every(self, key: str, period: float, now: float) -> bool:
        if now - self._last.get(key, 0.0) >= period:
            self._last[key] = now
            return True
        return False

    def _status(self):
        st = self.link.status
        return st if st is not None and self.link.status_age() < self.status_timeout else None

    def _send(self, cmd: NativeCmd) -> None:
        self.link.send(cmd.line())
        self.sent = cmd

    # ── inputs ──────────────────────────────────────────────────────────────

    def _on_connect(self) -> None:
        self.link.send("H 0")        # whatever a previous session left, start with the remote driving
        if self.speed_limit > 0:
            self.link.send(f"L {self.speed_limit}")
        if self.rotate_limit > 0:
            self.link.send(f"T {self.rotate_limit}")

    def _on_teensy_line(self, line: str) -> None:
        # ERR D (streamed) and ERR H (retried while engaging) are summed up by the mode logic instead.
        if line.startswith("ERR") and not line.startswith(("ERR D", "ERR H")):
            self._event(f"Teensy: {line}", warn=True)
        elif line.startswith("UGV-AUTONOMOUS"):
            self._event(f"Teensy: {line[:80]}")

    def _on_mode(self, msg: String) -> None:
        want = msg.data.strip().upper()
        now = time.monotonic()
        with self._lock:
            if want not in MODES:
                self._event(f"unknown mode '{msg.data}' (RC | MANUAL | AUTO | HOLD)", warn=True)
                return
            if want != "RC" and self.estop:
                self._event(f"{want} refused: e-stop is on", warn=True)
                return
            if want == "AUTO":
                self.cal, self.cal_problems = self._load_calibration()
                self.mapper = TwistMapper(self.cal, closed_loop=self.closed_loop)
                if self.cal_problems:
                    self._event("AUTO refused: " + "; ".join(self.cal_problems), warn=True)
                    return
            if want == self.mode:
                return
            st = self._status()
            if want != "RC" and not (st and st.host):
                self.engage_until = now + self.engage_timeout
            if want == "RC":
                self.engage_until = 0.0
            self.mapper.reset()
            self.mode = want
            self._event(f"mode {want}")

    def _on_sticks(self, msg: String) -> None:
        try:
            cmd = NativeCmd.from_sticks(json.loads(msg.data))
        except ValueError:
            cmd = None
        with self._lock:
            if cmd is None:
                if self._every("bad_sticks", 5.0, time.monotonic()):
                    self._event(f"/ugv/drive/sticks: not the remote's sticks: {msg.data[:80]}", warn=True)
                return
            self.sticks = (cmd, time.monotonic())

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            self.twist = (msg.linear.x, msg.angular.z, time.monotonic())

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            if bool(msg.data) == self.estop:
                return
            self.estop = bool(msg.data)
            if self.estop:
                self.mode, self.engage_until = "RC", 0.0
                self._last["S"] = 0.0
                self._event("E-STOP", warn=True)
            else:
                self._event("e-stop released: the remote drives; choose a mode to hand it to the DGX")

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z, time.monotonic())

    def _on_fcu_velocity(self, msg: TwistWithCovarianceStamped) -> None:
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if math.isfinite(v) and math.isfinite(w):          # NaN = no GNSS fix: no speed, rather than a guess
            self.odom = (v, w, time.monotonic())

    # ── the loop ────────────────────────────────────────────────────────────

    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            st = self._status()
            if self.estop:
                self.source = "e-stop"
                if self._every("S", 0.5, now):
                    self.link.send("S")
                self.seq.reset()
                return
            if self.mode == "RC":
                self.source = "remote"
                if st is not None and st.host and self._every("H0", 0.3, now):
                    self.link.send("H 0")
                return
            if st is None:
                self.source = "no Teensy status"
                if now >= self.engage_until:
                    self.mode = "RC"
                    self._event("Teensy silent: the remote drives", warn=True)
                return
            if not st.host:
                if now < self.engage_until:
                    self.source = "engaging"
                    if self._every("H1", 0.4, now):
                        self.link.send("H 1")
                    self.seq.reset()
                    self.mapper.reset()
                    return
                was_engaging = self.engage_until > 0.0
                self.mode, self.engage_until = "RC", 0.0
                reason = st.ready if was_engaging and st.ready not in ("-", "?") else st.why
                self._event(("the remote would not hand over: " if was_engaging else "drive back to the remote: ")
                            + why_text(reason), warn=True)
                return
            self.engage_until = 0.0
            if not st.armed:
                self.source = "arming"
                self.seq.reset()
                self._send(NativeCmd("N"))
                return

            v_meas, w_meas, t_odom = self.odom
            fresh_odom = now - t_odom < self.odom_timeout
            v_meas = v_meas if fresh_odom else None
            w_meas = w_meas if fresh_odom else None
            intent = STOP
            if self.mode == "MANUAL":
                # The console is a remote: its channels go out as they are, the way sbus_to_uart passes the
                # radio's. No sequencer: the operator picks the gear, the firmware's gear cut guards it.
                cmd, t = self.sticks
                if now - t < self.manual_timeout:
                    cap = int(self.manual_max)
                    cmd = NativeCmd(cmd.gear, min(cmd.thr, cap), cmd.steer, min(cmd.speed, cap), cmd.rotate)
                    self.source = "console"
                else:
                    cmd = NativeCmd(cmd.gear)            # stop, gear kept
                    self.source = "console silent -> stop"
                self.seq.reset(cmd.gear)
                self._send(cmd)
                return
            if self.mode == "AUTO":
                v, w, t = self.twist
                if now - t < self.cmd_vel_timeout:
                    lim = st.hlim or st.lim
                    intent = self.mapper.intent(v, w, lim, 1.0 / self.rate_hz, v_meas, w_meas,
                                                steer_limit_pct=st.hsteer or 100)
                    self.source = "nav2"
                else:
                    self.mapper.reset()
                    self.source = "nav2 silent -> stop"
            else:
                self.source = "hold"
            cmd = self.seq.update(intent, now, output_zero=not st.moving_output, v_meas=v_meas, w_meas=w_meas)
            self._send(cmd)

    # ── outputs ─────────────────────────────────────────────────────────────

    def _publish_state(self) -> None:
        with self._lock:
            st = self.link.status
            age = self.link.status_age()
            teensy = {"connected": self.link.connected, "port": self.link.port, "banner": self.link.banner,
                      "status_age_s": round(age, 2) if age != float("inf") else None}
            if st is not None:
                teensy.update(st=st.st, host=st.host, why=st.why, why_text=why_text(st.why), ready=st.ready,
                              ready_text=why_text(st.ready), rx=st.rx, gear=st.gear, thr=st.thr, spd=st.spd,
                              lim=st.lim, hlim=st.hlim, hsteer=st.hsteer, hrlim=st.hrlim, armed=st.armed,
                              remote=st.remote)
            v, w, t = self.odom
            state = {
                "mode": self.mode, "estop": self.estop, "engaging": time.monotonic() < self.engage_until,
                "source": self.source, "phase": self.seq.phase, "teensy": teensy,
                "sent": {"gear": self.sent.gear, "thr": self.sent.thr, "steer": self.sent.steer,
                         "speed": self.sent.speed, "rotate": self.sent.rotate},
                "auto_ready": not self.cal_problems, "auto_problems": self.cal_problems,
                "odom": {"v": round(v, 3), "w": round(w, 3)} if time.monotonic() - t < 1.0 else None,
                "events": list(self.events),
            }
        self.pub_state.publish(String(data=json.dumps(state, separators=(",", ":"))))

    def _diagnostics(self) -> None:
        with self._lock:
            st = self._status()
            d = DiagnosticStatus(name="ugv_drive", hardware_id=self.link.port or "no Teensy")
            if not self.link.connected:
                d.level, d.message = DiagnosticStatus.ERROR, "drive Teensy not found (" + self.port + ")"
            elif st is None:
                d.level, d.message = DiagnosticStatus.ERROR, "no status from the Teensy"
            elif self.estop:
                d.level, d.message = DiagnosticStatus.WARN, "E-STOP"
            else:
                d.level = DiagnosticStatus.OK
                d.message = f"{self.mode}: {self.source}"
            d.values = [KeyValue(key=k, value=str(v)) for k, v in (
                ("mode", self.mode), ("source", self.source), ("estop", self.estop),
                ("teensy", st.st if st else "-"), ("dgx_drives", st.host if st else "-"),
                ("why", st.why if st else "-"), ("sent", self.sent.line()),
                ("auto_ready", not self.cal_problems))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [d]
        self.pub_diag.publish(arr)

    def destroy_node(self) -> None:
        # Last words: give the drive back. The Teensy would do it by itself 0.5 s later.
        self.link.send("H 0")
        time.sleep(0.05)
        self.link.stop()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = DriveNode()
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
