#!/usr/bin/env python3
"""The DGX's hands on the tracks: the operator console and Nav2 -> the drive Teensy (USB).

    ros2 launch ugv_drive drive.launch.py

firmware: auto (drive.yaml, the default since 2026-12-10): the Teensy runs RE_UGV_UART/combined/auto_teensy.cpp,
pid_teensy.cpp's speed PID with the DGX in place of the keyboard, and NO remote. This node sends, 25 times a second:
    AUTO     Nav2's /cmd_vel -> "C <km/h> <steer %>" (mixer.speed_steer: speed from v, steering from the
             curvature w / v and min_turn_radius_m); the Teensy holds the speed with its PID
    MANUAL   the console's sticks -> "G <D|N|R>" (its gear switch) + "T <throttle %> <steer %>" (open loop)
    HOLD     "C 0 0" (RC, there being no remote, is HOLD too)
    e-stop   "X" every 0.2 s (the Teensy: throttle 0 at once, gear N, commands ignored meanwhile)
and the measured speed for the PID, "M <km/h>", as each one comes: the V6X's GNSS speed (/ugv/fcu/velocity,
10 Hz) while it has a fix, else the UGV's own dashboard (/ugv/vehicle/status speed_kmh, RS485, ~1 Hz). No
calibration needed; AUTO needs a measured speed. The Teensy stops by itself 0.5 s after the last command.
The same with RE_UGV_UART/ethernet_combined/front/auto_rf_teensy*.cpp (status fw=auto_rf): auto_teensy.cpp plus
the RF remote, through a second Teensy at the rear over Ethernet. Then RC (the console's Remote button) is real:
    RC       "H 0": the remote drives, over its own 2.4 GHz radio (the video and the rest still over 4G /
             Starlink); MANUAL, AUTO and HOLD send "H 1" first: the DGX drives again. Each only while the
             Teensy's status says the drive is elsewhere (host=1 / host=0), at most every 0.3 s.

firmware: remote (the older path, below): the Teensy runs alt_codes/combined_teensy/autonomous_safe.cpp, the
remote is the safety pilot, and /cmd_vel goes through a measured stick calibration.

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

One console drives (2026-12-17, ugv_drive/driver_lock.py): D (the driver) or S (a subscriber). A console asks to be
the driver on /ugv/drive/driver and is granted it only while nobody else is; it says it is there every second and
loses it after driver_timeout_s of silence. With require_driver, the sticks are taken only from the driver (their
"src"), MANUAL only while there is one, and when the driver lets go or goes silent in MANUAL the vehicle holds.

Topics:
  in   /ugv/drive/mode    std_msgs/String     RC | MANUAL | AUTO | HOLD
       /ugv/drive/sticks  std_msgs/String     the console's remote, JSON (above), 10 Hz, zeros included
       /ugv/drive/driver  std_msgs/String     JSON {op: claim | beat | release, id, name}: who is the driver (D)
       /cmd_vel           geometry_msgs/Twist Nav2 (velocity_smoother output)
       /ugv/estop         std_msgs/Bool       true = stop, false = release
       /ugv/fcu/velocity  TwistWithCovarianceStamped  measured speed from the CUAV V6X (default;
                          speed_source: odom reads odom_topic, nav_msgs/Odometry, instead)
  out  /ugv/drive/state   std_msgs/String     JSON, 10 Hz: mode, Teensy status (with the remote's own
                                              sticks, teensy.remote), what is sent, events, the driver
                                              (driver: {id, name, age_s, since_s} or null; driver_lock)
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
from std_msgs.msg import Bool, Float32, String

from ugv_drive.driver_lock import DriverLock
from ugv_drive.link import TeensyLink
from ugv_drive.mixer import STOP, Calibration, GearSequencer, TwistMapper, speed_steer, still
from ugv_drive.protocol import NativeCmd, hand_line, has_rf_remote, why_text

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
        # Below this the measured speed goes as 0: the Teensy shifts gear only at a reading of exactly 0, and
        # an odometry at rest reads a few hundredths (2026-12-13).
        self.still_kmh = float(p("still_kmh", 0.15).value)
        self.closed_loop = bool(p("closed_loop", False).value)
        # Measured speed: the V6X's EKF velocity (IMU + GNSS) by default, so nothing about the UGV's own
        # speed has to be reverse-engineered; "odom" uses FAST-LIO2 / the EKF's odometry instead.
        self.speed_source = p("speed_source", "fcu").value
        speed_topic = p("speed_topic", "/ugv/fcu/velocity").value
        odom_topic = p("odom_topic", "/odometry/filtered").value
        # firmware: auto (auto_teensy.cpp, no remote) | remote (autonomous_safe.cpp, the remote as safety pilot)
        self.firmware = p("firmware", "auto").value
        self.max_kmh = float(p("max_kmh", 5.0).value)                  # AUTO: the fastest asked for
        self.min_turn_r = float(p("min_turn_radius_m", 2.0).value)     # the UGV's radius at full steering
        self.creep_kmh = float(p("creep_kmh", 1.0).value)              # Nav2 turning on the spot: creep this fast
        self.min_kmh = float(p("min_move_kmh", 0.8).value)            # a deliberate move: at least this (breakaway)
        # AUTO pivot (the mission turning the vehicle to face its route first): /ugv/drive/pivot, -1..1, + = left.
        # Gear N and the firmware's P, as the console's sticks pivot; the firmware caps the rotation speed.
        self.pivot_max_pct = float(p("pivot_max_pct", 15.0).value)
        self.pivot_timeout = float(p("pivot_timeout_s", 0.5).value)
        self.steer_sign = float(p("steer_sign", 1.0).value)
        self.reverse_steer_sign = float(p("reverse_steer_sign", 1.0).value)
        bus_topic = p("vehicle_status_topic", "/ugv/vehicle/status").value
        self.bus_timeout = float(p("bus_timeout_s", 3.0).value)
        # one console drives: D / S (driver_lock.py). require_driver false: any console's sticks, as before.
        self.require_driver = bool(p("require_driver", True).value)
        self.drivers = DriverLock(float(p("driver_timeout_s", 5.0).value))
        self._driver_was = ""

        self._lock = threading.Lock()
        self.mode = "RC"
        self.estop = False
        self.engage_until = 0.0
        self.mode = "HOLD" if self.firmware == "auto" else "RC"
        self.bus_speed = (0.0, -1e9)       # the UGV's dashboard speed, km/h, time
        self.dash_error = ("", 0.0)        # the UGV's own fault on its dashboard (ERROR07 ...), and since when
        self._m_sent_t = -1e9              # the measurement last forwarded to the Teensy
        self.sticks = (NativeCmd(), -1e9)  # the console's remote, time
        self.twist = (0.0, 0.0, -1e9)      # v, w, time
        self.pivot = (0.0, -1e9)           # -1..1 (+ = left), time
        self.odom = (0.0, 0.0, -1e9)       # v, w, time
        self.gnss = (0.0, 0.0, -1e9)       # the V6X's speed: the backup when speed_source is odom
        # An odometry speed above this is not the vehicle (FAST-LIO2 diverged on 2026-12-13 when the LiDAR's
        # scans came empty, and its speed went to hundreds of km/h): the V6X's speed instead until it is sane.
        # 15 -> 40 on 2026-12-22: the sticks may now go to 30 km/h (auto_rf_teensy.cpp's limit, from this speed).
        self.max_plausible_kmh = float(p("max_plausible_kmh", 40.0).value)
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
        self.create_subscription(String, "/ugv/drive/driver", self._on_driver, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Float32, "/ugv/drive/pivot", self._on_pivot, 10)
        # VOLATILE + RELIABLE matches both a latched publisher (the tablet, rosbridge latch) and a plain one.
        self.create_subscription(Bool, "/ugv/estop", self._on_estop,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.VOLATILE))
        if self.speed_source == "odom":
            self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.create_subscription(TwistWithCovarianceStamped, speed_topic, self._on_fcu_velocity, 20)
        self.create_subscription(String, bus_topic, self._on_vehicle_status, 10)
        self.pub_state = self.create_publisher(String, "/ugv/drive/state", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.create_timer(0.1, self._publish_state)
        self.create_timer(1.0, self._diagnostics)
        if self.firmware == "auto":
            self.get_logger().info(f"drive: Teensy {self.port} (auto_teensy.cpp, no remote), {self.rate_hz:.0f} Hz; "
                                   f"AUTO at most {self.max_kmh:g} km/h, turning radius {self.min_turn_r:g} m")
        else:
            self.get_logger().info(
                f"drive: Teensy {self.port}, {self.rate_hz:.0f} Hz; AUTO "
                f"{'ready' if not self.cal_problems else 'OFF: ' + '; '.join(self.cal_problems)}")

    # ── helpers ─────────────────────────────────────────────────────────────

    def _event(self, text: str, warn: bool = False) -> None:
        self.events.append({"t": time.time(), "text": text})
        # two call sites: rclpy raises (and the node dies) when one call site changes its severity
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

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

    def _measured(self, now: float):
        """The speed for the Teensy's PID, km/h, when it was measured, and where from; (None, 0, "") if none."""
        v, _w, t = self.odom
        if now - t < self.odom_timeout and math.isfinite(v):
            return still(abs(v) * 3.6, self.still_kmh), t, ("odometry" if self.speed_source == "odom" else "V6X GNSS")
        v, _w, t = self.gnss
        if now - t < self.odom_timeout and math.isfinite(v):
            return still(abs(v) * 3.6, self.still_kmh), t, "V6X GNSS (odometry stale or implausible)"
        kmh, t = self.bus_speed
        if now - t < self.bus_timeout:
            return still(kmh, self.still_kmh), t, "dashboard"
        return None, 0.0, ""

    def _auto_problems(self, now: float):
        if self.firmware != "auto":
            return self.cal_problems
        if self._measured(now)[0] is None:
            return ["no measured speed for the Teensy's PID: the UGV's dashboard (vehicle_bus.sh) or the V6X with a "
                    "GNSS fix"]
        return []

    def _on_vehicle_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            self._note_dash_error(str(d.get("error") or ""))
            kmh = float(d.get("speed_kmh"))
        except (ValueError, TypeError, AttributeError):
            return
        if d.get("bus") in ("ok", "replay") and math.isfinite(kmh) and kmh >= 0:
            with self._lock:
                self.bus_speed = (kmh, time.monotonic())

    def _note_dash_error(self, error: str) -> None:
        """The UGV's own fault code, in the log with what the vehicle was asked to do right then. ERROR07 came 36 times
        on 2026-12-22, while driving, when the operator felt it weak; what sets it off is not known yet."""
        was, since = self.dash_error
        if error == was:
            return
        now = time.monotonic()
        self.dash_error = (error, now)
        if not error:
            self.get_logger().info(f"UGV dashboard: {was} gone after {now - since:.1f} s")
            return
        with self._lock:
            st, c, (kmh, _t, _src) = self._status(), self.sent, self._measured(now)
        self.get_logger().warn(
            f"UGV dashboard: {error} in {self.mode}: asked gear {c.gear}, throttle {c.thr} %, steering {c.steer} %, pivot "
            f"{c.speed} % / {c.rotate} %; the Teensy sent " + ("nothing" if st is None else
                                                             f"gear {st.gear}, throttle {st.thr} %, pivot {st.spd} %")
            + "; speed " + ("unknown" if kmh is None else f"{kmh:.1f} km/h"))

    def _on_connect(self) -> None:
        if self.firmware == "auto":
            self.link.send("C 0 0")
            return
        self.link.send("H 0")        # whatever a previous session left, start with the remote driving
        if self.speed_limit > 0:
            self.link.send(f"L {self.speed_limit}")
        if self.rotate_limit > 0:
            self.link.send(f"T {self.rotate_limit}")

    def _on_teensy_line(self, line: str) -> None:
        # ERR D (streamed) and ERR H (retried while engaging) are summed up by the mode logic instead.
        if line.startswith("ERR") and not line.startswith(("ERR D", "ERR H")):
            self._event(f"Teensy: {line}", warn=True)
        elif line.startswith(("UGV-AUTONOMOUS", "UGV-AUTO")):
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
            if want == "MANUAL" and self.require_driver and not self.drivers.holder(now):
                if self._every("manual_no_driver", 2.0, now):
                    self._event("MANUAL refused: no console is the driver (D)", warn=True)
                return
            if self.firmware == "auto":           # auto_teensy.cpp: the DGX always drives; auto_rf_teensy.cpp: or the RF remote
                if want == "RC" and not has_rf_remote(self.link.status):
                    want = "HOLD"
                    self._event("no remote with auto_teensy.cpp: holding instead")
                if want == "AUTO":
                    problems = self._auto_problems(now)
                    if problems:
                        self._event("AUTO refused: " + "; ".join(problems), warn=True)
                        return
                if want != self.mode:
                    self.mode = want
                    self._event("mode RC: the RF remote drives, over its own radio" if want == "RC" else f"mode {want}")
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
            d = json.loads(msg.data)
            cmd = NativeCmd.from_sticks(d)
        except ValueError:
            d, cmd = {}, None
        now = time.monotonic()
        with self._lock:
            if cmd is None:
                if self._every("bad_sticks", 5.0, now):
                    self._event(f"/ugv/drive/sticks: not the remote's sticks: {msg.data[:80]}", warn=True)
                return
            if self.require_driver:
                src = str(d.get("src", "")) if isinstance(d, dict) else ""
                holder = self.drivers.holder(now)
                if not holder or src != holder:
                    if self._every("not_driver", 5.0, now):
                        who = f"console {src}" if src else "a console without an id (an older app)"
                        self._event(f"sticks from {who}, not the driver: ignored"
                                    + (f" ({self.drivers.name} drives)" if holder else " (no driver)"), warn=True)
                    return
            self.sticks = (cmd, now)

    def _on_driver(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            op, cid, name = str(d.get("op", "")), str(d.get("id", "")), str(d.get("name", ""))
        except (ValueError, AttributeError):
            return
        now = time.monotonic()
        with self._lock:
            ok, why = self.drivers.request(op, cid, name, now)
            if why and (ok or self._every("refused_" + cid, 5.0, now)):
                self._event(why, warn=not ok)
            if op == "release" and ok:
                self._driver_left(f"{name or cid} let go")
            self._driver_was = self.drivers.holder(now)

    def _driver_left(self, why: str) -> None:
        """No driver any more (it let go, or went silent): in MANUAL the vehicle holds. Under self._lock."""
        self.sticks = (NativeCmd(), -1e9)
        if self.mode == "MANUAL":
            self.mode = "HOLD"
            self.mapper.reset()
            self._event(f"{why}: holding (nobody drives from a console)")

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            self.twist = (msg.linear.x, msg.angular.z, time.monotonic())

    def _on_pivot(self, msg: Float32) -> None:
        v = float(msg.data)
        if math.isfinite(v):
            with self._lock:
                self.pivot = (max(-1.0, min(1.0, v)), time.monotonic())

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            if bool(msg.data) == self.estop:
                return
            self.estop = bool(msg.data)
            if self.estop:
                self.mode, self.engage_until = ("HOLD" if self.firmware == "auto" else "RC"), 0.0
                self._last["S"] = 0.0
                self._event("E-STOP", warn=True)
            else:
                self._event("e-stop released: holding; choose a mode" if self.firmware == "auto" else
                            "e-stop released: the remote drives; choose a mode to hand it to the DGX")

    def _on_odom(self, msg: Odometry) -> None:
        v = msg.twist.twist.linear.x
        if math.isfinite(v) and abs(v) * 3.6 <= self.max_plausible_kmh:
            self.odom = (v, msg.twist.twist.angular.z, time.monotonic())
        # else: left to go stale, so _measured() takes the V6X's speed

    def _on_fcu_velocity(self, msg: TwistWithCovarianceStamped) -> None:
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if math.isfinite(v) and math.isfinite(w):          # NaN = no GNSS fix: no speed, rather than a guess
            if self.speed_source == "odom":
                self.gnss = (v, w, time.monotonic())
            else:
                self.odom = (v, w, time.monotonic())

    # ── the loop ────────────────────────────────────────────────────────────

    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            if self._driver_was and not self.drivers.holder(now):      # the driver went silent
                self._driver_was = ""
                self._driver_left(f"the driver ({self.drivers.name}) went silent for "
                                  f"{self.drivers.timeout:g} s")
            st = self._status()
            if self.firmware == "auto":
                self._tick_auto(now, st)
                return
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

    def _tick_auto(self, now: float, st) -> None:
        """auto_teensy.cpp: what to do, every tick; the measured speed as each one comes. Under self._lock."""
        if self.estop:
            self.source = "e-stop"
            if self._every("X", 0.2, now):
                self.link.send("X")
            self.sent = NativeCmd()
            return
        kmh, t_meas, src = self._measured(now)
        if kmh is not None and t_meas > self._m_sent_t:
            self.link.send(f"M {kmh:.2f}")
            self._m_sent_t = t_meas
        quiet = "" if st is not None else " (no Teensy status)"
        hand = hand_line(self.mode, st)    # auto_rf_teensy.cpp: the drive to the RF remote (RC) or back to the DGX
        if hand and self._every(hand, 0.3, now):
            self.link.send(hand)
        if self.mode == "RC":
            if has_rf_remote(self.link.status):
                self.sent = NativeCmd()
                self.source = "RF remote (2.4 GHz)" + quiet
                return
            self.mode = "HOLD"                 # flashed back to auto_teensy.cpp meanwhile: no remote to give it to
            self._event("the drive Teensy has no RF remote (auto_teensy.cpp): holding", warn=True)
        if self.mode == "MANUAL":
            cmd, t = self.sticks
            if now - t < self.manual_timeout:
                thr = int(min(cmd.thr, self.manual_max))
                signed = thr if cmd.gear == "D" else -thr if cmd.gear == "R" else 0
                if cmd.gear in ("D", "N", "R"):        # the gear switch: shifts at a standstill, throttle or not
                    self.link.send(f"G {cmd.gear}")
                if cmd.gear == "N" and (cmd.speed or cmd.rotate):
                    # pivot: N only; the firmware caps the rotation speed (ROT_SPEED_MAX_PCT) and never adds throttle
                    spd = int(min(cmd.speed, self.manual_max))
                    self.link.send(f"P {spd} {cmd.rotate}")
                    self.sent = NativeCmd("N", 0, 0, spd, cmd.rotate)
                    self.source = "console pivot" + quiet
                    return
                self.link.send(f"T {signed} {cmd.steer}")
                self.sent = NativeCmd(cmd.gear, thr, cmd.steer)
                self.source = "console" + quiet
            else:
                self.link.send("T 0 0")
                self.sent = NativeCmd(cmd.gear)
                self.source = "console silent -> stop" + quiet
            return
        if self.mode == "AUTO":
            pv, pt = self.pivot
            if now - pt < self.pivot_timeout and abs(pv) >= 0.05:
                # Turning on the spot to face the route (ugv_mission): gear N, then the firmware's pivot, as the
                # sticks do it. + = left, and the rotate channel's + is right (NativeCmd).
                spd = int(round(abs(pv) * self.pivot_max_pct))
                rotate = -100 if pv > 0 else 100
                self.link.send("G N")
                self.link.send(f"P {spd} {rotate}")
                self.sent = NativeCmd("N", 0, 0, spd, rotate)
                self.source = f"mission pivot {'left' if pv > 0 else 'right'} {spd} %" + quiet
                return
            v, w, t = self.twist
            if now - t < self.cmd_vel_timeout:
                kmh_cmd, steer = speed_steer(v, w, self.max_kmh, self.min_turn_r, self.creep_kmh,
                                             self.steer_sign, self.reverse_steer_sign, min_kmh=self.min_kmh)
                self.link.send(f"C {kmh_cmd:.2f} {steer}")
                gear = "D" if kmh_cmd > 0 else "R" if kmh_cmd < 0 else self.sent.gear
                self.sent = NativeCmd(gear, st.thr if st else 0, steer)
                self.source = f"nav2 {kmh_cmd:.1f} km/h" + (f", speed from {src}" if src else ", NO SPEED") + quiet
            else:
                self.link.send("C 0 0")
                self.source = "nav2 silent -> stop" + quiet
            return
        self.link.send("C 0 0")
        self.sent = NativeCmd(self.sent.gear)
        self.source = "hold" + quiet

    # ── outputs ─────────────────────────────────────────────────────────────

    def _publish_state(self) -> None:
        with self._lock:
            st = self.link.status
            age = self.link.status_age()
            teensy = {"connected": self.link.connected, "port": self.link.port, "banner": self.link.banner,
                      "hint": "" if self.link.connected else self.link.hint,
                      "status_age_s": round(age, 2) if age != float("inf") else None}
            if st is not None:
                teensy.update(st=st.st, host=st.host, why=st.why, why_text=why_text(st.why), ready=st.ready,
                              ready_text=why_text(st.ready), rx=st.rx, gear=st.gear, thr=st.thr, spd=st.spd,
                              lim=st.lim, hlim=st.hlim, hsteer=st.hsteer, hrlim=st.hrlim, armed=st.armed,
                              remote=st.remote, fw=st.extra.get("fw", "remote"),
                              pid={k: st.extra.get(k) for k in ("mode", "tgt", "kmh", "want", "cmd", "paused")})
                # auto_rf_teensy*.cpp: the RF remote over Ethernet, as the front Teensy sees it (src DGX|RF, eth link,
                # ms since the rear Teensy's last packet, packets taken / dropped, the rear Teensy's guard)
                if st.extra.get("fw") == "auto_rf":
                    teensy["rf"] = {k: st.extra.get(k) for k in ("src", "eth", "rfage", "rfpk", "rfbad", "rfst", "rfhost")}
                # auto_rf_teensy.cpp (2026-12-22): the sticks' speed limit, km/h, and its throttle ceiling now, %
                for k in ("vmax", "gcap"):
                    try:
                        teensy[k] = float(st.extra[k])
                    except (KeyError, ValueError):
                        pass
            v, w, t = self.odom
            state = {
                "mode": self.mode, "estop": self.estop, "engaging": time.monotonic() < self.engage_until,
                "auto_max_kmh": self.max_kmh,   # AUTO: the fastest Nav2 may make it go (drive.yaml max_kmh)
                "source": self.source, "phase": self.seq.phase, "teensy": teensy,
                "sent": {"gear": self.sent.gear, "thr": self.sent.thr, "steer": self.sent.steer,
                         "speed": self.sent.speed, "rotate": self.sent.rotate},
                "firmware": self.firmware,
                "auto_ready": not self._auto_problems(time.monotonic()),
                "auto_problems": self._auto_problems(time.monotonic()),
                "odom": {"v": round(v, 3), "w": round(w, 3)} if time.monotonic() - t < 1.0 else None,
                "events": list(self.events),
                "driver": self.drivers.status(time.monotonic()), "driver_lock": self.require_driver,
            }
        self.pub_state.publish(String(data=json.dumps(state, separators=(",", ":"))))

    def _diagnostics(self) -> None:
        with self._lock:
            st = self._status()
            d = DiagnosticStatus(name="ugv_drive", hardware_id=self.link.port or "no Teensy")
            if not self.link.connected:
                d.level, d.message = DiagnosticStatus.ERROR, ("drive Teensy not found (" + self.port + ")"
                                                              + (": " + self.link.hint if self.link.hint else ""))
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
                ("auto_ready", not self._auto_problems(time.monotonic())), ("firmware", self.firmware))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [d]
        self.pub_diag.publish(arr)

    def destroy_node(self) -> None:
        # Last words: stop / give the drive back. The Teensy would do it by itself 0.5 s later.
        self.link.send("C 0 0" if self.firmware == "auto" else "H 0")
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
