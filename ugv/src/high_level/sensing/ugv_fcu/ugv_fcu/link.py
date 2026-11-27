"""One MAVLink connection to the flight controller. No ROS.

    link = FcuLink("/dev/ttyACM0", gcs_url="udpout:127.0.0.1:14550")
    link.open()
    while True:
        for msg in link.poll(0.05):
            ...

Three jobs, and only three:

1. Keep a connection to the CUAV V6X open — reopening it when the USB cable is
   pulled or the board reboots, rather than dying.
2. Ask for the streams we need at the rates we need (MAV_CMD_SET_MESSAGE_INTERVAL),
   and ask AGAIN when one goes quiet or slows down. A rebooted FCU forgets every
   request; a QGroundControl on the same link can lower a rate under us. Both
   are silent, and both look like "the IMU stopped" unless something checks.
3. Relay, both ways, to a ground station. A USB serial port has exactly one
   owner. If this node owns it, QGroundControl cannot — unless the node passes
   the traffic on. With gcs_url="udpout:127.0.0.1:14550", QGC auto-connects to
   UDP 14550 and works exactly as it did on the cable.

Works on PX4 and ArduPilot alike: both honour SET_MESSAGE_INTERVAL, and the
message set requested here is common to both.
"""

from __future__ import annotations

import os
import threading
import time
from collections import defaultdict
from typing import Callable, Dict, List, Optional

# MAVLink 2 parsing, BEFORE pymavlink is imported. Without it pymavlink loads
# the MAVLink 1 dialect, which has no extension fields — and GPS_RAW_INT's
# h_acc, v_acc and alt_ellipsoid are extension fields. The fix still parses;
# its accuracy silently becomes "unknown".
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink

# What we want, and how often. Names are MAVLink message names.
DEFAULT_STREAMS_HZ: Dict[str, float] = {
    "HIGHRES_IMU": 100.0,          # PX4: calibrated accel + gyro, m/s^2 and rad/s
    "ATTITUDE_QUATERNION": 100.0,  # the FCU's own attitude estimate
    "GPS_RAW_INT": 10.0,           # the receiver, before any fusion
    "GLOBAL_POSITION_INT": 10.0,   # the FCU's fused position (for comparison)
    "SYS_STATUS": 2.0,             # battery, sensor health
}

LoggerFn = Callable[[str], None]


def _msg_id(name: str) -> int:
    return getattr(mavlink, f"MAVLINK_MSG_ID_{name}")


def autopilot_name(autopilot: int) -> str:
    try:
        return mavlink.enums["MAV_AUTOPILOT"][autopilot].name.replace("MAV_AUTOPILOT_", "")
    except KeyError:
        return f"autopilot {autopilot}"


def vehicle_type_name(mav_type: int) -> str:
    try:
        return mavlink.enums["MAV_TYPE"][mav_type].name.replace("MAV_TYPE_", "")
    except KeyError:
        return f"type {mav_type}"


class FcuLink:
    """The FCU connection, its health, and an optional GCS relay."""

    # Components that are not the autopilot also send HEARTBEAT: gimbals,
    # cameras, a companion computer, QGC itself through the relay. Only the
    # autopilot's says what mode the vehicle is in.
    _AUTOPILOT_COMPONENT = mavlink.MAV_COMP_ID_AUTOPILOT1

    def __init__(
        self,
        url: str,
        baud: int = 921600,
        source_system: int = 1,
        source_component: int = mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
        gcs_url: str = "",
        streams_hz: Optional[Dict[str, float]] = None,
        heartbeat_timeout_s: float = 3.0,
        reopen_period_s: float = 2.0,
        log: LoggerFn = print,
    ) -> None:
        self.url = url
        self.baud = baud
        self.source_system = source_system
        self.source_component = source_component
        self.gcs_url = gcs_url
        self.streams_hz = dict(DEFAULT_STREAMS_HZ if streams_hz is None else streams_hz)
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.reopen_period_s = reopen_period_s
        self._log = log

        self.conn = None
        self.gcs = None
        self.target_system = 0
        self.target_component = 0

        # What the autopilot last said about itself.
        self.autopilot = ""
        self.vehicle_type = ""
        self.mode = ""
        self.armed = False
        self.last_heartbeat = 0.0

        # Per-message receive counts, for measured rates.
        self._counts: Dict[str, int] = defaultdict(int)
        self._rates: Dict[str, float] = {}
        self._rate_window_start = time.monotonic()
        self._last_seen: Dict[str, float] = {}
        self._last_request: Dict[str, float] = {}

        # Two threads write: the reader (heartbeat, stream requests, the GCS
        # relay) and the node's timer (MANUAL_CONTROL). pymavlink's encoder keeps
        # a sequence counter and the port is one byte stream, so every write is
        # under this lock.
        self._send_lock = threading.Lock()
        self._next_open_attempt = 0.0
        self._next_heartbeat = 0.0
        self._next_stream_check = 0.0
        self.relayed_to_gcs = 0
        self.relayed_from_gcs = 0

    # ── connection ──────────────────────────────────────────────────────────

    @property
    def is_open(self) -> bool:
        return self.conn is not None

    @property
    def connected(self) -> bool:
        """Open AND the autopilot has spoken recently."""
        return self.is_open and (time.monotonic() - self.last_heartbeat) < self.heartbeat_timeout_s

    def open(self) -> bool:
        now = time.monotonic()
        if now < self._next_open_attempt:
            return False
        self._next_open_attempt = now + self.reopen_period_s
        try:
            kwargs = dict(source_system=self.source_system,
                          source_component=self.source_component,
                          robust_parsing=True, autoreconnect=False)
            if self.url.startswith("/dev/") or self.url.startswith("serial:"):
                device = self.url.split(":", 1)[1] if self.url.startswith("serial:") else self.url
                self.conn = mavutil.mavlink_connection(device, baud=self.baud, **kwargs)
            else:
                self.conn = mavutil.mavlink_connection(self.url, **kwargs)
        except Exception as exc:  # serial.SerialException, OSError, ...
            self.conn = None
            msg = str(exc)
            if "busy" in msg.lower():
                msg += (" — another program has the port open. QGroundControl on"
                        " this machine is the usual one: close it, and reconnect it"
                        " through the relay on UDP 14550 instead.")
            self._log(f"cannot open {self.url}: {msg}")
            return False

        if self.gcs_url and self.gcs is None:
            try:
                self.gcs = mavutil.mavlink_connection(
                    self.gcs_url, source_system=self.source_system,
                    source_component=self.source_component, robust_parsing=True)
                self._log(f"relaying to the ground station at {self.gcs_url}")
            except Exception as exc:
                self.gcs = None
                self._log(f"GCS relay {self.gcs_url} not started: {exc}")

        self._last_request.clear()
        self._log(f"opened {self.url}")
        return True

    def close(self) -> None:
        for c in (self.conn,):
            if c is not None:
                try:
                    c.close()
                except Exception:
                    pass
        self.conn = None
        self.last_heartbeat = 0.0

    def shutdown(self) -> None:
        self.close()
        if self.gcs is not None:
            try:
                self.gcs.close()
            except Exception:
                pass
            self.gcs = None

    # ── the loop ────────────────────────────────────────────────────────────

    def poll(self, timeout: float = 0.05) -> List:
        """Read what has arrived. Never raises for link trouble; reopens instead."""
        if self.conn is None:
            if not self.open():
                time.sleep(min(timeout, 0.2))
                return []

        out = []
        try:
            msg = self.conn.recv_match(blocking=True, timeout=timeout)
            while msg is not None:
                self._handle(msg, out)
                msg = self.conn.recv_match(blocking=False)
            self._relay_from_gcs()
            self._housekeeping()
        except Exception as exc:  # a pulled USB cable raises OSError/SerialException from read()
            self._log(f"link error on {self.url}: {exc}; reopening")
            self.close()
        return out

    def _handle(self, msg, out: List) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        now = time.monotonic()
        self._counts[mtype] += 1
        self._last_seen[mtype] = now

        if self.gcs is not None:
            try:
                self.gcs.write(msg.get_msgbuf())
                self.relayed_to_gcs += 1
            except Exception:
                pass

        if mtype == "HEARTBEAT" and msg.get_srcComponent() == self._AUTOPILOT_COMPONENT \
                and msg.type != mavlink.MAV_TYPE_GCS:
            first = self.target_system == 0
            self.target_system = msg.get_srcSystem()
            self.target_component = msg.get_srcComponent()
            self.last_heartbeat = now
            self.autopilot = autopilot_name(msg.autopilot)
            self.vehicle_type = vehicle_type_name(msg.type)
            self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            try:
                self.mode = mavutil.mode_string_v10(msg)
            except Exception:
                self.mode = f"custom {msg.custom_mode}"
            if first:
                self._log(f"autopilot {self.autopilot} ({self.vehicle_type}) "
                          f"sys {self.target_system} comp {self.target_component}, "
                          f"mode {self.mode}, {'ARMED' if self.armed else 'disarmed'}")
                self._next_stream_check = 0.0  # ask for streams right away
        out.append(msg)

    def _relay_from_gcs(self) -> None:
        if self.gcs is None:
            return
        for _ in range(200):  # bounded: a flood must not starve the FCU read
            m = self.gcs.recv_msg()
            if m is None:
                break
            if m.get_type() == "BAD_DATA":
                continue
            with self._send_lock:
                self.conn.write(m.get_msgbuf())
            self.relayed_from_gcs += 1

    def _housekeeping(self) -> None:
        now = time.monotonic()

        if now >= self._next_heartbeat:
            self._next_heartbeat = now + 1.0
            with self._send_lock:
                self.conn.mav.heartbeat_send(
                    mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, mavlink.MAV_STATE_ACTIVE)

        window = now - self._rate_window_start
        if window >= 1.0:
            self._rates = {k: v / window for k, v in self._counts.items()}
            self._counts.clear()
            self._rate_window_start = now

        if self.target_system and now >= self._next_stream_check:
            self._next_stream_check = now + 5.0
            self._request_streams(now)

    def _request_streams(self, now: float) -> None:
        for name, hz in self.streams_hz.items():
            if hz <= 0:
                continue
            measured = self._rates.get(name, 0.0)
            asked_recently = (now - self._last_request.get(name, -1e9)) < 4.0
            if measured >= 0.5 * hz or asked_recently:
                continue
            interval_us = int(1e6 / hz)
            with self._send_lock:
                self.conn.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    _msg_id(name), interval_us, 0, 0, 0, 0, 0)
            self._last_request[name] = now

    # ── commands ────────────────────────────────────────────────────────────

    def manual_control(self, x: int, y: int, z: int, r: int, buttons: int = 0) -> bool:
        """MAVLink MANUAL_CONTROL, -1000..1000 per axis. False if not connected.

        Safe to call from any thread. What the Raspberry Pi's listener.py sent
        through MAVProxy; here it goes straight down the link this object owns.
        """
        conn = self.conn
        if conn is None or not self.connected:
            return False
        clamp = lambda v: max(-1000, min(1000, int(v)))  # noqa: E731
        try:
            with self._send_lock:
                conn.mav.manual_control_send(self.target_system, clamp(x), clamp(y),
                                             clamp(z), clamp(r), int(buttons) & 0xFFFF)
            return True
        except Exception:
            return False

    # ── health ──────────────────────────────────────────────────────────────

    def rates(self) -> Dict[str, float]:
        """Messages per second over the last full second, by type."""
        return dict(self._rates)

    def age(self, mtype: str) -> float:
        """Seconds since `mtype` last arrived; inf if never."""
        t = self._last_seen.get(mtype)
        return float("inf") if t is None else time.monotonic() - t
