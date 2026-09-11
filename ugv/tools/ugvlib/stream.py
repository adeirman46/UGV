"""Reading the vehicle over ROS 2, once, for everything that needs it.

The dashboard, the IMU window and the map window all want the same data. This is
the one place that subscribes — a second copy is a second thing to update when a
topic moves, and the copy that does not get updated is the one that silently
reports a stale field as a live one.

The board publishes these directly over micro-ROS; there is no bridge node in
between. `./scripts/run/module/uros.sh` runs the agent that puts them on the graph.
"""

import math
import sys
import threading
import traceback
import time
from collections import deque

#: Everything the vehicle publishes, and the type each one carries. Kept here so
#: a topic rename is one edit rather than three.
TOPICS = {
    "imu": ("/ugv/imu/data", "sensor_msgs/msg/Imu"),
    "fix": ("/ugv/gnss/fix", "sensor_msgs/msg/NavSatFix"),
    "odom": ("/ugv/odom/fused", "nav_msgs/msg/Odometry"),
    "diag": ("/diagnostics", "diagnostic_msgs/msg/DiagnosticArray"),
    "events": ("/ugv/events", "std_msgs/msg/String"),
    # The EKF's answer, back in latitude and longitude. navsat_transform
    # publishes it when publish_filtered_gps is on. /odometry/filtered is metres
    # from an arbitrary origin and cannot be drawn on a map without it.
    "filtered": ("/gps/filtered", "sensor_msgs/msg/NavSatFix"),
}

#: The NMEA quality digit, as the receiver reports it and the diagnostics carry it.
QUALITY = {
    0: ("no fix", "bad"),
    1: ("GPS", "ok"),
    2: ("DGPS", "ok"),
    3: ("PPS", "ok"),
    4: ("RTK FIXED", "good"),
    5: ("RTK float", "ok"),
    6: ("dead reckoning", "warn"),
}


def _level(v):
    """DiagnosticStatus.level as an int.

    It is declared `byte` in the .msg, and rclpy hands a `byte` field over as
    PYTHON BYTES, not an int. Comparing it to a number therefore raises
    TypeError — inside a subscription callback, where it propagates out of
    spin_once and takes the whole reader down.
    """
    if isinstance(v, (bytes, bytearray)):
        return int.from_bytes(v, "big") if v else 0
    return int(v)


def num(d, key, default=None):
    """A field as a float. ABSENT IS NOT ZERO — it returns the default, so a
    missing reading never renders as a measured one."""
    v = d.get(key, "")
    if v == "" or v is None:
        return default
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


class Rate:
    """Arrivals per second over a sliding window.

    A window rather than an exponential average, because the question is "is it
    delivering", and an EWMA smooths a two-second gap into a slightly low number
    instead of showing it.
    """

    def __init__(self, window=3.0):
        self.window = window
        self.stamps = deque()

    def tick(self):
        now = time.monotonic()
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.popleft()

    def hz(self):
        if len(self.stamps) < 2:
            return 0.0
        if time.monotonic() - self.stamps[-1] > self.window:
            return 0.0          # dead reads zero, not "the last healthy rate"
        span = self.stamps[-1] - self.stamps[0]
        return (len(self.stamps) - 1) / span if span > 0 else 0.0


class BoardReader:
    """Subscribes to the vehicle's topics; hands out the latest of each.

    Spins rclpy on a background thread so a GUI repaint never waits on the
    network, and takes a lock around the snapshot so a repaint cannot catch a
    half-updated reading — drawing a position from one message with the accuracy
    from another.

    The dicts it hands out are keyed the way the drawing code expects, which is
    why the GUIs did not have to change when the transport did.
    """

    def __init__(self, node_name="ugv_viewer"):
        self.imu = {}
        self.gns = {}
        self.fus = {}
        self.fused = {}
        self.sta = {}
        self.events = deque(maxlen=32)
        self.rate = {k: Rate() for k in ("imu", "fix", "odom", "diag")}
        self.ok_lines = 0
        self.bad_lines = 0        # kept for the dashboard's link line; always 0
        self.callback_errors = 0
        self.last_any = 0.0
        self._node_name = node_name
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._node = None

    # ── Lifecycle ──────────────────────────────────────────────────────────

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        """Stop the spin thread and let it tear its own node down.

        The node must be destroyed on the THREAD THAT CREATED IT. Destroying it
        from the GUI thread while the spin loop is still inside spin_once() is
        what produced `terminate called without an active exception` and a core
        dump on every close — the crash came after the window was already gone,
        so it looked like it had nothing to do with the GUI.
        """
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def silent_for(self):
        return time.monotonic() - self.last_any if self.last_any else 1e9

    def snapshot(self):
        with self._lock:
            return (dict(self.imu), dict(self.gns), dict(self.fus), dict(self.sta))

    # ── ROS ────────────────────────────────────────────────────────────────

    def _run(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                               QoSProfile, QoSReliabilityPolicy)
        from sensor_msgs.msg import Imu, NavSatFix
        from std_msgs.msg import String

        if not rclpy.ok():
            rclpy.init()

        # BEST EFFORT, to match the publishers. A reliable subscriber and a
        # best-effort publisher are INCOMPATIBLE in ROS 2 — they simply never
        # connect, with no error anywhere. It is the single most common reason a
        # topic that `ros2 topic list` shows delivers nothing.
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        node = Node(self._node_name)
        self._node = node
        node.create_subscription(Imu, TOPICS["imu"][0], self._on_imu, sensor_qos)
        node.create_subscription(NavSatFix, TOPICS["fix"][0], self._on_fix, sensor_qos)
        # Fused, when something is publishing it. Absent on a raw board, which
        # is why nothing depends on it arriving.
        node.create_subscription(NavSatFix, TOPICS["filtered"][0],
                                 self._on_filtered, sensor_qos)
        node.create_subscription(Odometry, TOPICS["odom"][0], self._on_odom, sensor_qos)
        node.create_subscription(DiagnosticArray, TOPICS["diag"][0], self._on_diag, 10)
        node.create_subscription(String, TOPICS["events"][0], self._on_event, 10)

        # A bug in ONE callback must not end the stream. It used to: any
        # exception propagated out of spin_once, was swallowed whole, and the
        # thread exited — so every window showed "NO DATA" for a live topic,
        # with nothing printed anywhere to say why. Report it once, per
        # callback, and keep reading the other sensors.
        complained = set()
        try:
            while not self._stop.is_set() and rclpy.ok():
                try:
                    rclpy.spin_once(node, timeout_sec=0.05)
                except Exception as exc:
                    if self._stop.is_set() or not rclpy.ok():
                        break        # a normal shutdown, not a fault
                    key = f"{type(exc).__name__}: {exc}"
                    if key not in complained:
                        complained.add(key)
                        print(f"ugv: a sensor callback failed: {key}",
                              file=sys.stderr)
                        traceback.print_exc()
                    self.callback_errors += 1
        except Exception:
            # Ctrl-C reaches rclpy first and it raises ExternalShutdownException
            # out of spin_once. Uncaught, that prints a traceback from a
            # BACKGROUND thread after the window has already gone — which reads
            # like a crash rather than the interrupt the user asked for.
            pass
        finally:
            # Same thread that created it. See stop().
            try:
                node.destroy_node()
            except Exception:
                pass
            self._node = None

    # ── Callbacks ──────────────────────────────────────────────────────────

    def _touch(self, key):
        self.rate[key].tick()
        self.last_any = time.monotonic()
        self.ok_lines += 1

    def _on_imu(self, m):
        with self._lock:
            self._touch("imu")
            q = m.orientation
            self.imu = {
                "ax": m.linear_acceleration.x,
                "ay": m.linear_acceleration.y,
                "az": m.linear_acceleration.z,
                "gx": m.angular_velocity.x,
                "gy": m.angular_velocity.y,
                "gz": m.angular_velocity.z,
                "qw": q.w, "qx": q.x, "qy": q.y, "qz": q.z,
                "stamp_ms": m.header.stamp.sec * 1000 + m.header.stamp.nanosec // 1000000,
            }

    def _on_fix(self, m):
        with self._lock:
            self._touch("fix")
            # NavSatStatus: -1 is NO_FIX. The quality digit itself comes from
            # diagnostics; this only has to say fix or no fix.
            quality = 0 if m.status.status < 0 else 1
            var = m.position_covariance[0]
            self.gns = {
                "lat": m.latitude,
                "lon": m.longitude,
                "alt": m.altitude,
                # sqrt of the variance the board put there, which is the
                # receiver's own accuracy figure.
                "accuracy": math.sqrt(var) if var > 0 else "",
                "quality": self.gns.get("quality", quality),
                "sats": self.gns.get("sats", ""),
                "utc": _stamp_to_utc(m.header.stamp),
            }

    def _on_filtered(self, m):
        """The EKF's position. Kept SEPARATE from the raw fix on purpose.

        Overwriting one with the other would make it impossible to see what the
        filter is doing — and the whole reason to look at this window is to
        compare the two: a fused track that wanders away from the fixes is a
        filter problem, one that follows every jump is a filter doing nothing.
        """
        with self._lock:
            self._touch("fix")
            var = m.position_covariance[0]
            self.fused = {
                "lat": m.latitude,
                "lon": m.longitude,
                "alt": m.altitude,
                "accuracy": math.sqrt(var) if var > 0 else "",
                "utc": _stamp_to_utc(m.header.stamp),
            }

    def _on_odom(self, m):
        with self._lock:
            self._touch("odom")
            q = m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            var = m.pose.covariance[0]
            self.fus = {
                # The board sends the fused position in the fix message and the
                # attitude here; the map wants both, so the last known position
                # is carried forward rather than dropped.
                "lat": self.gns.get("lat", ""),
                "lon": self.gns.get("lon", ""),
                "speed": m.twist.twist.linear.x,
                # Back to compass degrees, which is what a heading rose reads.
                "heading": (90.0 - math.degrees(yaw)) % 360.0,
                "sigma": math.sqrt(var) if var > 0 else "",
            }

    def _on_diag(self, m):
        with self._lock:
            self._touch("diag")
            for st in m.status:
                if "ugv_mcu" not in st.name:
                    continue
                kv = {v.key: v.value for v in st.values}
                self.sta = {
                    "imu_hz": kv.get("imu_hz", ""),
                    "imu_bad": kv.get("imu_bad", ""),
                    "gnss_hz": kv.get("gnss_hz", ""),
                    "gnss_quality": kv.get("gnss_quality", ""),
                    "filter": kv.get("filter", ""),
                    "estop": "1" if _level(st.level) >= 2 else "0",
                    "estop_src": kv.get("estop_src", ""),
                    "loop_max_ms": kv.get("loop_max_ms", ""),
                    "fw": kv.get("firmware", ""),
                    "proto": "ros2",
                    "vbat": "",
                    "cmd_age_ms": "",
                    "stamp_ms": m.header.stamp.sec * 1000,
                }
                # The quality digit only exists here; carry it into the fix so
                # the map can colour by it.
                if kv.get("gnss_quality"):
                    self.gns["quality"] = kv["gnss_quality"]

    def _on_event(self, m):
        with self._lock:
            self.events.append(("event", m.data))


def _stamp_to_utc(stamp):
    import datetime
    try:
        return datetime.datetime.utcfromtimestamp(stamp.sec).strftime(
            "%Y-%m-%dT%H:%M:%SZ")
    except (ValueError, OSError, OverflowError):
        return ""


def quaternion_to_euler(qw, qx, qy, qz):
    """(roll, pitch, yaw) in radians, ZYX convention, from a unit quaternion.

    Pitch is CLAMPED before asin. A quaternion that arrives very slightly
    denormalised makes the argument exceed 1.0, and asin then raises instead of
    returning 90 degrees — turning a crash at the top of a climb into the right
    answer.
    """
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw
