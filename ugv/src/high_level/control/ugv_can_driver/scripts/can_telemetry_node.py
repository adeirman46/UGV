#!/usr/bin/env python3
"""The chassis CAN bus, on the ROS 2 graph.

    ros2 run ugv_can_driver can_telemetry_node.py --ros-args -p interface:=can0

The vehicle broadcasts its own state continuously — battery, motor speed, motor
current, temperatures, faults — and none of it reaches ROS 2 without something
listening. This listens, decodes and publishes:

    /ugv/battery      sensor_msgs/BatteryState
    /ugv/odom/wheel   nav_msgs/Odometry      from the sprocket speeds
    /diagnostics      the fault levels, in words

RECEIVE ONLY. The tracks are driven through the CUAV V6X -> S.Bus -> Teensy
path, which owns the failsafes (RC override, the command watchdog, S.Bus
loss); a second thing writing to this bus would be a second thing that can
move the vehicle, with none of those rules.

── The wheel odometry is a CROSS-CHECK ─────────────────────────────────────

`/odom/wheel` is NOT what Nav2 uses. FAST-LIO2 is, because tracks slip and a
LiDAR does not. What this is for is catching the failure LiDAR odometry cannot
see: the vehicle is commanded forward, the sprockets are turning, and it is not
moving — a track thrown, or a vehicle bellied out. FAST-LIO2 reports, correctly,
that nothing is moving; only the sprockets say the motors disagree.

The socket is raw SocketCAN, so nothing beyond the standard library is needed.
Bring the interface up first:

    sudo ip link set can0 type can bitrate 250000
    sudo ip link set can0 up
"""

import math
import socket
import struct
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

# ── The protocol, mirrored from ugv_can/protocol.hpp ────────────────────────
#
# The authority is docs/reference/can-communication-protocol.pdf and the C++
# decoder that the firmware uses. This is the same arithmetic in Python; the
# traps it repeats are the ones documented there.
PGN_BMS_1 = 0x0FF28
PGN_BMS_2 = 0x0FE28
PGN_MCU_1 = 0x0F560
PGN_MCU_2 = 0x0FA60

ADDR_BMS = 0xF4

PACK_CURRENT_OFFSET_A = -500.0     # raw 5000 is 0 A; CHARGING IS NEGATIVE
FAULT_NAMES = {0: "none", 1: "SEVERE-stop-now", 2: "fault-50pct-power", 3: "alarm"}


def decode_id(can_id):
    """(priority, pgn, source address) from a 29-bit J1939 identifier."""
    pf = (can_id >> 16) & 0xFF
    ps = (can_id >> 8) & 0xFF
    dp = (can_id >> 24) & 0x01
    # PF < 240 is PDU1 and PS is a DESTINATION, not part of the group; PF >= 240
    # is PDU2 and it is. Getting this backwards makes every addressed message
    # look like a different one per destination.
    pgn = (dp << 16) | (pf << 8) | (ps if pf >= 240 else 0)
    return (can_id >> 26) & 0x07, pgn, can_id & 0xFF


def u16(d, i):
    """Intel byte order: the LOW byte first, as the protocol states globally."""
    return d[i] | (d[i + 1] << 8)


class CanTelemetryNode(Node):
    def __init__(self):
        super().__init__("can_telemetry_node")

        self.declare_parameter("interface", "can0")
        self.declare_parameter("sprocket_pitch_diameter_m", 0.298)
        self.declare_parameter("gear_ratio", 15.0)
        self.declare_parameter("track_gauge_m", 0.60)
        self.declare_parameter("publish_odometry", True)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        g = self.get_parameter
        self.iface = g("interface").value
        self.diameter = float(g("sprocket_pitch_diameter_m").value)
        self.gear = float(g("gear_ratio").value)
        self.gauge = float(g("track_gauge_m").value)
        self.odom_frame = g("odom_frame").value
        self.base_frame = g("base_frame").value

        self.pub_batt = self.create_publisher(BatteryState, "/ugv/battery", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.pub_odom = (self.create_publisher(Odometry, "/ugv/odom/wheel", 10)
                         if bool(g("publish_odometry").value) else None)

        self.state = {}
        self.motors = {}          # source address -> (rpm, gear)
        self.frames = 0
        self.sock = self._open()

        # 4 ms: the busiest message is 50 ms, so this reads every frame with room
        # to spare and never blocks the executor.
        self.create_timer(0.004, self.drain)
        self.create_timer(1.0, self.publish_slow)

    def _open(self):
        try:
            s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.bind((self.iface,))
            s.setblocking(False)
            self.get_logger().info(f"listening on {self.iface} at 250 kbps")
            return s
        except OSError as exc:
            self.get_logger().error(
                f"cannot open {self.iface}: {exc}\n"
                f"  bring it up first:\n"
                f"    sudo ip link set {self.iface} type can bitrate 250000\n"
                f"    sudo ip link set {self.iface} up\n"
                f"  no interface at all? the transceiver may not be wired — "
                f"plug in the USB-CAN adapter (it appears as can0)")
            return None

    def drain(self):
        if self.sock is None:
            return
        for _ in range(64):        # bounded: never spin on a busy bus
            try:
                frame = self.sock.recv(16)
            except (BlockingIOError, OSError):
                return
            can_id, dlc = struct.unpack("=IB3x", frame[:8])
            data = frame[8:8 + dlc]
            if can_id & 0x80000000:            # the extended-frame flag
                self.handle(can_id & 0x1FFFFFFF, data)
            self.frames += 1

    def handle(self, can_id, d):
        _, pgn, sa = decode_id(can_id)
        if len(d) < 8:
            return

        if pgn == PGN_BMS_1 and sa == ADDR_BMS:
            self.state["soc"] = d[1]
            # The offset is what makes charging negative. Dropping it turns a
            # 50 A charge into a 450 A discharge — a plausible number that drives
            # a state-of-charge estimate the wrong way.
            self.state["current_a"] = u16(d, 2) * 0.1 + PACK_CURRENT_OFFSET_A
            self.state["voltage_v"] = u16(d, 4) * 0.1
            self.state["fault_level"] = d[6]
            self.state["fault_code"] = d[7]

        elif pgn == PGN_BMS_2 and sa == ADDR_BMS:
            self.state["cell_max_mv"] = u16(d, 0)
            self.state["cell_min_mv"] = u16(d, 2)
            self.state["temp_max_c"] = d[4] - 40      # offset -40, not 0
            self.state["temp_min_c"] = d[5] - 40

        elif pgn == PGN_MCU_1:
            # ANY source address. The document describes one controller; this
            # vehicle has two motors, and a second one at an undocumented
            # address is data, not noise.
            self.motors[sa] = (u16(d, 2), d[0] & 0x03)

        elif pgn == PGN_MCU_2:
            self.state[f"motor_{sa:02X}_current_a"] = u16(d, 2) * 0.1
            self.state[f"motor_{sa:02X}_temp_c"] = u16(d, 4) * 0.1

    def track_speed(self, rpm, gear):
        """Signed m/s from an UNSIGNED rpm and a gear.

        The controller reports magnitude only, so a vehicle rolling backwards in
        neutral reports a positive number. Applying the sign here means no caller
        can forget to.
        """
        v = math.pi * self.diameter * (rpm / self.gear) / 60.0
        if gear == 2:
            return -v
        if gear == 1:
            return v
        return 0.0

    def publish_slow(self):
        if self.state.get("voltage_v") is not None:
            b = BatteryState()
            b.header.stamp = self.get_clock().now().to_msg()
            b.voltage = float(self.state.get("voltage_v", 0.0))
            b.current = float(self.state.get("current_a", 0.0))
            b.percentage = float(self.state.get("soc", 0)) / 100.0
            b.power_supply_status = (
                BatteryState.POWER_SUPPLY_STATUS_CHARGING
                if b.current < -0.5 else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
            b.present = True
            self.pub_batt.publish(b)

        self.publish_diagnostics()

    def publish_diagnostics(self):
        st = DiagnosticStatus()
        st.name = "chassis CAN"
        st.hardware_id = self.iface

        level = int(self.state.get("fault_level", 0))
        if self.sock is None:
            st.level = DiagnosticStatus.ERROR
            st.message = f"{self.iface} is not open"
        elif self.frames == 0:
            st.level = DiagnosticStatus.ERROR
            st.message = "no frames — is the bus terminated and powered?"
        elif level == 1:
            st.level = DiagnosticStatus.ERROR
            st.message = f"BMS SEVERE fault, code {self.state.get('fault_code')}"
        elif level in (2, 3):
            st.level = DiagnosticStatus.WARN
            st.message = f"BMS {FAULT_NAMES.get(level)}, code {self.state.get('fault_code')}"
        else:
            st.level = DiagnosticStatus.OK
            st.message = f"{len(self.motors)} motor(s), {self.frames} frames"

        spread = None
        if "cell_max_mv" in self.state and "cell_min_mv" in self.state:
            spread = self.state["cell_max_mv"] - self.state["cell_min_mv"]

        st.values = [
            KeyValue(key="frames", value=str(self.frames)),
            KeyValue(key="soc_pct", value=str(self.state.get("soc", "—"))),
            KeyValue(key="pack_v", value=f"{self.state.get('voltage_v', 0):.1f}"),
            KeyValue(key="pack_a", value=f"{self.state.get('current_a', 0):.1f}"),
            KeyValue(key="fault", value=FAULT_NAMES.get(level, "?")),
            KeyValue(key="motors_seen",
                     value=",".join(f"{a:02X}" for a in sorted(self.motors))),
        ]
        # The single most useful number about a pack's health: a growing spread
        # is a cell going bad, long before any fault code appears.
        if spread is not None:
            st.values.append(KeyValue(key="cell_spread_mv", value=str(spread)))

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_diag.publish(arr)

        if self.pub_odom is not None and len(self.motors) >= 1:
            self.publish_wheel_odom()

    def publish_wheel_odom(self):
        addrs = sorted(self.motors)
        speeds = [self.track_speed(*self.motors[a]) for a in addrs]
        if len(speeds) >= 2:
            vl, vr = speeds[0], speeds[1]
        else:
            vl = vr = speeds[0]          # one controller: an aggregate

        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.twist.twist.linear.x = 0.5 * (vl + vr)
        o.twist.twist.angular.z = (vr - vl) / self.gauge if self.gauge > 0 else 0.0
        # NO POSE, and NO TF. This is a velocity cross-check; integrating it
        # would be a second opinion about where the vehicle is, on an edge
        # FAST-LIO2 already owns.
        o.pose.covariance[0] = -1.0      # REP-107: pose is not provided
        self.pub_odom.publish(o)


def main():
    rclpy.init()
    node = CanTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
