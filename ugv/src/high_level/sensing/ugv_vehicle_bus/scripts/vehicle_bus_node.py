#!/usr/bin/env python3
"""The UGV's dashboard (RS485 display bus, decoded by RE.py) on ROS: speed, gear, battery, mileage, lock / error.

    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py
    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py port:=/dev/ttyUSB1
    ros2 launch ugv_vehicle_bus vehicle_bus.launch.py replay:=<RE_Speed_and_Battery/logs/live_....log>

Publishes /ugv/vehicle/status (std_msgs/String, JSON, `rate_hz`):
    {"bus": "ok", "speed_kmh": 11.0, "gear": "F", "battery_pct": 70, "mileage_km": 35.0,
     "lock": "UNLOCK", "error": null, "radar": "Radar OFF", "age_s": 0.1, "port": "/dev/ttyUSB0", ...}
A value the dashboard has not refreshed for `stale_s` (the speed) or `slow_stale_s` (the rest) is null. "bus" says why there is nothing:
silent (adapter open, no bytes: UGV off? wires?), no data (bytes but no dashboard frames), no adapter.

The adapter (USB485, CH340, 115200 8N1) is the only /dev/ttyUSB* unless `port` says otherwise; unplugged or
missing, it is tried again every 2 s. ONE PROGRAM PER ADAPTER: not with stream.sh or speed_to_teensy.py.
"""

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from ugv_vehicle_bus.bus import BusReader, load_re


class VehicleBusNode(Node):
    def __init__(self):
        super().__init__("vehicle_bus_node")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        port, invert = p("port", ""), p("invert", "auto")
        replay, replay_rate, replay_loop = p("replay", ""), float(p("replay_rate", 1.0)), bool(p("replay_loop", True))
        log_dir, re_dir = p("log_dir", ""), p("re_dir", "")
        self.stale_s, rate = float(p("stale_s", 3.0)), float(p("rate_hz", 5.0))
        self.slow_stale_s = float(p("slow_stale_s", 10.0))

        RE = load_re(re_dir)
        self.reader = BusReader(RE, port=port, invert=invert, replay=replay, replay_rate=replay_rate,
                                replay_loop=replay_loop, log_dir=log_dir, on_event=self.get_logger().info)
        self.pub = self.create_publisher(String, "/ugv/vehicle/status", 10)
        self.last = {"bus": None, "error": None, "lock": None}
        self.reader.start()
        self.create_timer(1.0 / max(rate, 0.5), self.tick)

    def tick(self):
        st = self.reader.snapshot(self.stale_s, self.slow_stale_s)
        self.pub.publish(String(data=json.dumps(st)))
        # say it once when something changes, not every tick
        if st["bus"] != self.last["bus"]:
            # two call sites: rclpy refuses one that changes severity between calls
            text = f"RS485 bus: {st['bus']}" + (f" ({st['port']})" if st["port"] else "")
            if st["bus"] in ("ok", "replay", "starting"):
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
        if st["error"] and st["error"] != self.last["error"]:
            self.get_logger().warn(f"the UGV's dashboard shows {st['error']}")
        elif st["lock"] == "LOCK" and self.last["lock"] != "LOCK":
            self.get_logger().warn("the UGV's dashboard shows LOCK")
        self.last = {k: st[k] for k in self.last}

    def destroy_node(self):
        self.reader.stop()
        super().destroy_node()


def main():
    rclpy.init()
    node = VehicleBusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
