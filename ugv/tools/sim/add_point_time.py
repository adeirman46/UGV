#!/usr/bin/env python3
"""Add the per-point `time` field FAST-LIO2 demands, to a simulated cloud.

Gazebo's gpu_lidar publishes x, y, z, intensity, ring. FAST-LIO2's VELO16
handler reads x, y, z, intensity, time, ring — and when `time` is absent PCL
prints "Failed to find match for field 'time'" and then aborts the process with
`free(): invalid size`. Not an exception, not a warning: SIGABRT, and a launch
that reports a dead node with no reason attached.

`time` is the offset of each point from the start of its scan, which the sensor
knows and a renderer does not. It is used for motion compensation: FAST-LIO2
un-skews a sweep taken while the vehicle moved. Here it is RECONSTRUCTED from
the point's azimuth — the scanner sweeps once per revolution, so the angle IS
the time, to the accuracy that matters at 10 Hz.

That is a real approximation and worth being clear about: a gpu_lidar takes its
whole frame at one instant, so the sweep it reports never actually happened over
time. De-skewing against this recovers nothing, because there is no skew. What
it does is let the pipeline run unchanged against the simulator.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField


class AddTime(Node):
    def __init__(self):
        super().__init__("add_point_time")
        self.declare_parameter("input", "/livox/lidar")
        self.declare_parameter("output", "/livox/lidar_timed")
        self.declare_parameter("period", 0.1)          # one sweep, seconds

        src = self.get_parameter("input").value
        dst = self.get_parameter("output").value
        self.period = float(self.get_parameter("period").value)

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(PointCloud2, dst, qos)
        self.create_subscription(PointCloud2, src, self.on_cloud, qos)
        self.get_logger().info(f"{src} -> {dst}, adding a per-point time field")
        self.warned = False

    def on_cloud(self, msg):
        names = [f.name for f in msg.fields]
        if "time" in names:
            self.pub.publish(msg)                       # already has it
            return

        # The incoming layout, read as a structured array so field ORDER and
        # padding do not have to be guessed.
        dt = []
        for f in msg.fields:
            kind = {PointField.FLOAT32: "<f4", PointField.FLOAT64: "<f8",
                    PointField.UINT16: "<u2", PointField.INT16: "<i2",
                    PointField.UINT32: "<u4", PointField.INT32: "<i4",
                    PointField.UINT8: "|u1", PointField.INT8: "|i1"}.get(f.datatype)
            if kind is None:
                if not self.warned:
                    self.get_logger().error(f"unhandled datatype on {f.name}")
                    self.warned = True
                return
            dt.append((f.name, kind, f.offset))
        arr = np.frombuffer(bytes(msg.data), dtype=np.dtype(
            {"names": [d[0] for d in dt],
             "formats": [d[1] for d in dt],
             "offsets": [d[2] for d in dt],
             "itemsize": msg.point_step}))

        n = arr.shape[0]
        out = np.zeros(n, dtype=np.dtype([
            ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
            ("intensity", "<f4"), ("time", "<f4"), ("ring", "<u2")]))
        out["x"] = arr["x"]
        out["y"] = arr["y"]
        out["z"] = arr["z"]
        out["intensity"] = arr["intensity"] if "intensity" in names else 0.0
        out["ring"] = arr["ring"] if "ring" in names else 0

        # Azimuth -> fraction of a sweep -> seconds. atan2 gives -pi..pi; the
        # shift puts the sweep's start at -pi so time runs 0..period.
        az = np.arctan2(out["y"], out["x"])
        out["time"] = ((az + math.pi) / (2.0 * math.pi) * self.period).astype("<f4")

        cloud = PointCloud2()
        cloud.header = msg.header
        cloud.height = 1
        cloud.width = n
        cloud.is_dense = msg.is_dense
        cloud.is_bigendian = False
        cloud.point_step = out.dtype.itemsize
        cloud.row_step = cloud.point_step * n
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
        ]
        cloud.data = out.tobytes()
        self.pub.publish(cloud)


def main():
    rclpy.init()
    try:
        rclpy.spin(AddTime())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
