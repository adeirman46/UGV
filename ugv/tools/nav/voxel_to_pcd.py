#!/usr/bin/env python3
"""Snapshot the STVL voxel grid to a PCD, beside the .vdb.

STVL's save_grid writes OpenVDB, which is the right format for reloading a grid
into STVL and the wrong one for looking at it: this image ships libopenvdb but
no vdb_print, no vdb_view and no Python bindings, so a .vdb on disk cannot be
opened by anything here.

The grid is also published live, as a PointCloud2 of voxel centres on
/costmap/voxel_grid. Those points ARE the occupied voxels, so writing them to a
PCD gives a file rviz can open through the same pcd_to_pointcloud path as the
LiDAR map — and the two can then be compared in one window, which is the whole
point of keeping both.

This read a MarkerArray from /local_costmap/voxel_grid. STVL publishes neither
that type nor that name — the standalone costmap node is `costmap` in namespace
`costmap` — so every save printed "no voxels to write yet" over a grid that may
well have been full.

    voxel_to_pcd.py /path/without/extension        one snapshot, then exit
    voxel_to_pcd.py /path --every 120              every 120 s until stopped
"""
import argparse
import struct
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

TOPIC = "/costmap/voxel_grid"


def write_pcd(path, pts):
    """Binary PCD. Written by hand because pcl's Python bindings are not here
    and a point cloud is a header and three floats."""
    with open(path, "wb") as f:
        f.write(
            ("# .PCD v0.7 - Point Cloud Data\n"
             "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
             f"WIDTH {len(pts)}\nHEIGHT 1\n"
             "VIEWPOINT 0 0 0 1 0 0 0\n"
             f"POINTS {len(pts)}\nDATA binary\n").encode())
        for x, y, z in pts:
            f.write(struct.pack("<fff", x, y, z))


class Snapshot(Node):
    def __init__(self, out, every):
        super().__init__("voxel_to_pcd")
        self.out = out
        self.every = every
        self.n = 0
        # The grid is published with default (reliable, volatile) QoS by the
        # costmap. Matching it matters: a mismatched subscription connects to
        # nothing and waits forever without saying so.
        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.latest = None
        self.create_subscription(PointCloud2, TOPIC, self.on_grid, qos)
        self.get_logger().info(f"waiting for {TOPIC}")
        if every:
            self.create_timer(float(every), self.save)

    def on_grid(self, msg):
        pts = [(float(x), float(y), float(z)) for x, y, z in
               point_cloud2.read_points(msg, field_names=("x", "y", "z"),
                                        skip_nans=True)]
        self.latest = pts
        if not self.every and pts:
            self.save()
            raise SystemExit(0)

    def save(self):
        if not self.latest:
            self.get_logger().warn("grid is empty — nothing marked yet, nothing saved")
            return
        self.n += 1
        path = f"{self.out}.pcd" if not self.every else f"{self.out}_{self.n:03d}.pcd"
        write_pcd(path, self.latest)
        self.get_logger().info(f"{len(self.latest)} voxels -> {path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", help="output path, without .pcd")
    ap.add_argument("--every", type=float, default=0,
                    help="seconds between snapshots; omit for one and exit")
    ap.add_argument("--timeout", type=float, default=30,
                    help="give up waiting for the grid after this")
    a = ap.parse_args()

    rclpy.init()
    node = Snapshot(a.out, a.every)
    try:
        if a.every:
            rclpy.spin(node)
        else:
            end = node.get_clock().now().nanoseconds + int(a.timeout * 1e9)
            while rclpy.ok() and node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(node, timeout_sec=0.5)
                if node.latest:
                    break
            if not node.latest:
                print(f"  no {TOPIC} within {a.timeout}s", file=sys.stderr)
                return 1
            node.save()
    except (KeyboardInterrupt, SystemExit):
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
