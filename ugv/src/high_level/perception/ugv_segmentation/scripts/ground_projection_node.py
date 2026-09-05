#!/usr/bin/env python3
"""Node 5 — the mask, projected onto the ground.

In:  `sensor_msgs/Image` mono8 from Node 4. 0 drivable, 255 obstacle.
Out: `sensor_msgs/PointCloud2` of the obstacle cells, in `base_link`.

A POINT CLOUD, not an OccupancyGrid, because Nav2's ObstacleLayer consumes
clouds. A grid would need a different plugin, and the cloud carries only the
cells the camera calls lethal — which is a fraction of the image.

── The projection ──────────────────────────────────────────────────────────

FLAT GROUND. No extrinsic calibration to the LiDAR: the camera's height and
pitch above a level surface are enough to turn a pixel row into a distance.
Each row of the image corresponds to a ray leaving the camera at a known angle;
where that ray meets z = 0 is where the pixel is.

    range = h / tan(pitch_down + row_angle)

That is exact for level ground and wrong on a slope — which is why `max_range_m`
exists. Beyond about 12 m a single pixel row covers metres of ground and the
answer stops meaning anything, well before the flat-ground assumption is the
limiting error.

The LiDAR sees the slope. This layer is for what the LiDAR cannot see: a
painted line, wet mud, a drop with no vertical face.
"""

import math
import struct
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import Image, PointCloud2, PointField


def sensor_qos(depth=1):
    return QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                      history=QoSHistoryPolicy.KEEP_LAST, depth=depth,
                      durability=QoSDurabilityPolicy.VOLATILE)


class GroundProjectionNode(Node):
    def __init__(self):
        super().__init__("ground_projection_node")

        self.declare_parameter("mask_topic", "/ugv/segmentation/mask")
        self.declare_parameter("cloud_topic", "/camera_costmap_layer")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("camera_height_m", 0.85)
        self.declare_parameter("camera_pitch_deg", -12.0)
        self.declare_parameter("horizontal_fov_deg", 78.0)
        self.declare_parameter("min_range_m", 0.5)
        self.declare_parameter("max_range_m", 12.0)
        self.declare_parameter("cloud_stride", 4)

        g = self.get_parameter
        self.base_frame = g("base_frame").value
        self.h = float(g("camera_height_m").value)
        self.pitch = math.radians(float(g("camera_pitch_deg").value))
        self.hfov = math.radians(float(g("horizontal_fov_deg").value))
        self.min_range = float(g("min_range_m").value)
        self.max_range = float(g("max_range_m").value)
        self.stride = max(1, int(g("cloud_stride").value))

        self.lut = None            # (rows, cols) -> (x, y), built once
        self.lut_shape = None

        self.pub = self.create_publisher(PointCloud2, g("cloud_topic").value,
                                         sensor_qos())
        self.create_subscription(Image, g("mask_topic").value, self.on_mask,
                                 sensor_qos())

        self.get_logger().info(
            f"h={self.h:.2f} m  pitch={math.degrees(self.pitch):.1f} deg  "
            f"range={self.min_range:.1f}..{self.max_range:.1f} m")

    def build_lut(self, height, width):
        """Pixel -> ground point, precomputed.

        The geometry does not change between frames, so computing it per frame
        would be the same arithmetic thirty times a second for no reason. Rows
        beyond `max_range` — and rows above the horizon, which never meet the
        ground at all — are marked NaN here and dropped once.
        """
        vfov = 2.0 * math.atan(math.tan(self.hfov / 2.0) * height / width)
        rows = np.arange(height)[:, None]
        cols = np.arange(width)[None, :]

        # Angle below the optical axis for each row; + is downwards.
        row_angle = (rows / (height - 1.0) - 0.5) * vfov
        depression = -self.pitch + row_angle

        with np.errstate(divide="ignore", invalid="ignore"):
            # A ray at or above the horizon never meets z=0: tan <= 0 gives a
            # negative or infinite range, which the mask below drops.
            x = self.h / np.tan(depression)

        col_angle = (cols / (width - 1.0) - 0.5) * self.hfov
        y = -x * np.tan(col_angle)      # + y is LEFT, REP-103

        valid = (np.isfinite(x) & (x > self.min_range) & (x < self.max_range))
        x = np.where(valid, x, np.nan)
        y = np.where(valid, y, np.nan)
        self.lut = (np.broadcast_to(x, (height, width)).copy(),
                    np.broadcast_to(y, (height, width)).copy())
        self.lut_shape = (height, width)

    def on_mask(self, msg):
        if msg.encoding != "mono8":
            return
        mask = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)

        if self.lut_shape != (msg.height, msg.width):
            self.build_lut(msg.height, msg.width)

        sub = mask[::self.stride, ::self.stride]
        xs = self.lut[0][::self.stride, ::self.stride]
        ys = self.lut[1][::self.stride, ::self.stride]

        sel = (sub > 127) & np.isfinite(xs)
        x = xs[sel].astype(np.float32)
        y = ys[sel].astype(np.float32)
        # A little above the ground plane, so the costmap's own
        # min_obstacle_height does not filter the whole layer away.
        z = np.full(x.shape, 0.15, np.float32)

        self.pub.publish(self._cloud(msg.header.stamp, x, y, z))

    def _cloud(self, stamp, x, y, z):
        cloud = PointCloud2()
        cloud.header.stamp = stamp        # the CAMERA's, carried through
        cloud.header.frame_id = self.base_frame
        cloud.height = 1
        cloud.width = int(x.size)
        cloud.is_dense = True
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.data = np.stack([x, y, z], axis=1).astype(np.float32).tobytes()
        return cloud


def main():
    rclpy.init()
    node = GroundProjectionNode()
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
