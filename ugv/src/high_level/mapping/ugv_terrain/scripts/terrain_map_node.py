#!/usr/bin/env python3
"""The semantic elevation map: LiDAR geometry + the camera's risk, one costmap.

    ros2 launch ugv_terrain terrain.launch.py

    in   /cloud_registered_body             sensor_msgs/PointCloud2 (FAST-LIO2's deskewed scan)
         /ugv/semantics/risk                sensor_msgs/Image 32FC1 (risk_segmentation_node)
         /ugv/semantics/risk/camera_info    its intrinsics, at its size
         TF  odom -> camera_init -> body -> base_link (fastlio2.sh), base_link -> sensors (URDF)
    out  /ugv/terrain/costmap               nav_msgs/OccupancyGrid   0..99 graded, 100 lethal, -1 unknown
         /ugv/terrain/grid_map              grid_map_msgs/GridMap    every layer, for rviz
         /ugv/terrain/cloud                 sensor_msgs/PointCloud2  x y z cost, for rviz without plugins

The costmap is robot-centric (size_m square around base_link) in the map frame
(`odom` by default). Nav2 takes it through a StaticLayer with
map_topic: /ugv/terrain/costmap and trinary_costmap: false — see
docs/semantic_navigation.md.

All GPU work is in ugv_terrain/terrain_map.py; this node is TF and messages.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
import torch
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from ugv_terrain.ros_convert import as_array, cloud_xyz, fill_gridmap, occupancy_data, transform_to_matrix
from ugv_terrain.terrain_map import TerrainConfig, TerrainMap, body_to_optical

try:  # optional: rviz's GridMap view
    from grid_map_msgs.msg import GridMap
    from std_msgs.msg import Float32MultiArray, MultiArrayDimension
except ImportError:  # pragma: no cover
    GridMap = None


class TerrainMapNode(Node):
    def __init__(self) -> None:
        super().__init__("terrain_map_node")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        self.camera_frame = p("camera_frame", "").value
        # The URDF's front_camera_optical_frame is x-forward despite its name;
        # "body" applies the optical rotation here, "optical" trusts the frame.
        self.camera_convention = p("camera_frame_convention", "body").value
        self.tf_timeout = Duration(seconds=p("tf_timeout_s", 0.1).value)
        # base_link above the ground under the tracks: sprocket_diameter / 2 in
        # the URDF. Where a cell with no LiDAR return (water) is assumed to be.
        self.base_height = p("base_height_m", 0.149).value
        device = p("device", "cuda").value
        if device.startswith("cuda") and not torch.cuda.is_available():
            self.get_logger().warn("no CUDA here — running the map on the CPU")
            device = "cpu"

        cfg = TerrainConfig()
        for name in cfg.__dataclass_fields__:
            default = getattr(cfg, name)
            value = p(name, list(default) if isinstance(default, tuple) else default).value
            setattr(cfg, name, tuple(value) if isinstance(default, tuple) else value)
        self.cfg = cfg
        self.map = TerrainMap(cfg, device=device)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self._risk_info: CameraInfo | None = None
        self._lidar_in_base = None
        self._scans = self._sem_updates = 0
        self._t0 = time.monotonic()

        self.create_subscription(PointCloud2, p("cloud_topic", "/cloud_registered_body").value,
                                 self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(Image, p("risk_topic", "/ugv/semantics/risk").value,
                                 self._on_risk, 2)
        self.create_subscription(CameraInfo, p("risk_info_topic", "/ugv/semantics/risk/camera_info").value,
                                 self._on_risk_info, 2)
        self.pub_costmap = self.create_publisher(OccupancyGrid, "/ugv/terrain/costmap", 2)
        self.pub_cloud = self.create_publisher(PointCloud2, "/ugv/terrain/cloud", 2)
        self.pub_gridmap = self.create_publisher(GridMap, "/ugv/terrain/grid_map", 2) if GridMap else None
        self.create_timer(1.0 / p("publish_rate_hz", 5.0).value, self._publish)
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            f"terrain map {cfg.size_m:.0f} m @ {cfg.resolution:.2f} m in {self.map_frame} on {device}")

    def _now(self) -> float:
        return time.monotonic() - self._t0

    def _lookup(self, target: str, source: str, stamp) -> np.ndarray | None:
        try:
            t = self.tf.lookup_transform(target, source, Time.from_msg(stamp), self.tf_timeout)
        except TransformException as exc:
            self.get_logger().warn(f"TF {target} <- {source}: {exc}", throttle_duration_sec=5.0)
            return None
        return transform_to_matrix(t.transform)

    # ── LiDAR ───────────────────────────────────────────────────────────────

    def _on_cloud(self, msg: PointCloud2) -> None:
        T_base_cloud = self._lookup(self.base_frame, msg.header.frame_id, msg.header.stamp)
        T_map_base = self._lookup(self.map_frame, self.base_frame, msg.header.stamp)
        if T_base_cloud is None or T_map_base is None:
            return
        xyz = cloud_xyz(msg)
        pts_base = xyz @ T_base_cloud[:3, :3].T + T_base_cloud[:3, 3]
        self._lidar_in_base = tuple(T_base_cloud[:3, 3])
        self.map.recenter(T_map_base[0, 3], T_map_base[1, 3])
        self.map.integrate_scan(torch.from_numpy(pts_base.astype(np.float32)),
                                torch.from_numpy(T_map_base.astype(np.float32)),
                                self._lidar_in_base, self._now())
        self._scans += 1

    # ── camera ──────────────────────────────────────────────────────────────

    def _on_risk_info(self, msg: CameraInfo) -> None:
        self._risk_info = msg

    def _on_risk(self, msg: Image) -> None:
        info = self._risk_info
        if info is None or msg.encoding != "32FC1":
            return
        if info.width != msg.width or info.height != msg.height:
            return  # intrinsics for a different size; wait for the matching one
        frame = self.camera_frame or msg.header.frame_id
        T_map_cam = self._lookup(self.map_frame, frame, msg.header.stamp)
        if T_map_cam is None:
            return
        T_cam_map = np.linalg.inv(T_map_cam)
        if self.camera_convention == "body":
            T_cam_map = body_to_optical().numpy() @ T_cam_map
        risk = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        T_map_base = self._lookup(self.map_frame, self.base_frame, msg.header.stamp)
        # Unknown cells (water) are projected at the ground under the vehicle.
        ground_z = None if T_map_base is None else float(T_map_base[2, 3]) - self.base_height
        k = info.k
        self._sem_updates += self.map.integrate_semantics(
            torch.from_numpy(np.ascontiguousarray(risk)), (k[0], k[4], k[2], k[5]),
            torch.from_numpy(T_cam_map.astype(np.float32)), self._now(), ground_z=ground_z)

    # ── output ──────────────────────────────────────────────────────────────

    def _publish(self) -> None:
        if self.map._centre_idx is None:
            return
        layers = {k: v.detach().cpu().numpy() for k, v in self.map.compute(self._now()).items()}
        header = Header(frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())
        res, n = self.cfg.resolution, self.map.n
        ox, oy = float(self.map.origin[0]), float(self.map.origin[1])

        occ = OccupancyGrid()
        occ.header = header
        occ.info.resolution = float(res)
        occ.info.width = occ.info.height = n
        occ.info.origin.position.x, occ.info.origin.position.y = ox, oy
        occ.info.origin.orientation.w = 1.0
        occ.data = as_array(occupancy_data(layers["cost"]), "b")
        self.pub_costmap.publish(occ)

        if self.pub_gridmap is not None and self.pub_gridmap.get_subscription_count():
            centre = (ox + n * res / 2.0, oy + n * res / 2.0)
            self.pub_gridmap.publish(fill_gridmap(GridMap, Float32MultiArray, MultiArrayDimension,
                                                  header, layers, res, centre, n))
        if self.pub_cloud.get_subscription_count():
            self.pub_cloud.publish(self._cloud(header, layers))

    def _cloud(self, header, layers) -> PointCloud2:
        X, Y = (t.cpu().numpy() for t in self.map.cell_centres())
        z, c = layers["elevation"], layers["cost"]
        m = np.isfinite(z)
        pts = np.stack([X[m], Y[m], z[m], np.nan_to_num(c[m], nan=-1.0)], axis=1).astype(np.float32)
        msg = PointCloud2(header=header, height=1, width=pts.shape[0], is_bigendian=False,
                          point_step=16, row_step=16 * pts.shape[0], is_dense=True)
        msg.fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, nm in enumerate(("x", "y", "z", "cost"))]
        msg.data = pts.tobytes()
        return msg

    def _report(self) -> None:
        self.get_logger().info(f"{self._scans} scans, {self._sem_updates} semantic cell updates in 5 s",
                               throttle_duration_sec=30.0)
        self._scans = self._sem_updates = 0


def main() -> None:
    rclpy.init()
    node = TerrainMapNode()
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
