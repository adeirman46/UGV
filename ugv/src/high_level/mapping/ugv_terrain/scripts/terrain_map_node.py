#!/usr/bin/env python3
"""Stage D: the semantic elevation map — elevation_mapping_cupy on the GPU,
LiDAR geometry + the camera's risk, one costmap for Nav2.

    ros2 launch ugv_terrain terrain.launch.py

    in   /cloud_registered_body             sensor_msgs/PointCloud2 (FAST-LIO2's deskewed scan)
         /ugv/semantics/risk                sensor_msgs/Image 32FC1 (SAM 3.1 + the VLM's table)
         /ugv/semantics/risk/camera_info    its intrinsics and lens model, at its size
         TF  odom -> camera_init -> body -> base_link (fastlio2.sh), base_link -> sensors (URDF)
         the URDF itself (ugv_description), once at start: the vehicle's extent
             for the self-filter, the hull that hides the ground from the
             camera, and how tall the vehicle is (what is canopy and what is not)
    out  /ugv/terrain/costmap               nav_msgs/OccupancyGrid   0..99 graded, 100 lethal, -1 unknown
         /ugv/terrain/grid_map              grid_map_msgs/GridMap    the layers, for rviz
         /ugv/terrain/cloud                 sensor_msgs/PointCloud2  x y z cost, for rviz without plugins

The map itself is elevation_mapping_cupy's, used as a library — what is its
and what is ours, and why, is in ugv_terrain/emc_map.py. This node is TF and
messages. The costmap is robot-centric (size_m square around base_link) in the
map frame (`odom`); Nav2 takes it through a StaticLayer with
map_topic: /ugv/terrain/costmap and trinary_costmap: false.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from ugv_terrain.cost import CostLimits
from ugv_terrain.emc_map import MapConfig, SemanticElevationMap
from ugv_terrain.projection import body_to_optical
from ugv_terrain.ros_convert import as_array, cloud_xyz, fill_gridmap, occupancy_data, transform_to_matrix
from ugv_terrain.urdf_geometry import VehicleGeometry

try:  # optional: rviz's GridMap view
    from grid_map_msgs.msg import GridMap
    from std_msgs.msg import Float32MultiArray, MultiArrayDimension
except ImportError:  # pragma: no cover
    GridMap = None


def _declare(node: Node, obj) -> None:
    """Every field of a config dataclass is a ROS parameter of the same name."""
    for name, f in obj.__dataclass_fields__.items():
        default = getattr(obj, name)
        if not isinstance(default, (bool, int, float, str, tuple, list)):
            continue
        value = node.declare_parameter(name, list(default) if isinstance(default, tuple) else default).value
        setattr(obj, name, tuple(value) if isinstance(default, tuple) else value)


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
        self.tf_timeout = Duration(seconds=p("tf_timeout_s", 0.2).value)
        # base_link above the ground under the tracks: sprocket_diameter / 2 in
        # the URDF. Where a cell with no LiDAR return (water) is assumed to be.
        self.base_height = p("base_height_m", 0.149).value
        self.gridmap_layers = list(p("gridmap_layers", ["elevation", "risk", "geometric_cost", "cost"]).value)

        cfg = MapConfig()
        _declare(self, cfg)
        _declare(self, cfg.limits)
        self.cfg = cfg
        self.camera_occlusion = p("camera_occlusion", True).value
        self._hull = None
        self._footprint = None
        if p("geometry_from_urdf", True).value:
            self._geometry_from_urdf(p("urdf_path", "").value or None,
                                     p("self_box_margin_m", 0.10).value,
                                     p("canopy_margin_m", 0.15).value)
        try:
            self.map = SemanticElevationMap(cfg)
        except Exception as exc:
            self.get_logger().fatal(f"elevation_mapping_cupy will not start: {exc}")
            raise

        self.tf = Buffer()
        # Its own thread. FAST-LIO2 publishes the scan and the TF for the same
        # instant on two topics, and the scan often lands first; a lookup with a
        # timeout can only wait for the TF if something else is receiving it.
        # On the callback's own thread it waited for nothing and dropped scans
        # ("extrapolation into the future").
        #
        # Its OWN NODE, not this one. tf2_ros's spin_thread adds the node it is
        # given to a second executor, so with `self` that thread ran the scan,
        # risk and publish callbacks too. Each scan whose TF had not arrived
        # parked a thread in the 0.2 s lookup, /tf stopped being drained, and
        # its 100-deep queue stayed full: measured on the vehicle, the buffer
        # sat a constant 9.5 s behind FAST-LIO2 and no scan reached the map.
        # A TF-only node keeps that thread free to receive. No global arguments:
        # the launch's `-r __node:=terrain_map_node` would rename it to this
        # node's name, and its params file would land on it too.
        self._tf_node = rclpy.create_node(
            f"{self.get_name()}_tf", namespace=self.get_namespace(),
            use_global_arguments=False, start_parameter_services=False,
            parameter_overrides=[self.get_parameter("use_sim_time")])
        self.tf_listener = TransformListener(self.tf, self._tf_node, spin_thread=True)
        self._risk_info: CameraInfo | None = None
        self._footprint_done = False
        self._scans = self._sem_updates = self._points = 0
        self._scan_ms = 0.0

        self.create_subscription(PointCloud2, p("cloud_topic", "/cloud_registered_body").value,
                                 self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(Image, p("risk_topic", "/ugv/semantics/risk").value,
                                 self._on_risk, 2)
        self.create_subscription(CameraInfo, p("risk_info_topic", "/ugv/semantics/risk/camera_info").value,
                                 self._on_risk_info, 2)
        # The VLM's preferred surface, mono8 255 = preferred, published right after each risk image with the
        # same header: a risk image waits for its mask (_pending_risk) and the two go into the map together.
        self._pending_risk: Image | None = None
        self._prefs: dict = {}
        self._T_map_base: np.ndarray | None = None
        self._t_clear = 0.0
        self.create_subscription(Image, p("preferred_topic", "/ugv/semantics/preferred").value,
                                 self._on_preferred, 2)
        self.pub_costmap = self.create_publisher(OccupancyGrid, "/ugv/terrain/costmap", 2)
        self.pub_cloud = self.create_publisher(PointCloud2, "/ugv/terrain/cloud", 2)
        self.pub_gridmap = self.create_publisher(GridMap, "/ugv/terrain/grid_map", 2) if GridMap else None
        self.create_timer(1.0 / p("publish_rate_hz", 5.0).value, self._publish)
        # elevation_mapping_cupy's own clocks: variance grows, the time layer ages.
        self.create_timer(1.0 / p("update_variance_hz", 5.0).value, self.map.update_variance)
        self.create_timer(cfg.time_interval, self.map.update_time)
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            f"elevation_mapping_cupy map {cfg.size_m:.0f} m @ {cfg.resolution:.2f} m in {self.map_frame} "
            f"({self.map.n}x{self.map.n} cells, GPU)")

    def _geometry_from_urdf(self, path, margin, canopy_margin) -> None:
        """The self-filter box, the deck that hides the ground from the camera,
        the vehicle's footprint and its height — from the URDF, so the rear
        hoop and the sensors on it are described once. The YAML values stay as
        the fallback."""
        cfg = self.cfg
        try:
            g = VehicleGeometry.from_xacro(path)
        except Exception as exc:  # no xacro, a broken URDF: say so, keep the YAML's numbers
            self.get_logger().warn(f"cannot read the URDF ({exc}); using the self-box in the YAML")
            return
        lo, hi = g.self_box(margin)
        cfg.self_box_min, cfg.self_box_max = tuple(float(v) for v in lo), tuple(float(v) for v in hi)
        top = g.top_height_above_ground()
        # Above the ground of a cell, anything lower than the vehicle's top is
        # something it would hit — a branch at 2 m takes the hoop off.
        cfg.canopy_clearance_m = max(cfg.canopy_clearance_m, top + canopy_margin)
        self.base_height = -g.ground_z()
        hlo, hhi = g.hull_box()
        self._hull = (tuple(float(v) for v in hlo), tuple(float(v) for v in hhi))
        self._footprint = ((float(hlo[0]), float(hlo[1])), (float(hhi[0]), float(hhi[1])))
        self.get_logger().info(
            f"from the URDF: self-box x {lo[0]:+.2f}..{hi[0]:+.2f} y {lo[1]:+.2f}..{hi[1]:+.2f} "
            f"z {lo[2]:+.2f}..{hi[2]:+.2f}; vehicle {top:.2f} m tall -> canopy above "
            f"{cfg.canopy_clearance_m:.2f} m; deck {hhi[2] + self.base_height:.2f} m hides the ground "
            f"from the camera")

    def _lookup(self, target: str, source: str, stamp) -> np.ndarray | None:
        try:
            t = self.tf.lookup_transform(target, source, Time.from_msg(stamp), self.tf_timeout)
        except TransformException as exc:
            self.get_logger().warn(f"TF {target} <- {source}: {exc}", throttle_duration_sec=5.0)
            return None
        return transform_to_matrix(t.transform)

    # ── LiDAR ───────────────────────────────────────────────────────────────

    def _on_cloud(self, msg: PointCloud2) -> None:
        frame = msg.header.frame_id
        T_map_cloud = self._lookup(self.map_frame, frame, msg.header.stamp)
        T_base_cloud = self._lookup(self.base_frame, frame, msg.header.stamp)
        T_map_base = self._lookup(self.map_frame, self.base_frame, msg.header.stamp)
        if T_map_cloud is None or T_base_cloud is None or T_map_base is None:
            return
        t0 = time.monotonic()
        self._T_map_base = T_map_base
        ground_z = float(T_map_base[2, 3]) - self.base_height
        self.map.move_to(T_map_base)
        if not self._footprint_done and self._footprint is not None:
            self.map.init_footprint(T_map_base, *self._footprint, ground_z)
            self._footprint_done = True
        now = time.monotonic()
        if self._footprint is not None and now - self._t_clear >= 0.5:      # twice a second is plenty
            self._t_clear = now
            self.map.clear_footprint(T_map_base, *self._footprint, ground_z)   # what is under it is ground
        self._points += self.map.input_scan(cloud_xyz(msg), T_map_cloud, T_base_cloud, ground_z)
        self._scans += 1
        self._scan_ms += 1000.0 * (time.monotonic() - t0)

    # ── camera ──────────────────────────────────────────────────────────────

    def _on_risk_info(self, msg: CameraInfo) -> None:
        self._risk_info = msg

    @staticmethod
    def _key(msg) -> tuple:
        return (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def _on_risk(self, msg: Image) -> None:
        pref = self._prefs.pop(self._key(msg), None)
        if pref is not None:
            self._fuse_risk(msg, pref)
            return
        if self._pending_risk is not None:       # its mask never came: in alone
            self._fuse_risk(self._pending_risk, None)
        self._pending_risk = msg

    def _on_preferred(self, msg: Image) -> None:
        pr = self._pending_risk
        if pr is not None and self._key(pr) == self._key(msg):
            self._pending_risk = None
            self._fuse_risk(pr, msg)
            return
        self._prefs[self._key(msg)] = msg
        while len(self._prefs) > 4:
            self._prefs.pop(next(iter(self._prefs)))

    def _fuse_risk(self, msg: Image, pref_msg: Image | None) -> None:
        info = self._risk_info
        if info is None or msg.encoding != "32FC1":
            return
        if info.width != msg.width or info.height != msg.height:
            return  # intrinsics for a different size; wait for the matching one
        frame = self.camera_frame or msg.header.frame_id
        T_map_cam = self._lookup(self.map_frame, frame, msg.header.stamp)
        T_map_base = self._lookup(self.map_frame, self.base_frame, msg.header.stamp)
        if T_map_cam is None or T_map_base is None:
            return
        T_cam_map = np.linalg.inv(T_map_cam)
        if self.camera_convention == "body":
            T_cam_map = body_to_optical() @ T_cam_map
        risk = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        # Unknown cells (water) are projected at the ground under the vehicle.
        ground_z = float(T_map_base[2, 3]) - self.base_height
        k = info.k
        occluder = None
        if self.camera_occlusion and self._hull is not None:
            occluder = (np.linalg.inv(T_map_base), *self._hull)
        # The lens as calibrated: a wide-angle IMX900 through a pinhole is
        # metres wrong at the image edges. No coefficients = an ideal pinhole.
        preferred = None
        if pref_msg is not None and pref_msg.encoding == "mono8" and \
                (pref_msg.width, pref_msg.height) == (msg.width, msg.height):
            mono = np.frombuffer(pref_msg.data, dtype=np.uint8).reshape(pref_msg.height, pref_msg.step)
            preferred = (mono[:, :pref_msg.width] >= 128).astype(np.float32)
        self._sem_updates += self.map.input_risk(
            np.ascontiguousarray(risk), (k[0], k[4], k[2], k[5]), info.distortion_model or "plumb_bob",
            list(info.d), T_cam_map, ground_z=ground_z, occluder=occluder, preferred=preferred)

    # ── output ──────────────────────────────────────────────────────────────

    def _publish(self) -> None:
        if self.map.scans == 0:
            return
        robot = (self._T_map_base, *self._footprint) \
            if self._T_map_base is not None and self._footprint is not None else None
        layers = self.map.layers(robot=robot)
        header = Header(frame_id=self.map_frame, stamp=self.get_clock().now().to_msg())
        res, n = self.map.res, self.map.n
        ox, oy = self.map.origin()

        occ = OccupancyGrid()
        occ.header = header
        occ.info.resolution = float(res)
        occ.info.width = occ.info.height = n
        occ.info.origin.position.x, occ.info.origin.position.y = float(ox), float(oy)
        occ.info.origin.orientation.w = 1.0
        occ.data = as_array(occupancy_data(layers["cost"]), "b")
        self.pub_costmap.publish(occ)

        if self.pub_gridmap is not None and self.pub_gridmap.get_subscription_count():
            centre = (ox + n * res / 2.0, oy + n * res / 2.0)
            chosen = {k: layers[k] for k in self.gridmap_layers if k in layers}
            self.pub_gridmap.publish(fill_gridmap(GridMap, Float32MultiArray, MultiArrayDimension,
                                                  header, chosen, res, centre, n))
        if self.pub_cloud.get_subscription_count():
            self.pub_cloud.publish(self._cloud(header, layers, ox, oy, res, n))

    @staticmethod
    def _cloud(header, layers, ox, oy, res, n) -> PointCloud2:
        c = (np.arange(n) + 0.5) * res
        X, Y = np.meshgrid(ox + c, oy + c, indexing="ij")
        z, cost = layers["elevation"], layers["cost"]
        m = np.isfinite(z)
        pts = np.stack([X[m], Y[m], z[m], np.nan_to_num(cost[m], nan=-1.0)], axis=1).astype(np.float32)
        msg = PointCloud2(header=header, height=1, width=pts.shape[0], is_bigendian=False,
                          point_step=16, row_step=16 * pts.shape[0], is_dense=True)
        msg.fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, nm in enumerate(("x", "y", "z", "cost"))]
        msg.data = pts.tobytes()
        return msg

    def _ahead_text(self) -> str:
        f = self.map.on_preferred
        if f is None:
            return "not seen enough to tell preferred"
        on = f >= self.cfg.preferred_on_fraction
        return f"{100 * f:.0f} % preferred ({'on it: the rest costs more' if on else 'off it'})"

    def _report(self) -> None:
        if self._scans:
            self.get_logger().info(
                f"{self._scans} scans ({self._points // max(self._scans, 1)} points kept each, "
                f"{self._scan_ms / self._scans:.1f} ms each), {self._sem_updates} semantic cell "
                f"updates in 5 s; ahead {self._ahead_text()}")
        else:
            self.get_logger().info("no scan reached the map in 5 s (cloud topic? TF?)",
                                   throttle_duration_sec=30.0)
        self._scans = self._sem_updates = self._points = 0
        self._scan_ms = 0.0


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
