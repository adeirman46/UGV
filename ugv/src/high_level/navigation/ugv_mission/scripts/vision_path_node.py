#!/usr/bin/env python3
"""Vision navigation: the road in the camera image -> the path the vehicle drives.

    in   /ugv/cam/front/image_raw/compressed every camera frame (10 fps): the road found in each (below)
         /ugv/semantics/preferred            sensor_msgs/Image mono8, 255 = the surface the VLM prefers (road)
         /ugv/semantics/risk                 sensor_msgs/Image 32FC1, 0..1 (>= block_risk off the road: blocks)
         /ugv/semantics/risk/camera_info     the intrinsics at the masks' size
         /ugv/mission/follow_path            nav_msgs/Path: the GPS/OSM route ahead (only for the goal direction)
         /ugv/terrain/costmap                nav_msgs/OccupancyGrid in odom: its lethal cells (the LiDAR's
                                             obstacles, steps, slopes) are where the path must not go
         /ugv/semantics/overlay/compressed   SAM's overlay, to draw the path on
         TF  odom <- base_footprint <- the camera's optical frame
    out  /ugv/vision/path                    nav_msgs/Path in odom: down the middle of the road, ~14 m
         /ugv/vision/road                    nav_msgs/OccupancyGrid: the road memory (white road, black blocked)
         /ugv/vision/status                  std_msgs/String JSON: why the path ends, how old the mask is
         /ugv/vision/overlay/compressed      the live camera frame: the drivable road (green), the path planned
                                             in it (red, like ROAM), its end; insets: SAM, preferred, cost
         /ugv/vision/bev/compressed          the same from above: road, obstacles, the vehicle, the path

The path is planned in the image itself, like ROAM (planner: image): SAM 3.1 (1-2 masks a second, the frame each
came from) teaches a colour model what the road looks like now (RoadColorModel); that finds the road in EVERY
camera frame in ~5 ms (drivable_mask); with SAM's risk and the LiDAR's obstacles it makes a cost image, and the
cheapest way through it from the bottom of the image to the road nearest the goal is the path (ImagePlanner), put
on the ground only then. 2026-12-14: the window showed SAM's frame up to 2 minutes old ("frame vision lambat").

Each mask is also put on the ground with the camera's geometry alone (ugv_mission/vision_path.py: flat ground,
inverse perspective mapping) and into a rolling road memory in the odom frame; 10 times a second the path is
traced from where the vehicle is now, so it stays smooth between SAM's 1-2 masks a second. The mission node
(follow_source: vision) gives this path to the controller instead of the GPS route while it is fresh.
Drivable = the camera's road AND free of the LiDAR's obstacles: the path goes round what the LiDAR mapped when
there is room, and ends before it when there is not (2026-12-13: it ran through a parked truck).
"""

from __future__ import annotations

import json
import math
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ugv_mission.subgoal import blend_onto
from ugv_mission.vision_path import (GroundProjector, ImagePlanner, ObstacleGrid, PathParams, RoadColorModel,
                                     RoadMemory, _grow, _outline_hits, _resample, centerline, corridors,
                                     drivable_mask, free_way, goal_along, ground_to_pixel, lidar_ground_split,
                                     points_to_pixel, render_bev, scan_obstacles, straight_path, above_horizon,
                                     route_direction_goal, vegetation_mask, road_is_paved, height_cost,
                                     PathArbiter, ShareWatch, band_share, path_length, trim_to_vehicle)

YELLOW, RED, ORANGE, BLUE, WHITE = (0, 220, 255), (40, 40, 220), (0, 140, 255), (255, 160, 40), (235, 235, 235)
ROAM_RED = (30, 30, 235)                                               # BGR: the path planned in the image
CYAN, MAGENTA, LIME = (255, 230, 0), (255, 60, 255), (80, 235, 170)   # BGR: camera path, LiDAR way out, drivable


def _rot(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _image(msg: Image, dtype, channels: int = 1) -> np.ndarray:
    a = np.frombuffer(bytes(msg.data), dtype=dtype)
    per_row = msg.step // np.dtype(dtype).itemsize
    return a.reshape(msg.height, per_row)[:, :msg.width * channels]


class VisionPathNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_path_node")
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.odom_frame = p("odom_frame", "odom")
        self.ground_frame = p("ground_frame", "base_footprint")
        self.stride = int(p("stride", 4))
        self.x_max = float(p("x_max_m", 16.0))
        self.block_risk = float(p("block_risk", 0.9))
        self.goal_ahead = float(p("goal_ahead_m", 15.0))
        self.goal_mode = p("goal_mode", "direction")       # direction: the route's own; point: to a GPS point
        self.goal_deadband = float(p("goal_deadband_deg", 15.0))
        self.max_mask_age = float(p("max_mask_age_s", 3.0))
        # The URDF's front_camera_optical_frame is x-forward despite its name (ugv_terrain/projection.py):
        # "auto" tells from the transform (the frame's x or its z pointing ahead), "body" / "optical" force it.
        self.convention = p("camera_convention", "auto")
        self.prm = PathParams(
            length_m=float(p("length_m", 14.0)), min_width_m=float(p("min_width_m", 1.9)),
            wide_m=float(p("wide_m", 7.0)), edge_m=float(p("edge_m", 1.1)),
            min_turn_radius_m=float(p("min_turn_radius_m", 3.4)), blind_m=float(p("blind_m", 4.0)),
            aim_m=float(p("aim_m", 2.5)), goal_weight=float(p("goal_weight", 1.0)),
            half_width_m=float(p("half_width_m", 0.79)), half_length_m=float(p("half_length_m", 1.29)),
            look_m=float(p("look_m", 5.0)))
        # The LiDAR's obstacles: the terrain costmap's cells at or above obstacle_lethal, grown by the margin.
        self.lethal = int(p("obstacle_lethal", 100))
        self.margin = float(p("obstacle_margin_m", 0.25))
        self.max_costmap_age = float(p("max_costmap_age_s", 2.0))
        # Where the obstacles come from: "scan" = the LiDAR's last scan_window_s of points only (no memory,
        # nothing left behind; 2026-12-13 the terrain map's ring round the hull walled the vehicle in);
        # "costmap" = the terrain costmap's lethal cells (as before).
        self.obstacle_source = p("obstacle_source", "scan")
        self.scan_window = float(p("scan_window_s", 0.3))
        self.obs_min_h = float(p("obstacle_min_h_m", 0.22))     # it climbs ~0.2 m (the VLM prompt): higher is a step
        self.obs_max_h = float(p("obstacle_max_h_m", 2.05))
        self.side_pad = float(p("hull_side_pad_m", 0.35))
        self.max_slope = float(p("max_slope", 0.47))          # rise / run it cannot climb (25 deg): hard; below, the height cost
        # A LiDAR obstacle counts only if the camera does not see low-risk ground there, or it is tall
        # (_camera_vetted; "LiDAR only for what matters": grass on the verge, wet-road noise, road edges are not).
        self.confirm = bool(p("lidar_confirm_by_camera", True))
        self.confirm_risk = float(p("confirm_risk", 0.5))
        self.confirm_tall = float(p("confirm_tall_m", 1.2))
        self.vetted = 0
        self.cam_frame = None
        self.scans = deque()             # (monotonic time, (N, 3) points in odom)
        self.t_scan_rx = 0.0
        self.obstacles_used = None       # the ObstacleGrid of the last path
        self.ground_z = 0.0
        # The camera looks ahead only; the LiDAR all round. When the camera's path is shorter than min_path_m
        # (blocked, no road seen, camera down) or heads more than away_deg from the GPS goal, the way out is the
        # LiDAR's: the free direction all round (turning on the spot first if it is to the side or behind).
        self.min_path = float(p("min_path_m", 4.0))
        self.away = math.radians(float(p("away_deg", 100.0)))
        self.free_min = float(p("free_min_m", 5.0))
        self.free_max = float(p("free_max_m", 8.0))
        self.free_seen = float(p("free_min_seen", 0.6))
        self.pivot_deg = float(p("pivot_deg", 35.0))
        self.prev_free = None            # the LiDAR way chosen last (odom yaw): kept while it holds
        # Through a bad moment the camera's road is kept (2026-12-14: 22 switches camera <-> GPS route in 10 min,
        # each a brake and a jump): no usable camera path this tick -> its last usable one, from where the vehicle
        # is, cut at the LiDAR's obstacles now, for camera_hold_s; the GPS route / the LiDAR's way out only after
        # fallback_after_s without one, and back to the camera after camera_return_s of usable ones (PathArbiter).
        self.arb = PathArbiter(hold_s=float(p("camera_hold_s", 3.0)),
                               fallback_after_s=float(p("fallback_after_s", 2.0)),
                               return_s=float(p("camera_return_s", 0.6)))
        self.hold_off = float(p("hold_max_off_m", 1.5))
        # A frame / mask whose road suddenly shrinks below bad_frame_drop x the usual share ahead is left out
        # (road memory, lessons, plan); bad_frame_max_skip in a row at most (then it is the scene: ShareWatch).
        drop, skip = float(p("bad_frame_drop", 0.4)), int(p("bad_frame_max_skip", 2))
        self.fast_watch = ShareWatch(drop=drop, max_skip=skip)
        self.mask_watch = ShareWatch(drop=drop, max_skip=skip)
        self.masks_empty = 0
        self.mem = RoadMemory(res=float(p("res_m", 0.25)), size_m=float(p("memory_m", 60.0)),
                              alpha=float(p("alpha", 0.6)))
        # The road in every camera frame (SAM teaches, a colour model follows) and the path planned in the image.
        self.planner_kind = p("planner", "image")          # "image" (ROAM-style) | "centerline" (on the ground)
        self.fast_w = int(p("fast_width", 320))
        self.plan_w = int(p("plan_width", 96))
        self.fast_thr = float(p("fast_threshold", 0.5))
        self.fast_alpha = float(p("fast_alpha", 0.3))
        self.plan_period = 1.0 / float(p("plan_rate_hz", 5.0))
        self.overlay_period = 1.0 / float(p("overlay_rate_hz", 5.0))
        self.overlay_w = int(p("overlay_width", 960))
        self.overlay_text = bool(p("overlay_text", False))
        self.far_m = float(p("far_m", 14.0))
        self.w_pref = float(p("w_pref", 4.0))
        self.w_risk = float(p("w_risk", 4.0))
        self.max_frame_age = float(p("max_frame_age_s", 1.0))
        # First choice: the vehicle-wide corridor towards the GPS waypoint that fits (a trapezoid in the image);
        # the ROAM path through the cost image only where none does (a narrow, winding road).
        self.corr_half = float(p("corridor_half_m", 1.1))
        self.corr_min = float(p("corridor_min_m", 6.0))
        self.corr_road = float(p("corridor_road_min", 0.85))
        self.prev_heading = None
        # The road model's teachers: the LiDAR every planned frame (its ground points = road, its obstacles = not;
        # 2026-12-14 SAM found the road in a third of the frames only, the LiDAR the ground in all) and SAM when it
        # labels something (low risk or preferred = road, a hazard = not; unlabelled ground teaches nothing).
        self.lidar_keep = float(p("lidar_teach_keep", 0.85))
        # The path is the camera's: its road (the model the LiDAR helped teach) and the road memory decide it.
        # lidar_in_path true also lets the LiDAR's obstacle points (drawn into the image), its free ground and its
        # hits steer the corridor and the ROAM path; 2026-12-14 that made it jump ("segmentasi itu bagus, jgn
        # ngefusion dengan bobot lidar yang besar"): sparse points on branches and far vehicles ended the straight
        # corridor in 1 of 5 frames. Either way the LiDAR stops the path at what is in the vehicle's way (the tick)
        # and finds the way out when the camera's path is blocked.
        self.lidar_in_path = bool(p("lidar_in_path", False))
        self.lidar_obstacles_in_path = bool(p("lidar_obstacles_in_path", True))
        self.drive_risk = float(p("drivable_risk", 0.4))
        # What "road" is: preferred = the surface the VLM / SAN name as the one to keep to (the paved road), and
        # every other labelled region (grass, trees, ...) is NOT road; low_risk = anything of low risk (grass
        # too: 2026-12-14 the lawn read green and the vehicle left the road, "tidak dapat membedakan lajur").
        self.road_from = p("road_from", "preferred")
        self.prior_risk = float(p("unlabelled_risk", 0.5))     # = risk_segmentation_node's: unlabelled pixels
        self.way_out_on_road = float(p("way_out_min_road", 0.6))
        # The vehicle's own level first (2026-12-15, LoNG's height grid): how far the ground is off the vehicle's
        # contour, a smooth cost for the corridors (w_flat), the image path (w_height_image) and the way out.
        self.w_flat = float(p("w_flat", 0.6))
        self.flat_scale = float(p("flat_scale_m", 0.35))
        self.flat_deadband = float(p("flat_deadband_m", 0.03))
        self.w_height_img = float(p("w_height_image", 30.0))
        self.w_turn = float(p("w_turn", 0.12))
        self.flat_look = float(p("flat_look_m", 10.0))
        self.flat_margin = float(p("flat_margin_m", 0.8))
        # On a paved road, saturated green is never road (grass verges SAN calls "paved road" too); off when the
        # preferred surface is itself grass. /ugv/semantics/regions says which labels are preferred.
        self.veg_rule = bool(p("vegetation_not_road", True))
        self.pref_labels = []
        self.create_subscription(String, p("regions_topic", "/ugv/semantics/regions"), self._on_regions, 2)
        self.hazard_risk = float(p("hazard_risk", 0.7))
        self.w_prefer = float(p("w_prefer", 3.0))
        self.pending = {}                # stamp ns -> {"mask": ..., "risk": ...}: SAM's pair for a lesson
        self.pref_img = None             # (monotonic, mask) SAM's latest preferred: a mild pull in the cost
        self.sam_risk_age = float(p("sam_risk_age_s", 1.5))
        self.teach_dt = float(p("teach_max_dt_s", 0.2))
        self.hfov = math.radians(float(p("fallback_hfov_deg", 78.0)))
        self.model = RoadColorModel(keep=float(p("colour_keep", 0.6)))
        self.frames = deque(maxlen=40)   # (stamp ns, hsv at fast_width): the frames SAM's masks came from
        self.reduce = 4                  # JPEG decoded at 1/4 size (2064 -> 516 wide): ~3 ms
        self.t_frame = 0.0
        self.n_frames = 0
        self.fps = 0.0
        self.t_plan = 0.0
        self.t_overlay = 0.0
        self.t_fast = 0.0                # the last road found in a frame
        self.img_plan = None             # {"t", "pts" (odom), "end", "plan", "planner"}
        self.geo = {}                    # (frame, h, w) -> (fx, fy, cx, cy, R, t, body)
        self.planners = {}
        self.fast_proj = {}
        self.sam_inset = None            # (monotonic, small BGR) SAM's latest overlay
        self.last_view = None            # the last overlay published, for the "camera down" card

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info = None
        self.proj = None
        self.proj_key = None
        self.risk = None                 # (stamp ns, array)
        self.t_risk = 0.0
        self.route = None                # [(x, y)] in odom
        self.t_route = 0.0
        self.t_mask = 0.0
        self.masks = 0
        self.last = {"end": "no mask yet"}
        self.obstacles = None            # ObstacleGrid
        self.t_costmap = 0.0
        self.cam = None                  # (fx, fy, cx, cy, width, R, t) at the masks' size
        self.path_pts = []               # the latest path, odom
        self.pose = None                 # (x, y, yaw) odom, at the latest path
        self.goal = None

        self.create_subscription(CameraInfo, p("info_topic", "/ugv/semantics/risk/camera_info"),
                                 self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, p("risk_topic", "/ugv/semantics/risk"), self._on_risk, 2)
        self.create_subscription(Image, p("mask_topic", "/ugv/semantics/preferred"), self._on_mask, 2)
        self.create_subscription(Path, p("route_topic", "/ugv/mission/follow_path"), self._on_route, 2)
        self.create_subscription(OccupancyGrid, p("costmap_topic", "/ugv/terrain/costmap"), self._on_costmap, 2)
        self.create_subscription(PointCloud2, p("lidar_topic", "/livox/lidar"), self._on_scan, qos_profile_sensor_data)
        self.last_mask = None            # SAM's latest road mask, for the drivable outline on the overlay
        self.create_subscription(CompressedImage, p("overlay_topic", "/ugv/semantics/overlay/compressed"),
                                 self._on_overlay, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, p("camera_topic", "/ugv/cam/front/image_raw/compressed"),
                                 self._on_frame, qos_profile_sensor_data)
        self.pub_path = self.create_publisher(Path, "/ugv/vision/path", 2)
        self.pub_road = self.create_publisher(OccupancyGrid, "/ugv/vision/road", 1)
        self.pub_status = self.create_publisher(String, "/ugv/vision/status", 2)
        self.pub_overlay = self.create_publisher(CompressedImage, "/ugv/vision/overlay/compressed", 2)
        # The semantics view's thumbnails, on their own (2026-12-14: no more insets and text burnt into the
        # camera picture: the window sets them in proper type; overlay_text: true puts them back in the image).
        self.pub_drivable = self.create_publisher(CompressedImage, "/ugv/vision/drivable/compressed", 2)
        self.pub_cost = self.create_publisher(CompressedImage, "/ugv/vision/cost/compressed", 2)
        self.pub_bev = self.create_publisher(CompressedImage, "/ugv/vision/bev/compressed", 2)
        self.create_timer(1.0 / float(p("rate_hz", 10.0)), self._tick)
        self.create_timer(1.0, self._publish_road)
        self.create_timer(1.0, self._camera_watch)
        self.create_timer(1.0 / float(p("bev_rate_hz", 2.0)), self._publish_bev)
        self.get_logger().info(f"vision navigation ({self.planner_kind}): the road in every camera frame (SAM "
                               "teaches a colour model) -> /ugv/vision/path")

    # ── inputs ──────────────────────────────────────────────────────────────

    def _on_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0:
            if self.info is None:        # the fallback field of view is replaced: rebuild what used it
                self.planners.clear()
                self.fast_proj.clear()
                self.proj = None
            self.info = msg

    def _on_risk(self, msg: Image) -> None:
        if msg.encoding == "32FC1":
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.risk = (stamp, _image(msg, np.float32).copy())
            self.t_risk = time.monotonic()
            self._pair(msg, "risk", self.risk[1])

    def _on_route(self, msg: Path) -> None:
        """The GPS/OSM route ahead: its direction is the waypoint the corridor heads for. In map (the mission has
        no odom anchor yet): brought into odom through TF (map -> odom, the EKF's)."""
        if not msg.poses:
            return
        xy = np.array([(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses], float)
        if msg.header.frame_id != self.odom_frame:
            try:
                t = self.tf.lookup_transform(self.odom_frame, msg.header.frame_id, Time())
            except TransformException:
                self.get_logger().warn(f"route in {msg.header.frame_id!r}, no TF to {self.odom_frame!r}: no GPS "
                                       "waypoint for the path", throttle_duration_sec=30.0)
                return
            R = _rot(t.transform.rotation)[:2, :2]
            tr = t.transform.translation
            xy = xy @ R.T + np.array([tr.x, tr.y])
        self.route = [tuple(p) for p in xy]
        self.t_route = time.monotonic()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        if msg.header.frame_id != self.odom_frame:
            self.get_logger().warn(f"terrain costmap in {msg.header.frame_id!r}, not {self.odom_frame!r}: "
                                   "not used", throttle_duration_sec=30.0)
            return
        i = msg.info
        self.obstacles = ObstacleGrid(msg.data, i.width, i.height, i.resolution, i.origin.position.x,
                                      i.origin.position.y, lethal=self.lethal, margin_m=self.margin)
        self.t_costmap = time.monotonic()

    def _on_scan(self, msg: PointCloud2) -> None:
        self.t_scan_rx = time.monotonic()            # it arrives (placing it in odom may still fail)
        if self.obstacle_source != "scan":
            return
        try:
            t = self.tf.lookup_transform(self.odom_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                                         timeout=Duration(seconds=0.05))
        except TransformException:
            try:
                t = self.tf.lookup_transform(self.odom_frame, msg.header.frame_id, Time())
            except TransformException:
                return
        from sensor_msgs_py import point_cloud2
        pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True).astype(float)
        tr = t.transform.translation
        now = time.monotonic()
        self.scans.append((now, pts @ _rot(t.transform.rotation).T + np.array([tr.x, tr.y, tr.z])))
        while self.scans and now - self.scans[0][0] > self.scan_window:
            self.scans.popleft()

    def _fresh_obstacles(self):
        """For the pictures: the obstacles the last path was planned against."""
        return self.obstacles_used

    def _obstacles_now(self, pose):
        if self.obstacle_source == "scan":
            if not self.scans or time.monotonic() - self.scans[-1][0] > 1.0:
                return None
            pts = self._camera_vetted(np.vstack([p for _, p in self.scans]), pose)
            return scan_obstacles(pts, pose, min_h=self.obs_min_h, max_h=self.obs_max_h,
                                  half_length=self.prm.half_length_m, half_width=self.prm.half_width_m,
                                  margin_m=self.margin, ground_z=self.ground_z, side_pad=self.side_pad,
                                  max_slope=self.max_slope)
        if self.obstacles is not None and time.monotonic() - self.t_costmap <= self.max_costmap_age:
            return self.obstacles
        return None

    def _camera_vetted(self, P: np.ndarray, pose) -> np.ndarray:
        """The LiDAR's points less those the camera says are not an obstacle: lower than confirm_tall_m and on what
        the segmentation calls low-risk ground (road, grass, puddle: risk < confirm_risk). Tall things, hazards,
        unlabelled pixels and everything outside the camera's view stay. 2026-12-14: tall grass on the verge cut
        the camera's road at 4.5 m and the mission fell back to the GPS route ("no road seen ahead")."""
        self.vetted = 0
        if not self.confirm or self.risk is None or not self.t_risk or \
                time.monotonic() - self.t_risk > self.sam_risk_age or self.cam_frame is None:
            return P
        risk = self.risk[1]
        rh, rw = risk.shape
        geo = self._geometry(self.cam_frame, rh, rw)
        if geo is None:
            return P
        fx, fy, cx, cy, R, t, _ = geo
        x0, y0, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        dx, dy = P[:, 0] - x0, P[:, 1] - y0
        G = np.column_stack([dx * c + dy * s_, -dx * s_ + dy * c, P[:, 2] - self.ground_z])
        _, obstacle, hgt, surf = lidar_ground_split(G, min_h=self.obs_min_h, max_h=self.obs_max_h, heights=True)
        # only points standing on ground-level cells (tufts, blades): a raised SURFACE is a bank or a step, grass
        # on it or not (2026-12-14: a grass bank beside the road was dismissed as "grass")
        cand = obstacle & (hgt < self.confirm_tall) & (surf < self.obs_min_h)
        if not cand.any():
            return P
        uv, front = points_to_pixel(G[cand], fx, fy, cx, cy, R, t)
        u, v = uv[:, 0].astype(int), uv[:, 1].astype(int)
        inside = front & (u >= 0) & (u < rw) & (v >= 0) & (v < rh)
        low = np.zeros(len(u), bool)
        low[inside] = np.nan_to_num(risk[v[inside], u[inside]], nan=1.0) < self.confirm_risk
        # ... and only on VEGETATION (grass tufts, a verge): on concrete / asphalt a low LiDAR obstacle is a real
        # step (2026-12-14: a raised concrete slab's edge was dismissed and the path went onto the slab)
        if self.frames:
            hsv = self.frames[-1][1]
            fh, fw = hsv.shape[:2]
            gf = self._geometry(self.cam_frame, fh, fw)
            if gf is None:
                return P
            uvf, ff = points_to_pixel(G[cand], gf[0], gf[1], gf[2], gf[3], gf[4], gf[5])
            uf, vf = uvf[:, 0].astype(int), uvf[:, 1].astype(int)
            inf = ff & (uf >= 0) & (uf < fw) & (vf >= 0) & (vf < fh)
            veg = np.zeros(len(uf), bool)
            veg[inf] = vegetation_mask(hsv)[vf[inf], uf[inf]]
            low &= veg
        else:
            return P
        drop = np.zeros(len(P), bool)
        drop[np.flatnonzero(cand)[low]] = True
        self.vetted = int(drop.sum())
        return P[~drop]

    def _geometry(self, frame_id: str, h: int, w: int):
        """The camera at an image size: (fx, fy, cx, cy, R, t, body) with R, t optical -> ground; None if not yet.
        Intrinsics: SAM's camera_info (the camera's own is uncalibrated, K = 0), else fallback_hfov_deg."""
        key = (frame_id, h, w)
        if key in self.geo:
            return self.geo[key]
        try:
            t = self.tf.lookup_transform(self.ground_frame, frame_id, Time())
        except TransformException as exc:
            self.get_logger().warn(f"no {self.ground_frame} <- {frame_id}: {exc}", throttle_duration_sec=5.0)
            return None
        if self.info is not None:
            k = self.info.k
            sx, sy = w / float(self.info.width), h / float(self.info.height)
            fx, fy, cx, cy = k[0] * sx, k[4] * sy, k[2] * sx, k[5] * sy
        else:
            fx = fy = (w / 2.0) / math.tan(self.hfov / 2.0)
            cx, cy = w / 2.0, h / 2.0
        tr = t.transform.translation
        R = _rot(t.transform.rotation)
        body = self.convention == "body" or (self.convention == "auto" and R[0, 0] > R[0, 2])
        if body:                         # optical (x right, y down, z ahead) -> this x-ahead frame first
            R = R @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        g = (fx, fy, cx, cy, R, (tr.x, tr.y, tr.z), body)
        if self.info is not None:        # the fallback is not kept: SAM's intrinsics replace it once they come
            self.geo[key] = g
        return g

    def _projector(self, msg: Image):
        key = (msg.header.frame_id, msg.height, msg.width)
        if self.proj is not None and self.proj_key == key:
            return self.proj
        geo = self._geometry(*key)
        if geo is None:
            return None
        fx, fy, cx, cy, R, t, body = geo
        proj = GroundProjector(fx, fy, cx, cy, (msg.height, msg.width), R, t, stride=self.stride, x_max=self.x_max)
        if not len(proj.xy):
            self.get_logger().warn("ground projection: no pixel meets the ground (camera pose / convention?)",
                                   throttle_duration_sec=10.0)
            return None
        self.proj, self.proj_key = proj, key
        self.cam = (fx, fy, cx, cy, msg.width, R, t)
        self.get_logger().info(f"ground projection ({'x-ahead' if body else 'optical'} camera frame, "
                               f"{t[2]:.2f} m up): {len(proj.xy)} pixels land {proj.xy[:, 0].min():.1f}-"
                               f"{proj.xy[:, 0].max():.1f} m ahead")
        return self.proj

    def _pose_at(self, stamp):
        """odom <- ground at the stamp (else the latest): (x, y, yaw) or None."""
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.ground_frame, Time.from_msg(stamp),
                                         timeout=Duration(seconds=0.02))
        except TransformException:
            try:
                t = self.tf.lookup_transform(self.odom_frame, self.ground_frame, Time())
            except TransformException:
                return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    # ── every camera frame: the road, the path planned in the image ──────────

    def _on_frame(self, msg: CompressedImage) -> None:
        flag = {4: cv2.IMREAD_REDUCED_COLOR_4, 2: cv2.IMREAD_REDUCED_COLOR_2}.get(self.reduce, cv2.IMREAD_COLOR)
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), flag)
        if img is None:
            return
        if img.shape[1] < self.fast_w and self.reduce > 1:   # a smaller camera: decode less reduced from now on
            self.reduce //= 2
        now = time.monotonic()
        if self.t_frame:
            self.fps = 0.8 * self.fps + 0.2 / max(now - self.t_frame, 1e-3)
        self.t_frame = now
        self.n_frames += 1
        h = int(round(img.shape[0] * self.fast_w / float(img.shape[1])))
        small = cv2.resize(img, (self.fast_w, h), interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(cv2.blur(small, (3, 3)), cv2.COLOR_BGR2HSV)
        self.frames.append((msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, hsv))
        self.cam_frame = msg.header.frame_id
        if now - self.t_plan >= self.plan_period:
            self.t_plan = now
            self._plan_frame(msg, img, hsv)

    def _plan_frame(self, msg: CompressedImage, img: np.ndarray, hsv: np.ndarray) -> None:
        h, w = hsv.shape[:2]
        geo = self._geometry(msg.header.frame_id, h, w)
        prob = drv = plan = None
        self.occ = None
        pose = self._pose_at(msg.header.stamp) if geo is not None else None
        if geo is not None and pose is not None:
            self._teach_lidar(hsv, geo, pose)
        if geo is not None and self.model.ready:
            fx, fy, cx, cy, R, t, _ = geo
            prob = self.model.prob(hsv)
            if self.lidar_in_path and self.occ is not None and self.occ.shape == prob.shape:
                prob = np.where(self.occ, 0.0, prob).astype(np.float32)
            veg = self._veg(hsv)
            if veg is not None:          # every frame too, not only once learnt
                prob = np.where(veg, 0.0, prob).astype(np.float32)
            drv = drivable_mask(prob, self.fast_thr)
            # a frame whose road suddenly shrank (a shadow, the sun, a colour slip): not into the road memory,
            # no new plan from it (the last good plan stays, then the arbiter's held path)
            good_frame = self.fast_watch.ok(band_share(drv))
            key = (msg.header.frame_id, h, w)
            if pose is not None and good_frame:
                # the road memory (the BEV, the ground planner) learns from every frame too, more lightly
                if key not in self.fast_proj:
                    self.fast_proj[key] = GroundProjector(fx, fy, cx, cy, (h, w), R, t,
                                                          stride=max(1, self.stride * w // 640), x_max=self.x_max)
                fp = self.fast_proj[key]
                if len(fp.xy):
                    xy, road = fp.project(drv.astype(np.float32))
                    if self.occ is not None and self.occ.shape == drv.shape:   # a person's pixels say nothing
                        _, o_ = fp.project(self.occ.astype(np.uint8))           # of the ground behind them
                        xy, road = xy[o_ == 0], road[o_ == 0]
                    c, s_ = math.cos(pose[2]), math.sin(pose[2])
                    xy_o = np.column_stack([pose[0] + xy[:, 0] * c - xy[:, 1] * s_, pose[1] + xy[:, 0] * s_ + xy[:, 1] * c])
                    self.mem.update(xy_o, road, None, (pose[0], pose[1]), alpha=self.fast_alpha)
                    self.t_fast = time.monotonic()
                if self.planner_kind == "image":
                    plan = self._plan_in_image(key, geo, drv, pose)
        if time.monotonic() - self.t_overlay >= self.overlay_period and self.pub_overlay.get_subscription_count():
            self.t_overlay = time.monotonic()
            self._draw(msg, img, geo, prob, drv, plan)

    def _plan_in_image(self, key, geo, drv, pose):
        fx, fy, cx, cy, R, t, _ = geo
        if key not in self.planners:
            self.planners[key] = ImagePlanner(fx, fy, cx, cy, key[1:], R, t, plan_w=self.plan_w, x_max=self.x_max)
        pl = self.planners[key]
        x0, y0, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        risk = None
        if self.risk is not None and self.t_risk and time.monotonic() - self.t_risk <= self.sam_risk_age:
            risk = pl.resize(self.risk[1])
        lethal = None
        # The LiDAR's obstacles and steps (camera-vetted: grass dismissed) shape the path when lidar_obstacles_in_path
        # (2026-12-14: the path went onto a raised slab, only the final cut stopped it at the edge); its free ground
        # and its points drawn into the image only with lidar_in_path.
        obs = self.obstacles_used if (self.lidar_in_path or self.lidar_obstacles_in_path) else None
        if obs is not None:              # the LiDAR's obstacles, grown by half the vehicle: where its middle can't go
            k = max(1, int(round((self.prm.half_width_m + self.margin) / obs.res)))
            grown = _grow(obs.hit, k)
            gx, gy = np.nan_to_num(pl.gx), np.nan_to_num(pl.gy)
            lethal = obs._look(grown, x0 + gx * c - gy * s_, y0 + gx * s_ + gy * c) & pl.ground
        goal = None
        g_odom = self._goal((x0, y0))
        if g_odom is not None:
            dx, dy = g_odom[0] - x0, g_odom[1] - y0
            goal = (dx * c + dy * s_, -dx * s_ + dy * c)
        pref = pl.resize(drv.astype(np.float32))
        occ = pl.resize(self.occ.astype(np.float32)) > 0.05 \
            if (self.lidar_in_path and self.occ is not None) else None
        if obs is not None and self.lidar_in_path:   # LiDAR free ground drivable, whatever the colour,
            gx, gy = np.nan_to_num(pl.gx), np.nan_to_num(pl.gy)       # if the camera sees that ground there
            free = obs._look(obs.free, x0 + gx * c - gy * s_, y0 + gx * s_ + gy * c) & pl.ground
            if occ is not None:
                free &= ~occ
            pref = np.maximum(pref, free.astype(np.float32))
        if occ is not None:              # the LiDAR's obstacles in the image: no-go for the image's own path
            lethal = occ if lethal is None else (lethal | occ)
        prefer = None
        if self.pref_img is not None and time.monotonic() - self.pref_img[0] <= self.sam_risk_age \
                and (self.pref_img[1] >= 128).mean() > 0.02:
            prefer = pl.resize((self.pref_img[1] >= 128).astype(np.float32))
        no_go = (risk >= self.block_risk) & (pref < 0.5) if risk is not None else None
        if occ is not None:
            no_go = occ if no_go is None else (no_go | occ)
        blocked = None
        if obs is not None:              # the band is the vehicle and a margin already: the LiDAR's hits themselves
            def blocked(q):
                return obs._look(obs.hit, x0 + q[:, 0] * c - q[:, 1] * s_, y0 + q[:, 0] * s_ + q[:, 1] * c)
        mem = self.mem

        def ground_road(q):              # many frames: the road memory, and the LiDAR's free ground
            ox_, oy_ = x0 + q[:, 0] * c - q[:, 1] * s_, y0 + q[:, 0] * s_ + q[:, 1] * c
            r, _ = mem.sample(ox_, oy_)
            if obs is not None:
                r = np.where(obs._look(obs.free, ox_, oy_), 1.0, r)
            return r
        hobs = self.obstacles_used       # the LiDAR's ground heights (even with lidar_in_path off: a preference)

        def height(q):                   # the ground off the vehicle's own level (dz), NaN unknown
            if hobs is None or getattr(hobs, "dz", None) is None:
                return np.full(len(q), np.nan)
            return hobs.dz_at(x0 + q[:, 0] * c - q[:, 1] * s_, y0 + q[:, 0] * s_ + q[:, 1] * c)
        cors = corridors(pl, pref, lethal=no_go, goal=goal, blocked=blocked, half_m=self.corr_half, far_m=self.far_m,
                         ground_road=ground_road, height=height if self.w_flat > 0 else None, w_flat=self.w_flat,
                         flat_scale_m=self.flat_scale, flat_look_m=self.flat_look, flat_margin_m=self.flat_margin,
                         flat_deadband_m=self.flat_deadband, w_turn=self.w_turn,
                         min_m=self.corr_min, min_turn_radius_m=self.prm.min_turn_radius_m, road_min=self.corr_road,
                         prev_heading_deg=(None if self.prev_heading is None else math.degrees(math.atan2(
                             math.sin(self.prev_heading - yaw), math.cos(self.prev_heading - yaw)))),
                         inner_m=self.prm.half_width_m + 0.05,
                         goal_deadband_deg=self.goal_deadband)
        best = cors[0] if cors and cors[0].length_m >= self.corr_min else None
        plan = None
        if best is not None:
            g, end, kind = _resample(best.centre, self.prm.step_m), best.end, "corridor"
            # the direction kept is one on the GROUND (odom), not "n deg off whatever the vehicle points at now":
            # that turned it on and on while straight on was as good (2026-12-14 "kenapa ga lurus aja")
            self.prev_heading = yaw + math.radians(best.heading_deg)
        else:
            hgrid = None
            if hobs is not None and getattr(hobs, "dz", None) is not None and self.w_height_img > 0:
                gx_, gy_ = np.nan_to_num(pl.gx), np.nan_to_num(pl.gy)
                dzg = hobs.dz_at(x0 + gx_ * c - gy_ * s_, y0 + gx_ * s_ + gy_ * c)
                hgrid = np.where(pl.ground, height_cost(dzg, self.flat_deadband, self.flat_scale), np.nan)
            plan = pl.plan(pref, risk=risk, lethal=lethal, goal=goal, far_m=self.far_m, w_pref=self.w_pref,
                           w_risk=self.w_risk, lethal_risk=self.block_risk, step_m=self.prm.step_m,
                           clear_m=self.corr_half - 0.1, prefer=prefer, w_prefer=self.w_prefer,
                           height=hgrid, w_height=self.w_height_img)
            g, end, kind = plan.ground, plan.end, "image path"
            self.prev_heading = None
        pts = []
        for i in range(len(g)):
            j = min(i + 1, len(g) - 1)
            a = math.atan2(g[j, 1] - g[max(j - 1, 0), 1], g[j, 0] - g[max(j - 1, 0), 0]) if len(g) > 1 else 0.0
            pts.append((x0 + g[i, 0] * c - g[i, 1] * s_, y0 + g[i, 0] * s_ + g[i, 1] * c, yaw + a))
        self.img_plan = {"t": time.monotonic(), "pts": pts, "end": end, "plan": plan, "planner": pl, "kind": kind,
                         "corridor": best, "goal": goal}
        return plan
    def _on_mask(self, msg: Image) -> None:
        if msg.encoding != "mono8":
            return
        road_px = _image(msg, np.uint8) >= 128
        if road_px.mean() < 0.01:    # no road surface named at all in this frame: no information, not "no road"
            self.masks_empty += 1    # (2026-12-14 09:05, parked: 13 of 59 masks came empty between 35-45 % ones;
            return                   # each wrote "not road" over the whole view into the memory: the GPS route)
        if not self.mask_watch.ok(band_share(road_px)):
            return                   # the segmentation suddenly lost the road ahead: no lesson, no memory from it
        self._pair(msg, "mask", _image(msg, np.uint8).copy())   # needs no geometry: before anything can stop it
        self.pref_img = (time.monotonic(), _image(msg, np.uint8).copy())
        proj = self._projector(msg)
        if proj is None or not len(proj.xy):
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.ground_frame, stamp,
                                         timeout=Duration(seconds=0.1))
        except TransformException:
            try:
                t = self.tf.lookup_transform(self.odom_frame, self.ground_frame, Time())
            except TransformException as exc:
                self.get_logger().warn(f"no {self.odom_frame} <- {self.ground_frame}: {exc}",
                                       throttle_duration_sec=5.0)
                return
        mask = _image(msg, np.uint8)
        self.last_mask = mask.copy()
        xy, road = proj.project(mask)
        road = (road >= 128).astype(np.float32)
        block = None
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.risk is not None and self.risk[0] == ns and self.risk[1].shape == mask.shape:
            _, risk = proj.project(self.risk[1])
            block = ((risk >= self.block_risk) & (road < 0.5)).astype(np.float32)
        R = _rot(t.transform.rotation)[:2, :2]
        tr = t.transform.translation
        xy_o = xy @ R.T + np.array([tr.x, tr.y])
        self.mem.update(xy_o, road, block, (tr.x, tr.y))
        self.t_mask = time.monotonic()
        self.masks += 1

    def _on_regions(self, msg: String) -> None:
        try:
            self.pref_labels = [r.get("label", "") for r in json.loads(msg.data).get("regions", [])
                                if r.get("preferred")]
        except (ValueError, AttributeError):
            pass

    def _veg(self, hsv: np.ndarray):
        """Pixels that are vegetation and therefore not the (paved) road, or None when the rule is off."""
        if not self.veg_rule or not road_is_paved(self.pref_labels):
            return None
        return vegetation_mask(hsv)

    def _pair(self, msg: Image, kind: str, arr: np.ndarray) -> None:
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        d = self.pending.setdefault(ns, {})
        d[kind] = arr
        if "mask" in d and "risk" in d:
            self._teach(ns, d["mask"], d["risk"])
            del self.pending[ns]
        for k in sorted(self.pending)[:-4]:       # a pair that never completes
            d = self.pending.pop(k)
            if "mask" in d:
                self._teach(k, d["mask"], None)

    def _teach(self, ns: int, mask: np.ndarray, risk) -> None:
        """SAM's labels teach the road model, with the frame they came from (same stamp; else the nearest):
        road = preferred or low risk, not road = a labelled hazard; unlabelled pixels teach nothing."""
        if not self.frames:
            return
        best = min(self.frames, key=lambda f: abs(f[0] - ns))
        if abs(best[0] - ns) > self.teach_dt * 1e9:
            return
        hsv = best[1]
        size = (hsv.shape[1], hsv.shape[0])
        road = cv2.resize(mask, size, interpolation=cv2.INTER_NEAREST) >= 128
        other = np.zeros(road.shape, bool)
        if risk is not None and risk.shape == mask.shape:
            r = cv2.resize(np.nan_to_num(risk, nan=self.prior_risk), size, interpolation=cv2.INTER_NEAREST)
            if self.road_from == "low_risk":
                road |= r <= self.drive_risk
                other = (r >= self.hazard_risk) & ~road
            else:                        # labelled but not the road (grass, trees, buildings): not road
                other = (np.abs(r - self.prior_risk) > 1e-3) & ~road
        veg = self._veg(hsv)
        if veg is not None:              # grass the segmentation called road: not road
            other = other | (veg & road)
            road = road & ~veg
        if road.mean() < 0.01:           # no road named in this frame: no lesson (all labels would say "not")
            return
        self.model.learn(hsv, road, other)

    def _teach_lidar(self, hsv: np.ndarray, geo, pose) -> None:
        """The LiDAR's last scans, in this frame: ground points teach road, obstacle points not road."""
        if not self.scans:
            return
        fx, fy, cx, cy, R, t, _ = geo
        P = np.vstack([q for _, q in self.scans])
        x0, y0, yaw = pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        dx, dy = P[:, 0] - x0, P[:, 1] - y0
        G = np.column_stack([dx * c + dy * s_, -dx * s_ + dy * c, P[:, 2] - self.ground_z])
        keep = (np.abs(G[:, 0]) < 25) & (np.abs(G[:, 1]) < 25) & ~(
            (np.abs(G[:, 0]) < self.prm.half_length_m + 0.3) & (np.abs(G[:, 1]) < self.prm.half_width_m + 0.3))
        G = G[keep]
        if len(G) < 50:
            return
        ground, obstacle = lidar_ground_split(G)
        uv, front = points_to_pixel(G, fx, fy, cx, cy, R, t)
        h, w = hsv.shape[:2]
        inside = front & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        key = ("above", h, w)
        if key not in self.geo:
            self.geo[key] = above_horizon(fx, fy, cx, cy, (h, w), R)
        pos = uv[inside & ground]
        if self.road_from == "preferred":   # the LiDAR's ground is road only where the segmentation says road
            pm = None                       # (grass is ground to a LiDAR too)
            if self.pref_img is not None and time.monotonic() - self.pref_img[0] <= self.sam_risk_age:
                pm = cv2.resize(self.pref_img[1], (w, h), interpolation=cv2.INTER_NEAREST) >= 128
            if pm is None:
                pos = pos[:0]
            else:
                veg = self._veg(hsv)
                if veg is not None:
                    pm = pm & ~veg
                q = pos.astype(int)
                pos = pos[pm[np.clip(q[:, 1], 0, h - 1), np.clip(q[:, 0], 0, w - 1)]]
        self.model.learn_pixels(hsv, pos, uv[inside & obstacle], keep=self.lidar_keep,
                                other_mask=self.geo[key])
        # where the LiDAR's obstacles are IN THE IMAGE (a person, a truck, a wall): those pixels are not ground,
        # whatever the ground behind them is (2026-12-14: the path was drawn through a person standing in front)
        occ = np.zeros((h, w), np.uint8)
        q = uv[inside & obstacle].astype(int)
        occ[q[:, 1], q[:, 0]] = 1
        self.occ = cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))) > 0

    # ── output ──────────────────────────────────────────────────────────────

    def _tick(self) -> None:
        path = Path()
        path.header.frame_id = self.odom_frame
        path.header.stamp = self.get_clock().now().to_msg()
        age = time.monotonic() - self.t_mask if self.t_mask else math.inf
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.ground_frame, Time())
        except TransformException:
            self.pub_path.publish(path)
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        here = (t.transform.translation.x, t.transform.translation.y)
        self.ground_z = t.transform.translation.z          # the vehicle's ground (base_footprint) in odom
        if self.route and time.monotonic() - self.t_route > 5.0:
            self.route = None            # the mission stopped publishing it (ended / unloaded)
        goal = self._goal(here)
        obstacles = self._obstacles_now((here[0], here[1], yaw))
        if obstacles is not None:          # the hull's own cells are not something to hit (without_hull)
            obstacles = obstacles.without_hull((here[0], here[1], yaw), self.prm.half_length_m, self.prm.half_width_m)
        self.obstacles_used = obstacles
        now = time.monotonic()
        cam_age = now - self.t_frame if self.t_frame else math.inf
        fast_age = now - self.t_fast if self.t_fast else math.inf
        road_age = min(age, fast_age)                       # SAM's own mask or the road found in a frame
        ip = self.img_plan
        planner = "centerline"
        if self.planner_kind == "image" and ip is not None and now - ip["t"] <= self.max_frame_age:
            pts, hit = self._cut_at_obstacles(ip["pts"], obstacles)
            vp_end = "obstacle (LiDAR)" if hit else ip["end"]
            seen, planner = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])), ip["kind"]
        elif cam_age > 2.0:
            vp_end, pts, seen = ("camera: no frame for %.0f s (USB cable / port?)" % cam_age if self.t_frame
                                 else "camera: no frame yet"), [], 0.0
        elif not self.model.ready and age > self.max_mask_age:
            vp_end, pts, seen = "learning the road: waiting for SAM's first mask", [], 0.0
        elif road_age > self.max_mask_age:
            vp_end, pts, seen = "no road for %.0f s (SAM?)" % road_age, [], 0.0
        else:
            vp = centerline(self.mem, (here[0], here[1], yaw), goal, self.prm, obstacles=obstacles)
            vp_end, pts, seen = vp.end, vp.points, vp.seen_m
        src = "camera"
        cam_len = path_length(pts)
        away = self._off_goal(pts, goal)
        usable = cam_len >= self.min_path and not (away is not None and away > self.away)
        fresh_img = planner != "centerline" and ip is not None
        decision = self.arb.step(now, usable, (ip["pts"] if fresh_img else pts) if usable else None,
                                 ip["t"] if fresh_img else now)
        held_s = None
        if decision == "held":           # a moment without the camera's road: its last one, from here on
            held = trim_to_vehicle(self.arb.good[1], (here[0], here[1], yaw), self.hold_off)
            hit = False
            if held is not None:
                held, hit = self._cut_at_obstacles(held, obstacles)
            if held is not None and path_length(held) >= self.min_path:
                held_s = now - self.arb.good[0]
                vp_end = (f"camera road kept {held_s:.1f} s" + (", obstacle (LiDAR)" if hit else "")
                          + f"; now: {vp_end}")
                pts, seen = held, 0.0
            else:
                decision = self.arb.held_failed(now)
        if decision == "fallback":
            # no usable camera path for fallback_after_s: the GPS route itself, from where the vehicle is, cut at
            # the LiDAR's obstacles (the mission stays on this one controller: its own fallback went through the
            # terrain costmap, "collision ahead", stop-go, 2026-12-14); blocked: the LiDAR's way out
            stay = self.arb.src                      # what went out (while the camera comes back: still that)
            want_route = bool(self.route) and (cam_len < self.min_path or stay == "route")
            rp = self._route_path(here, yaw, obstacles) if want_route else None
            rp_len = path_length(rp) if rp else 0.0
            if rp and rp_len >= self.min_path:
                vp_end, pts, seen, src = f"GPS route ({rp_len:.0f} m clear); camera: {vp_end}", rp, 0.0, "route"
                self.prev_free = None
            elif obstacles is not None and (cam_len < self.min_path or stay == "lidar"
                                            or (away is not None and away > self.away)):
                fw = free_way(obstacles, (here[0], here[1], yaw), goal, self.prm, prev_yaw=self.prev_free,
                              min_m=self.free_min, max_m=self.free_max, min_seen=self.free_seen,
                              pivot_deg=self.pivot_deg)
                better = fw is not None and (cam_len < self.min_path or goal is None or stay == "lidar" or abs(
                    math.atan2(math.sin(fw.yaw - math.atan2(goal[1] - here[1], goal[0] - here[0])),
                               math.cos(fw.yaw - math.atan2(goal[1] - here[1], goal[0] - here[0]))))
                    + math.radians(30) < away)
                if better and not self._on_road(straight_path((here[0], here[1], yaw), fw.yaw, fw.length_m)):
                    better = False           # it would leave the road the camera knows (onto the lawn): not that
                    vp_end = f"{vp_end}; LiDAR way out {math.degrees(fw.turn):+.0f} deg leaves the road: waiting"
                if better:
                    turn = math.degrees(fw.turn)
                    how = "turn on the spot first" if abs(turn) > self.pivot_deg else "ahead"
                    vp_end = f"LiDAR way out {turn:+.0f} deg ({how}), {fw.length_m:.0f} m clear; camera: {vp_end}"
                    pts, seen, src = straight_path((here[0], here[1], yaw), fw.yaw, fw.length_m), 0.0, "lidar"
                    self.prev_free = fw.yaw
                elif fw is None:
                    self.prev_free = None
            else:
                self.prev_free = None
        else:
            self.prev_free = None
            if decision == "wait":           # the camera's short path (cut before something) or none: stop, wait
                vp_end = (f"waiting for the camera's road ({self.arb.without_camera_s(now):.1f} s of "
                          f"{self.arb.fallback_after_s:.0f} s); {vp_end}")
        self.arb.src = src if src != "camera" else ("held" if held_s is not None else
                                                    ("camera" if decision == "camera" else "wait"))
        self.path_pts, self.pose, self.goal = pts, (here[0], here[1], yaw), goal
        for x, y, h in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            path.poses.append(ps)
        self.pub_path.publish(path)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        self.last = {"end": vp_end, "length_m": round(length, 1), "road_seen_m": round(seen, 1),
                     "mask_age_s": round(age, 1) if math.isfinite(age) else None, "masks": self.masks,
                     "goal": goal is not None, "source": src, "planner": planner,
                     "held_s": round(held_s, 1) if held_s is not None else None,
                     "without_camera_s": (round(self.arb.without_camera_s(now), 1)
                                          if math.isfinite(self.arb.without_camera_s(now)) else None),
                     "frames_ignored": {"camera": self.fast_watch.ignored, "segmentation": self.mask_watch.ignored,
                                        "segmentation_empty": self.masks_empty},
                     "goal_deg": (round(math.degrees(math.atan2(math.sin(math.atan2(goal[1] - here[1], goal[0] - here[0])
                                                                         - yaw),
                                                                math.cos(math.atan2(goal[1] - here[1], goal[0] - here[0])
                                                                         - yaw))), 1) if goal is not None else None),
                     "lidar_age_s": (round(now - self.scans[-1][0], 1) if self.scans else None),
                     "lidar_arriving": bool(self.t_scan_rx and now - self.t_scan_rx < 1.0),
                     "segmentation_age_s": (round(now - self.t_mask, 1) if self.t_mask else None),
                     "rough_m": (round(ip["corridor"].rough_m, 2) if ip and ip.get("corridor") is not None
                                 and ip.get("kind") == "corridor" else None),
                     "fast_road_age_s": (round(fast_age, 2) if math.isfinite(fast_age) else None),
                     "camera": {"fps": round(self.fps, 1), "age_s": round(cam_age, 1) if math.isfinite(cam_age)
                                else None, "frames": self.n_frames},
                     "colour_model": {"lessons": self.model.lessons, "road_age_s": round(fast_age, 2)
                                      if math.isfinite(fast_age) else None},
                     "lidar": ({"obstacle_cells": obstacles.cells, "from": self.obstacle_source,
                                "points_dismissed_by_camera": self.vetted}
                               if obstacles is not None else f"no fresh {self.obstacle_source}: the path ignores "
                                                             "the LiDAR")}
        self.pub_status.publish(String(data=json.dumps(self.last)))

    def _goal(self, here):
        """The heading the route gives (route_direction_goal: its direction, the vehicle's GPS offset from the
        line ignored); goal_mode "point": the old bearing to the route point goal_ahead_m on."""
        if not self.route:
            return None
        if self.goal_mode == "point":
            return goal_along(self.route, here, self.goal_ahead)
        return route_direction_goal(self.route, here, self.goal_ahead)

    def _route_path(self, here, yaw, obstacles, length_m: float = 14.0):
        """The GPS route ahead as a path from the vehicle: joined gently (subgoal.blend_onto), cut where the
        vehicle's outline would touch one of the LiDAR's obstacles. None without a route."""
        r = self.route
        if not r or len(r) < 2:
            return None
        d = [math.hypot(p[0] - here[0], p[1] - here[1]) for p in r]
        i = max(0, int(np.argmin(d)) - 1)
        win, run = [], 0.0
        for k in range(i, len(r)):
            if k > i:
                run += math.hypot(r[k][0] - r[k - 1][0], r[k][1] - r[k - 1][1])
            nxt = r[min(k + 1, len(r) - 1)]
            yaw_k = math.atan2(nxt[1] - r[k][1], nxt[0] - r[k][0]) if k + 1 < len(r) else (win[-1][2] if win else yaw)
            win.append((r[k][0], r[k][1], yaw_k))
            if run > length_m + 4.0:
                break
        if len(win) < 2:
            return None
        win = blend_onto(win, here, converge_m=8.0)
        xy = _resample(np.array([(p[0], p[1]) for p in win]), self.prm.step_m)
        pts = []
        for j in range(len(xy)):
            a, b = xy[max(j - 1, 0)], xy[min(j + 1, len(xy) - 1)]
            pts.append((float(xy[j, 0]), float(xy[j, 1]), math.atan2(b[1] - a[1], b[0] - a[0]) if j else yaw))
        along, out = 0.0, [pts[0]]
        for q in pts[1:]:
            along += math.hypot(q[0] - out[-1][0], q[1] - out[-1][1])
            if along > length_m:
                break
            out.append(q)
        cut, _ = self._cut_at_obstacles(out, obstacles)
        return cut

    def _on_road(self, pts) -> bool:
        """Whether a path keeps to the road where the road memory knows it (unknown ground: no objection)."""
        if self.way_out_on_road <= 0 or len(pts) < 2:
            return True
        xy = np.array([(q[0], q[1]) for q in pts[2:]], float)
        if not len(xy):
            return True
        r, _ = self.mem.sample(xy[:, 0], xy[:, 1])
        known = np.isfinite(r)
        if known.sum() < 4:
            return True
        return float((r[known] >= 0.5).mean()) >= self.way_out_on_road

    def _cut_at_obstacles(self, pts, obstacles, near_m: float = 3.0):
        """The path up to where the vehicle's outline would first touch one of the LiDAR's obstacles now. The
        first near_m: its outline against the raw hits (no margin): what is already beside it is not in the way
        (2026-12-14: every path was cut at 0.0 m by cells within the margin of the hull)."""
        if obstacles is None:
            return list(pts), False
        raw = ObstacleGrid.__new__(ObstacleGrid)
        raw.__dict__.update(obstacles.__dict__)
        raw.grid = obstacles.hit                 # blocked() reads .grid
        along = 0.0
        for i, (x, y, h) in enumerate(pts):
            if i:
                along += math.hypot(x - pts[i - 1][0], y - pts[i - 1][1])
            # driving forward the rear only sweeps where the vehicle is / has been: not checked in the first two
            # lengths (someone walking behind it, a rider, cut the path ahead: 2026-12-14 "ga continuous")
            if _outline_hits(raw if along < near_m else obstacles, x, y, h, self.prm,
                             rear=along >= 2 * self.prm.half_length_m):
                return list(pts[:i]), True
        return list(pts), False

    @staticmethod
    def _off_goal(pts, goal):
        """How far the path's overall direction is from the goal's (radians), or None."""
        if goal is None or len(pts) < 2:
            return None
        (x0, y0, _), (x1, y1, _) = pts[0], pts[-1]
        if math.hypot(x1 - x0, y1 - y0) < 0.5:
            return None
        d = math.atan2(y1 - y0, x1 - x0) - math.atan2(goal[1] - y0, goal[0] - x0)
        return abs(math.atan2(math.sin(d), math.cos(d)))

    # ── pictures for the operator (the semantics view) ─────────────────────────

    def _odom_to_ground(self, xy: np.ndarray) -> np.ndarray:
        x0, y0, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        d = np.asarray(xy, float).reshape(-1, 2) - np.array([x0, y0])
        return np.column_stack([d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c])

    def _on_overlay(self, msg: CompressedImage) -> None:
        """SAM's overlay: kept small, for the inset."""
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
        if img is not None:
            w = max(64, self.overlay_w // 4)
            self.sam_inset = (time.monotonic(), cv2.resize(img, (w, int(round(img.shape[0] * w / img.shape[1]))),
                                                            interpolation=cv2.INTER_AREA))

    def _draw(self, msg: CompressedImage, img: np.ndarray, geo, prob, drv, plan) -> None:
        """The live frame: the drivable road (green), the path planned in it (red, like ROAM), where it ends,
        the goal; on the right SAM's last overlay, the road found in this frame, and the cost the path went
        through (ROAM's risk + preferred -> cost -> A*)."""
        W = self.overlay_w
        H = int(round(img.shape[0] * W / float(img.shape[1])))
        view = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
        k = W / float(self.fast_w)                        # fast-size pixels -> view pixels
        if drv is not None:
            m = cv2.resize(drv.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST)
            tint = view.copy()
            tint[m > 0] = LIME
            view = cv2.addWeighted(tint, 0.28, view, 0.72, 0)
            contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(view, contours, -1, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.drawContours(view, contours, -1, LIME, 2, cv2.LINE_AA)
        if geo is not None and self.pose is not None:
            fx, fy, cx, cy, R, t, _ = geo
            K = (fx * k, fy * k, cx * k, cy * k)
            obs = self.obstacles_used
            if obs is not None and getattr(obs, "height", None) is not None:   # the terrain's height contours
                self._draw_contours(view, obs, K, R, t)
            if obs is not None:                            # the LiDAR's obstacles on the ground
                jj, ii = np.nonzero(obs.hit)
                g = self._odom_to_ground(np.column_stack([obs.ox + (ii + 0.5) * obs.res, obs.oy + (jj + 0.5) * obs.res]))
                near = (g[:, 0] > 1.0) & (g[:, 0] < 16.0) & (np.abs(g[:, 1]) < 10.0)
                g = g[near][:: max(1, int(near.sum() // 1500))]
                uv, front = ground_to_pixel(g, *K, R, t)
                for u, v in uv[front].astype(int):
                    cv2.circle(view, (int(u), int(v)), 3, ORANGE, -1)
            ip = self.img_plan or {}
            cor = ip.get("corridor")
            if cor is not None and len(cor.centre) >= 2:  # the corridor taken: the vehicle's width and a margin
                poly = np.vstack([cor.left, cor.right[::-1]])
                puv, pfront = ground_to_pixel(poly, *K, R, t)
                if pfront.all():
                    pp = puv.astype(np.int32)
                    band = view.copy()
                    cv2.fillPoly(band, [pp], CYAN)
                    view = cv2.addWeighted(band, 0.32, view, 0.68, 0)
                    cv2.polylines(view, [pp], True, (0, 0, 0), 5, cv2.LINE_AA)
                    cv2.polylines(view, [pp], True, CYAN, 2, cv2.LINE_AA)
                cuv, cfront = ground_to_pixel(cor.centre, *K, R, t)
                if cfront.all():
                    cv2.polylines(view, [cuv.astype(np.int32)], False, CYAN, 2, cv2.LINE_AA)
            goal = ip.get("goal")
            if goal is not None:                           # the GPS waypoint's direction, on the ground
                bb = math.atan2(goal[1], goal[0])
                a0 = np.array([[3.0, 0.0], [3.0 + 7.0 * math.cos(bb), 7.0 * math.sin(bb)]])
                auv, afront = ground_to_pixel(a0, *K, R, t)
                if afront.all():
                    p0, p1 = (tuple(int(v) for v in q) for q in auv)
                    cv2.arrowedLine(view, p0, p1, (0, 0, 0), 9, cv2.LINE_AA, tipLength=0.12)
                    cv2.arrowedLine(view, p0, p1, BLUE, 4, cv2.LINE_AA, tipLength=0.12)
            if self.last.get("planner") == "image path" and len(self.path_pts) >= 2:   # the path it drives (cut
                uv, front = ground_to_pixel(self._odom_to_ground([(q[0], q[1]) for q in self.path_pts]), *K, R, t)
                line = uv[front].astype(np.int32)                                   # by the LiDAR), ROAM red
                if len(line) >= 2:
                    cv2.polylines(view, [line], False, (0, 0, 0), 11, cv2.LINE_AA)
                    cv2.polylines(view, [line], False, ROAM_RED, 6, cv2.LINE_AA)
            if plan is not None:                           # the goal's pixel
                pl = self.img_plan["planner"] if self.img_plan else None
                if pl is not None:
                    ti, tj = plan.target
                    gu, gv = int(pl.u[ti, tj] * k), int(pl.v[ti, tj] * k)
                    cv2.circle(view, (gu, gv), 9, (0, 0, 0), 4, cv2.LINE_AA)
                    cv2.circle(view, (gu, gv), 9, BLUE, 2, cv2.LINE_AA)
            if self.last.get("held_s") is not None and len(self.path_pts) >= 2:  # the camera's road, kept
                uv, front = ground_to_pixel(self._odom_to_ground([(q[0], q[1]) for q in self.path_pts]), *K, R, t)
                line = uv[front].astype(np.int32)
                if len(line) >= 2:
                    cv2.polylines(view, [line], False, (0, 0, 0), 11, cv2.LINE_AA)
                    cv2.polylines(view, [line], False, CYAN, 6, cv2.LINE_AA)
            if self.last.get("source") == "route" and len(self.path_pts) >= 2:   # the GPS route, no road seen
                uv, front = ground_to_pixel(self._odom_to_ground([(q[0], q[1]) for q in self.path_pts]), *K, R, t)
                line = uv[front].astype(np.int32)
                if len(line) >= 2:
                    cv2.polylines(view, [line], False, (0, 0, 0), 11, cv2.LINE_AA)
                    cv2.polylines(view, [line], False, BLUE, 6, cv2.LINE_AA)
            if self.last.get("source") == "lidar" and len(self.path_pts) >= 2:   # the LiDAR's way out instead
                uv, front = ground_to_pixel(self._odom_to_ground([(q[0], q[1]) for q in self.path_pts]), *K, R, t)
                line = uv[front].astype(np.int32)
                if len(line) >= 2:
                    cv2.polylines(view, [line], False, (0, 0, 0), 11, cv2.LINE_AA)
                    cv2.polylines(view, [line], False, MAGENTA, 6, cv2.LINE_AA)
            if len(self.path_pts) >= 1:                    # where the path the vehicle drives ends, across it
                ex, ey, eh = self.path_pts[-1]
                half = self.prm.half_width_m + 0.3
                ends = [(ex - half * math.sin(eh), ey + half * math.cos(eh)), (ex + half * math.sin(eh), ey - half * math.cos(eh))]
                euv, efront = ground_to_pixel(self._odom_to_ground(ends), *K, R, t)
                if efront.all():
                    full = self.last.get("end", "") in ("length", "goal")
                    a, b = (tuple(int(v) for v in q) for q in euv)
                    cv2.line(view, a, b, (0, 0, 0), 9, cv2.LINE_AA)
                    cv2.line(view, a, b, WHITE if full else YELLOW, 4, cv2.LINE_AA)
        self._publish_tiles(msg.header, prob, plan)
        if self.overlay_text:
            self._insets(view, prob, plan)
            self._text_on(view)
        ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            self.last_view = view
            self.pub_overlay.publish(CompressedImage(header=msg.header, format="jpeg", data=jpg.tobytes()))

    def _tiles(self, prob, plan):
        """(drivable P, cost -> A*) as small BGR images, either None."""
        drive = cost = None
        if prob is not None:
            drive = cv2.applyColorMap((np.clip(prob, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
        if plan is not None:
            c = plan.cost
            fin = np.isfinite(c)
            g = np.zeros(c.shape, np.uint8)
            if fin.any():
                g[fin] = np.clip(255 * (c[fin] - 1.0) / max(self.w_pref + self.w_risk, 1e-6), 0, 255).astype(np.uint8)
            cost = cv2.applyColorMap(255 - g, cv2.COLORMAP_BONE)
            cost[~fin] = (20, 20, 90)
            for i, j in plan.cells:
                cost[i, j] = ROAM_RED
            cost = cv2.resize(cost, (cost.shape[1] * 4, cost.shape[0] * 4), interpolation=cv2.INTER_NEAREST)
        return drive, cost

    def _publish_tiles(self, header, prob, plan) -> None:
        want_d, want_c = self.pub_drivable.get_subscription_count(), self.pub_cost.get_subscription_count()
        if not (want_d or want_c):
            return
        drive, cost = self._tiles(prob, plan)
        for want, img, pub in ((want_d, drive, self.pub_drivable), (want_c, cost, self.pub_cost)):
            if want and img is not None:
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if ok:
                    pub.publish(CompressedImage(header=header, format="jpeg", data=jpg.tobytes()))

    def _text_on(self, view: np.ndarray) -> None:
        """overlay_text: the old status lines and legend, burnt into the picture."""
        H = view.shape[0]
        sam_age = time.monotonic() - self.t_mask if self.t_mask else None
        self._label(view, f"{self.last.get('planner', '')}: {self.last.get('length_m', 0):.1f} m, "
                          f"ends: {self.last.get('end', '')}", 12, 30, 0.75)
        self._label(view, f"camera {self.fps:.0f} fps | road found in every frame (colour model, "
                          f"{self.model.lessons} lessons, LiDAR + SAM) | SAM mask "
                          + (f"{sam_age:.1f} s ago" if sam_age is not None else "none yet"), 12, 58, 0.55)
        ip = self.img_plan or {}
        goal = ip.get("goal")
        gtxt = (f"GPS waypoint {math.degrees(math.atan2(goal[1], goal[0])):+.0f} deg "
                f"({'left' if goal[1] > 0 else 'right'})" if goal is not None else "no GPS route: straight on")
        self._label(view, gtxt, 12, 86, 0.6)
        lidar_age = time.monotonic() - self.scans[-1][0] if self.scans else None
        if lidar_age is None or lidar_age > 1.0:          # the road model and the obstacles lean on it
            if self.t_scan_rx and time.monotonic() - self.t_scan_rx < 1.0:
                why = ("LiDAR scans arrive but cannot be placed: no odometry (odom TF). The V6X's IMU? "
                       "QGroundControl holding its port?")
            else:
                why = "LiDAR: " + (f"no scan for {lidar_age:.0f} s" if lidar_age is not None else "no scan") \
                    + " - no obstacle check (restart.sh says why)"
            self._label(view, why, 12, 116, 0.6, RED, 2)
        self._label(view, "green drivable  |  cyan corridor taken (vehicle + margin)  |  blue arrow GPS waypoint  |  "
                          "red: ROAM path (narrow road)  |  orange LiDAR obstacle  |  magenta LiDAR way out",
                    12, H - 14, 0.45)

    def _draw_contours(self, view, obs, K, R, t, step: float = 0.10) -> None:
        """The LiDAR's ground in 10 cm steps of height OFF THE VEHICLE'S OWN LEVEL, drawn where it is (3D):
        grey at its level, green the higher, blue the lower (LoNG's height grid, 2026-12-15); close together on a
        bank or a ramp, few on level road; too steep to climb in brown."""
        DZ = getattr(obs, "dz", None)
        if DZ is None:
            return
        H = obs.height
        lv = np.floor(DZ / step)
        edge = np.zeros(DZ.shape, bool)
        with np.errstate(invalid="ignore"):
            edge[:, 1:] |= (lv[:, 1:] != lv[:, :-1]) & np.isfinite(lv[:, 1:]) & np.isfinite(lv[:, :-1])
            edge[1:, :] |= (lv[1:, :] != lv[:-1, :]) & np.isfinite(lv[1:, :]) & np.isfinite(lv[:-1, :])
        layers = [(edge, None, 2)]
        if getattr(obs, "steep", None) is not None:
            layers.append((obs.steep, (40, 95, 170), 3))
        for mask, colour, r in layers:
            if mask is None or not mask.any():
                continue
            jj, ii = np.nonzero(mask)
            xs, ys = obs.ox + (ii + 0.5) * obs.res, obs.oy + (jj + 0.5) * obs.res
            g = self._odom_to_ground(np.column_stack([xs, ys]))
            near = (g[:, 0] > 1.5) & (g[:, 0] < 15.0) & (np.abs(g[:, 1]) < 8.0)
            if not near.any():
                continue
            zc = H[jj, ii][near]
            dzc = DZ[jj, ii][near]
            zc = np.where(np.isfinite(zc), zc, self.ground_z)
            G = np.column_stack([g[near], zc - self.ground_z])
            stride = max(1, len(G) // 1500)
            G, dzc = G[::stride], dzc[::stride]
            uv, front = points_to_pixel(G, *K, R, t)
            for (u, v), d in zip(uv[front].astype(int), dzc[front]):
                if colour is not None:
                    col = colour
                elif d >= 0.04:
                    col = (90, 200, 120)          # BGR: green, higher than the vehicle
                elif d <= -0.04:
                    col = (230, 160, 70)          # blue: lower
                else:
                    col = (200, 200, 200)         # grey: its own level
                cv2.circle(view, (int(u), int(v)), r, col, -1, cv2.LINE_AA)

    def _insets(self, view: np.ndarray, prob, plan) -> None:
        """ROAM's panels, top right: SAM (the teacher), preferred (the road in this frame), cost -> A*."""
        H, W = view.shape[:2]
        iw = max(64, W // 4)
        panels = []
        if self.sam_inset is not None:
            age = time.monotonic() - self.sam_inset[0]
            panels.append((f"segmentation ({age:.1f} s ago)", self.sam_inset[1]))
        if prob is not None:
            p8 = (np.clip(prob, 0, 1) * 255).astype(np.uint8)
            panels.append(("drivable P (LiDAR+SAM taught)", cv2.applyColorMap(p8, cv2.COLORMAP_VIRIDIS)))
        if plan is not None:
            c = plan.cost
            fin = np.isfinite(c)
            g = np.zeros(c.shape, np.uint8)
            if fin.any():
                g[fin] = np.clip(255 * (c[fin] - 1.0) / max(self.w_pref + self.w_risk, 1e-6), 0, 255).astype(np.uint8)
            col = cv2.applyColorMap(255 - g, cv2.COLORMAP_BONE)
            col[~fin] = (20, 20, 90)
            for i, j in plan.cells:
                col[i, j] = ROAM_RED
            panels.append(("cost -> A* (dark red: no-go)", col))
        y = 8
        for title, im in panels:
            ih = int(round(im.shape[0] * iw / float(im.shape[1])))
            if y + 20 + ih > H - 30:
                break
            tile = cv2.resize(im, (iw, ih), interpolation=cv2.INTER_NEAREST if im.shape[1] < iw // 2 else cv2.INTER_AREA)
            x = W - iw - 8
            self._label(view, title, x, y + 14, 0.45)
            view[y + 20:y + 20 + ih, x:x + iw] = tile
            cv2.rectangle(view, (x - 1, y + 19), (x + iw, y + 20 + ih), (0, 0, 0), 2)
            y += 20 + ih + 8

    def _camera_watch(self) -> None:
        """No camera frame for 2 s: say so on the picture (the last one, dimmed), not a frozen frame."""
        if not self.pub_overlay.get_subscription_count():
            return
        age = time.monotonic() - self.t_frame if self.t_frame else None
        if age is not None and age < 2.0:
            return
        W = self.overlay_w
        H = int(round(W * 0.75))
        card = (self.last_view * 0.35).astype(np.uint8) if self.last_view is not None else np.zeros((H, W, 3), np.uint8)
        H = card.shape[0]
        if self.overlay_text:            # else the semantics view says it, from /ugv/vision/status
            self._label(card, "CAMERA: " + (f"no frame for {age:.0f} s" if age is not None else "no frame yet"),
                        30, H // 2 - 20, 1.2)
            self._label(card, "USB cable / port? (the kernel log shows the camera disconnecting)", 30, H // 2 + 22, 0.7)
            self._label(card, f"the vehicle uses the LiDAR's way out only: {self.last.get('end', '')}",
                        30, H // 2 + 56, 0.6)
        ok, jpg = cv2.imencode(".jpg", card, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            m = CompressedImage(format="jpeg", data=jpg.tobytes())
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub_overlay.publish(m)

    @staticmethod
    def _label(img, text, x, y, scale=0.6, colour=WHITE, thick=1):
        cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
        cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)

    def _publish_bev(self) -> None:
        """From above, the vehicle pointing up: what the path was planned on, and the path."""
        if self.pose is None or not self.pub_bev.get_subscription_count() or \
                (self.mem.ox is None and self._fresh_obstacles() is None):   # the height grid needs no camera
            return
        rgb, to_px = render_bev(self.mem, self._fresh_obstacles(), self.pose)
        img = np.ascontiguousarray(rgb[..., ::-1])
        x0, y0, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        hl, hw = self.prm.half_length_m, self.prm.half_width_m
        corners = [(x0 + a * c - b * s, y0 + a * s + b * c) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]
        poly = np.array([to_px(px, py) for px, py in corners], np.int32)
        cv2.fillPoly(img, [poly], ORANGE)
        cv2.polylines(img, [poly], True, (0, 0, 0), 1, cv2.LINE_AA)
        if self.goal is not None:
            gu, gv = to_px(*self.goal)
            cu, cv_ = to_px(x0, y0)
            cv2.arrowedLine(img, (int(cu), int(cv_)), (int(gu), int(gv)), BLUE, 1, cv2.LINE_AA, tipLength=0.04)
        if len(self.path_pts) >= 2:
            line = np.array([to_px(p[0], p[1]) for p in self.path_pts], np.int32)
            col = {"lidar": MAGENTA, "route": BLUE}.get(self.last.get("source"), CYAN)
            cv2.polylines(img, [line], False, (0, 0, 0), 6, cv2.LINE_AA)
            cv2.polylines(img, [line], False, col, 3, cv2.LINE_AA)
        h = img.shape[0]
        end = self.last.get("end", "")
        for i, part in enumerate(end.split("; ") if self.last.get("source") == "lidar" else [f"ends: {end}"]):
            self._label(img, part, 8, 22 + 20 * i, 0.5)
        self._label(img, "path: cyan camera, magenta LiDAR way out, blue GPS route", 8, h - 42, 0.34)
        self._label(img, "white outline: the camera's road (hatched where the LiDAR has no height)", 8, h - 26, 0.34)
        self._label(img, "ground vs the vehicle's level: grey same, green higher, blue lower | red object, brown too steep",
                    8, h - 10, 0.34)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            m = CompressedImage(format="jpeg", data=jpg.tobytes())
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.odom_frame
            self.pub_bev.publish(m)

    def _publish_road(self) -> None:
        m = self.mem
        if m.ox is None:
            return
        g = OccupancyGrid()
        g.header.frame_id = self.odom_frame
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = float(m.res)
        g.info.width = g.info.height = m.n
        g.info.origin.position.x, g.info.origin.position.y = float(m.ox), float(m.oy)
        g.info.origin.orientation.w = 1.0
        occ = np.where(np.isnan(m.road), -1, np.round((1.0 - np.nan_to_num(m.road)) * 100)).astype(np.int8)
        occ[m.block >= 0.5] = 100
        g.data = occ.reshape(-1).tolist()
        self.pub_road.publish(g)


def main() -> None:
    rclpy.init()
    node = VisionPathNode()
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
