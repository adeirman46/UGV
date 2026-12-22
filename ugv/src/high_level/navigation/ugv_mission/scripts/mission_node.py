#!/usr/bin/env python3
"""Missions: the operator's points on the map -> a route -> Nav2, one sub-goal at a time.

    ros2 launch ugv_mission mission.launch.py

One planner, automatic per stretch: the route is a chain of segments.

  road      every stretch OpenStreetMap can route (osm.py) follows its roads,
            tracks and paths, with a waypoint at every junction and turn and
            every spacing_m.
  offroad   every stretch it cannot — a point off the network, no road
            between two points, no road data at all (a forest with only a
            start and a goal) — is driven by grid_planner.py's A* over
            everything the LiDAR has seen this mission, unknown ground assumed
            passable, replanned as the map fills in and whenever it gets stuck.

Either way, every tick the route's point `lookahead_m` ahead becomes a target,
subgoal.py picks the best reachable point toward it on the live terrain
costmap, and that goes to Nav2 (NavigateToPose: Smac + MPPI) as the goal. The
mission runs on the vehicle: a dropped Starlink link does not stop it.

Commands (/ugv/mission/command, std_msgs/String, JSON):
    {"cmd": "plan", "waypoints": [[lat, lon], ...], "spacing_m": 10,
     "from_vehicle": true}                       route preview -> READY
    {"cmd": "plan", "kml": "<kml ...>", ...}     the same, the stops from a KML file's points (osm.parse_kml)
    {"cmd": "start"} {"cmd": "pause"} {"cmd": "resume"} {"cmd": "abort"}
    {"cmd": "override"}                          the operator took the sticks (the console asked for MANUAL
                                                 itself): paused, without asking for HOLD; "resume" goes on
    {"cmd": "rth"}                               back along the breadcrumb trail
    {"cmd": "set_home"} {"cmd": "clear"}
    {"cmd": "fetch_osm", "center": [lat, lon], "radius_m": 3000}   cache roads for offline use
Each command carries the console's "src" (its id): while the drive node keeps a driver (/ugv/drive/state
"driver_lock", ugv_drive/driver_lock.py, 2026-12-17) only the driver's (D) are taken, fetch_osm aside.

Out:
    /ugv/mission/status    String JSON, 2 Hz: state, vehicle, progress, sub-goal
    /ugv/mission/geometry  String JSON, on change and every 5 s: waypoints, route, path, trail, home
    /ugv/mission/route_kml String, the planned route as KML (waypoints in driving order, stops, route lines),
                           latched; also written to kml_dir (route_<time>.kml and latest.kml)
    /ugv/drive/mode        "AUTO" on start / resume, "HOLD" on pause / abort / done
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, TwistWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from std_msgs.msg import Float32, Float64, String
from tf2_ros import Buffer, TransformListener

from ugv_mission import osm
from ugv_mission.geo import GeoFrame, LatLon, densify, haversine, offset, simplify_ll
from ugv_mission.grid_planner import TerrainMemory, astar
from ugv_mission.heading_cal import HeadingCal
from ugv_mission.subgoal import (Costmap, RouteTracker, SmoothAnchor, StuckDetector, TrackAligner,
                                 blend_onto, pivot_clear, route_window, select)

try:
    from nav2_msgs.action import FollowPath, NavigateToPose
except ImportError:  # pragma: no cover - Nav2 is in the image; this keeps planning usable without it
    FollowPath = NavigateToPose = None
try:
    from geographic_msgs.msg import GeoPoint
    from robot_localization.srv import FromLL
except ImportError:  # pragma: no cover
    FromLL = None

XY = Tuple[float, float]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# What the mission says when the vision node's path changes kind (its own hysteresis decides when: PathArbiter).
VISION_SAYS = {
    "camera": "following the road the camera sees",
    "route": "the camera has seen no road for a while: following the GPS route (vision path)",
    "lidar": "the way ahead is blocked: the LiDAR's way out",
}


class Tf2D:
    """A planar transform: p_target = t + R(yaw) p_source."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw

    @staticmethod
    def from_msg(tf) -> "Tf2D":
        t = tf.transform
        return Tf2D(t.translation.x, t.translation.y, yaw_of(t.rotation))

    def apply(self, p: XY) -> XY:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1])

    def inverse(self) -> "Tf2D":
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Tf2D(-(c * self.x + s * self.y), -(-s * self.x + c * self.y), -self.yaw)


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_node")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.osm_cache = os.path.expanduser(p("osm_cache_dir", osm.CACHE_DIR).value)
        self.osm_fetch = p("osm_allow_fetch", True).value
        self.osm_margin = p("osm_margin_m", 500.0).value
        self.spacing = p("spacing_m", 10.0).value
        self.kml_dir = os.path.expanduser(p("kml_dir", "~/.cache/ugv/missions").value)
        self.snap_max = p("snap_max_m", 60.0).value
        self.lookahead = p("lookahead_m", 8.0).value
        self.radii = list(p("subgoal_radii_m", [6.0, 8.5]).value)
        self.goal_tol = p("goal_tolerance_m", 2.5).value
        self.resend_dist = p("resend_dist_m", 1.5).value
        self.resend_s = p("resend_s", 5.0).value
        self.resend_min_s = p("resend_min_s", 2.0).value
        self.stick = p("subgoal_stick", 0.4).value
        self.detour_min_s = p("detour_min_s", 5.0).value
        # follow: the route itself goes to the controller (Nav2 follow_path, MPPI), which drives along it and
        # round what is on it; subgoal: a pose 6-8 m ahead to NavigateToPose (Smac plans, MPPI drives) each tick.
        self.drive_by = p("drive_by", "follow").value
        # The route lives in map (GPS); the vehicle is followed in odom (LiDAR odometry, smooth) through a
        # low-passed map -> odom: see SmoothAnchor. anchor_tau_s 0 = the raw transform, as before.
        self.odom_frame = p("odom_frame", "odom").value
        # Turning on the spot to face the route first (a tracked vehicle can; the controller drives like a car):
        # when the route leaves more than align_start_deg from the heading, at a standstill, with nothing lethal
        # in the circle the hull sweeps. 2026-12-10: the route left 85-110 deg to the right, the controller found
        # no forward way in its 1.5 s, crept at 0.1 m/s and gave up every 10 s.
        self.align_start = math.radians(p("align_start_deg", 35.0).value)
        self.align_done = math.radians(p("align_done_deg", 12.0).value)
        self.align_power = float(p("align_power", 1.0).value)        # x the drive's pivot_max_pct
        self.align_sweep = float(p("align_sweep_m", 1.6).value)      # the hull's corner radius (1.51, spec sheet) + margin
        self.align_timeout = float(p("align_timeout_s", 40.0).value)
        self.aligning = False
        self.align_flip = 1.0          # -1 if + turned it right: learned from the first seconds, kept
        self.t_align = 0.0
        self.align_err0 = 0.0
        self.align_checked = False
        snap = p("anchor_snap_m", 10.0).value
        self.anchor = SmoothAnchor(p("anchor_tau_s", 60.0).value, snap)
        # The heading. "track" (2026-12-10): from the vehicle's own track, its GPS fixes laid against its LiDAR
        # odometry (TrackAligner), no compass; until it has driven track_min_m it drives straight ahead, the way it
        # points, to learn it. "compass": the V6X's, through robot_localization's map -> odom (it read ~100 deg off
        # on the steel hull, and the route then lay to the side of a vehicle that faced straight down it).
        self.heading_source = p("heading_source", "compass").value
        self.heading_disagree = math.radians(p("heading_disagree_deg", 30.0).value)   # compass vs track: warn, no pivot
        self.heading_warned = False
        # The operator's heading calibration (2026-12-17, ugv_mission/heading_cal.py): the true heading on
        # /ugv/fcu/mag_cal_yaw (the console's Calibrate, mag_cal.sh), the compass calibrated to it by ugv_fcu, and
        # the heading read here must then hold it. Until then start / resume / rth are refused (with the compass
        # heading only: heading_source track needs no compass).
        self.require_hcal = bool(p("require_heading_cal", True).value)
        self.hcal = HeadingCal(p("heading_cal_tol_deg", 10.0).value, p("heading_cal_hold_s", 1.5).value,
                               p("heading_cal_timeout_s", 30.0).value, p("heading_cal_valid_s", 0.0).value)
        self.aligner = TrackAligner(p("track_min_m", 8.0).value, p("track_keep_m", 60.0).value)
        self.track_anchor = SmoothAnchor(p("track_tau_s", 10.0).value, snap)
        self.learn_from: Optional[Tuple[float, float, float]] = None   # odom pose where the straight run began
        self.learn_max_m = p("learn_max_m", 25.0).value
        self.follow_window = p("follow_window_m", 25.0).value
        self.follow_resend_s = p("follow_resend_s", 1.0).value
        self.follow_controller = p("follow_controller_id", "FollowPath").value
        self.vision_controller = p("vision_controller_id", "FollowVision").value
        # follow_source vision: the road SAM sees (vision_path_node) goes to the controller while it is fresh
        # and long enough; the route otherwise. The route still decides the way (the vision node's goal).
        self.follow_source = p("follow_source", "vision").value
        self.vision_max_age = p("vision_max_age_s", 1.0).value
        self.vision_min_m = p("vision_min_m", 4.0).value
        self.vision_resend_s = p("vision_resend_s", 0.5).value
        # Hysteresis between the camera's road and the GPS route (2026-12-14 "patah-patah", "no road seen ahead"
        # flickering: every switch was a new goal for another controller and a brake). On the camera: a fresh
        # but short path (cut before something) is still followed; the route only after vision_grace_s without a
        # usable one. Back to the camera after vision_return_s of good ones.
        self.vision_grace_s = p("vision_grace_s", 5.0).value
        # The GPS route to the controller starts at the vehicle and joins the route line over route_blend_m
        # (subgoal.blend_onto): the line is a few metres off the real road, steering at it went into the verge.
        self.route_blend_m = p("route_blend_m", 20.0).value
        self.vision_return_s = p("vision_return_s", 1.0).value
        self.vision_short_min_m = p("vision_short_min_m", 0.5).value
        self.vision_bad_since = None
        self.vision_good_since = None
        self.vision_stalled = False                # one stall on the camera's road already waited out
        self.vision_path: Optional[Path] = None
        self.vision_t = 0.0
        self.follow_src = ""                       # what went to the controller last: "vision" / "route"
        self.odom_max_speed = p("odom_max_speed_mps", 6.0).value   # faster is FAST-LIO2 lost, not driving
        # No LiDAR scan for this long while driving: stop (it is the only obstacle check; 2026-12-14 its driver
        # lost its UDP port to Nav2 at start-up and the stack ran without it). 0 = off.
        self.lidar_max_age = p("lidar_max_age_s", 1.5).value
        self.t_lidar = 0.0
        from rclpy.qos import qos_profile_sensor_data
        self.create_subscription(PointCloud2, p("lidar_topic", "/livox/lidar").value,
                                 lambda _m: setattr(self, "t_lidar", time.monotonic()), qos_profile_sensor_data)
        self.align_yaw_odom: Optional[float] = None   # turning on the spot to this odom yaw (the vision path's)
        self._odom_prev = None
        self.sent_route = None
        self.t_abort = 0.0
        self.t_detour = 0.0
        self.stuck_window = p("stuck_window_s", 40.0).value
        self.stuck_progress = p("stuck_progress_m", 1.5).value
        self.blocked_radius = p("blocked_radius_m", 4.0).value
        self.replan_s = p("replan_s", 10.0).value
        self.trail_step = p("trail_step_m", 2.0).value
        self.lethal = int(p("lethal_cost", 85).value)
        self.auto_mode = p("request_drive_mode", True).value
        self.wait_auto_s = p("wait_for_auto_s", 10.0).value
        self.memory = TerrainMemory(p("memory_res_m", 1.0).value, self.lethal)

        self._lock = threading.RLock()
        self.state = "IDLE"            # IDLE PLANNING READY STARTING RUNNING PAUSED DONE FAILED
        self.rth = False               # driving back along the trail
        self.segments_xy: List[Tuple[str, List[XY]]] = []
        self.seg_len: List[float] = []
        self.message = "no mission"
        self.busy = ""
        self.stops: List[LatLon] = []
        self.plan: Optional[osm.Plan] = None
        self.wp_along: List[float] = []
        self.frame: Optional[GeoFrame] = None
        self.route_xy: List[XY] = []
        self.tracker: Optional[RouteTracker] = None
        self.stuck = StuckDetector(self.stuck_window, self.stuck_progress)
        self.leg = 0
        self.path_xy: List[XY] = []
        self.t_plan = 0.0
        self.mem_version_planned = -1
        self.subgoal: Optional[Tuple[float, float, float]] = None   # map x, y, yaw
        self.target_xy: Optional[XY] = None
        self.remaining = 0.0
        self.avoid: List[Tuple[XY, float]] = []
        self.no_way_ticks = 0
        self.t_start = 0.0

        self.fix: Optional[Tuple[float, float, float, float]] = None   # lat, lon, hacc, t
        self.heading: Optional[float] = None
        self.t_heading = -1e9
        self.speed = 0.0
        self.home: Optional[LatLon] = None
        self.trail: List[LatLon] = []
        self.drive_state: dict = {}
        self.t_drive_state = -1e9
        self.costmap_msg: Optional[OccupancyGrid] = None
        self.costmap_used_stamp = None
        self.geometry_version = 0
        self.t_geometry = 0.0

        self.nav = ActionClient(self, NavigateToPose, p("nav_action", "navigate_to_pose").value) \
            if NavigateToPose else None
        self.follow = ActionClient(self, FollowPath, p("follow_action", "follow_path").value) \
            if FollowPath else None
        self.goal_handle = None
        self.nav_active = False
        self.nav_last = ""
        self.sent_at = 0.0
        self.sent_xy: Optional[XY] = None
        self.fromll = self.create_client(FromLL, p("fromll_service", "/fromLL").value) if FromLL else None

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        self.create_subscription(String, "/ugv/mission/command", self._on_command, 10)
        self.create_subscription(NavSatFix, p("fix_topic", "/ugv/gnss/fix").value, self._on_fix, 10)
        self.create_subscription(Imu, p("imu_topic", "/ugv/imu/data").value, self._on_imu, 10)
        self.create_subscription(Odometry, p("odom_topic", "/odometry/filtered").value, self._on_odom, 10)
        self.create_subscription(Odometry, p("gps_odom_topic", "/odometry/gps").value, self._on_gps_odom, 10)
        # The speed shown to the operator: the CUAV V6X's (EKF2: IMU + NEO 3 Pro GNSS), else the odometry's.
        self.create_subscription(TwistWithCovarianceStamped, p("velocity_topic", "/ugv/fcu/velocity").value,
                                 self._on_fcu_velocity, 10)
        self.t_fcu_speed = -1e9
        self.t_odom_speed = -1e9
        self.create_subscription(OccupancyGrid, p("costmap_topic", "/ugv/terrain/costmap").value,
                                 self._on_costmap, 2)
        self.create_subscription(String, "/ugv/drive/state", self._on_drive_state, 10)
        self.create_subscription(Float64, "/ugv/fcu/mag_cal_yaw", self._on_mag_cal_yaw, 1)
        self.create_subscription(String, "/ugv/fcu/mag_cal", self._on_mag_cal, 5)
        self.pub_status = self.create_publisher(String, "/ugv/mission/status", 10)
        self.pub_geometry = self.create_publisher(String, "/ugv/mission/geometry", 10)
        self.pub_mode = self.create_publisher(String, "/ugv/drive/mode", 10)
        self.pub_kml = self.create_publisher(String, "/ugv/mission/route_kml",
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / p("tick_hz", 2.0).value, self._tick)
        self.pub_pivot = self.create_publisher(Float32, "/ugv/drive/pivot", 10)
        # The exact path handed to the controller (rviz "Route followed"; what to look at when it will not go).
        self.pub_follow = self.create_publisher(Path, "/ugv/mission/follow_path", 2)
        self.create_subscription(Path, p("vision_path_topic", "/ugv/vision/path").value, self._on_vision_path, 2)
        # what the vision node's path is (camera road / GPS route / LiDAR way out): only for what the mission says
        self.vision_source = "camera"
        self.said_source = None
        self.create_subscription(String, p("vision_status_topic", "/ugv/vision/status").value,
                                 self._on_vision_status, 2)
        self.create_timer(0.1, self._pivot_tick)
        self.create_timer(0.5, self._publish_status)
        self.create_timer(0.5, self._publish_route_ahead)
        self.get_logger().info("mission node: waiting for commands on /ugv/mission/command")

    # ── small things ────────────────────────────────────────────────────────

    def _say(self, text: str, warn: bool = False) -> None:
        self.message = text
        # two call sites: rclpy raises (and the node dies) when one call site changes its severity
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def _fix_ll(self, max_age: float = 3.0) -> Optional[LatLon]:
        if self.fix and time.monotonic() - self.fix[3] < max_age:
            return (self.fix[0], self.fix[1])
        return None

    def _drive_mode(self) -> str:
        return self.drive_state.get("mode", "?")

    def _request_mode(self, mode: str) -> None:
        if not self.auto_mode:
            return
        if mode == "HOLD" and self._drive_mode() not in ("AUTO",):
            return                                    # never take a vehicle away from the remote / the joystick
        self.pub_mode.publish(String(data=mode))

    def _lookup(self, target: str, source: str) -> Optional[Tf2D]:
        try:
            return Tf2D.from_msg(self.tf.lookup_transform(target, source, Time()))
        except Exception:  # noqa: BLE001 — any TF failure: not now
            return None

    def _anchor_tf(self) -> Optional[Tf2D]:
        """map -> odom: from the GPS track (heading_source track) or the compass's, low-passed; None until known."""
        v = self.track_anchor.value if self.heading_source == "track" else self.anchor.value
        return Tf2D(*v) if v else None

    def _update_anchor(self) -> None:
        now = time.monotonic()
        sol = self.aligner.solve()                     # always: in compass mode, the cross-check
        if sol is not None:
            first = self.track_anchor.value is None
            self.track_anchor.update(sol, now)
            if first:
                self._say(f"heading from the GPS track: {self.aligner.track_length():.0f} m driven, "
                          f"fit {self.aligner.last_rms:.1f} m")
        cur = self._lookup(self.map_frame, self.odom_frame)
        if cur is not None:
            self.anchor.update((cur.x, cur.y, cur.yaw), now)

    def _heading_gap(self) -> Optional[float]:
        """Compass (map -> odom) against the GPS track, radians; None until the track has one."""
        a, t = self.anchor.value, self.track_anchor.value
        if a is None or t is None:
            return None
        d = a[2] - t[2]
        return math.atan2(math.sin(d), math.cos(d))

    def _track_heading(self) -> Optional[float]:
        """The vehicle's compass heading from the GPS track (None until known)."""
        a = self.track_anchor.value
        ob = self._lookup(self.odom_frame, self.base_frame) if a else None
        if a is None or ob is None:
            return None
        return (90.0 - math.degrees(a[2] + ob.yaw)) % 360.0

    def _robot(self) -> Optional[Tuple[float, float, float]]:
        """The vehicle in map: its odometry pose through the low-passed map -> odom, so the GPS's wander does
        not move it about along the route; straight from TF without an anchor."""
        a = self._anchor_tf()
        if a is not None:
            ob = self._lookup(self.odom_frame, self.base_frame)
            if ob is not None:
                x, y = a.apply((ob.x, ob.y))
                return (x, y, ob.yaw + a.yaw)
        t = self._lookup(self.map_frame, self.base_frame)
        return (t.x, t.y, t.yaw) if t else None

    def _changed(self) -> None:
        self.geometry_version += 1
        self.t_geometry = 0.0

    # ── inputs ──────────────────────────────────────────────────────────────

    def _on_fix(self, m: NavSatFix) -> None:
        if m.status.status < 0 or not math.isfinite(m.latitude):
            return
        hacc = math.sqrt(m.position_covariance[0]) if m.position_covariance_type else float("nan")
        with self._lock:
            self.fix = (m.latitude, m.longitude, hacc, time.monotonic())
            ll = (m.latitude, m.longitude)
            if not self.trail or haversine(self.trail[-1], ll) >= self.trail_step:
                if not (hacc == hacc and hacc > 10.0):        # a poor fix does not go in the trail
                    self.trail.append(ll)
                    if len(self.trail) > 20000:
                        self.trail = self.trail[-20000:]
            if self.home is None:
                self.home = ll
                self._changed()

    def _on_imu(self, m: Imu) -> None:
        q = m.orientation
        if q.w == 0 and q.x == 0 and q.y == 0 and q.z == 0:
            return
        self.heading = (90.0 - math.degrees(yaw_of(q))) % 360.0     # ENU yaw -> compass
        self.t_heading = time.monotonic()

    def _on_gps_odom(self, m: Odometry) -> None:
        """Each GPS fix (map: east-north) with the odometry pose of its moment: the track the heading comes from.
        Driving by hand teaches it too."""
        try:
            t = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time.from_msg(m.header.stamp))
        except Exception:  # noqa: BLE001 — not buffered for that stamp: the latest
            try:
                t = self.tf.lookup_transform(self.odom_frame, self.base_frame, Time())
            except Exception:  # noqa: BLE001
                return
        o = Tf2D.from_msg(t)
        with self._lock:
            if self.aligner.pairs:
                last = self.aligner.pairs[-1][0]
                if math.hypot(o.x - last[0], o.y - last[1]) > 20.0:      # the odometry restarted: start over
                    self.aligner.pairs.clear()
            self.aligner.add((o.x, o.y), (m.pose.pose.position.x, m.pose.pose.position.y))

    def _on_odom(self, m: Odometry) -> None:
        if time.monotonic() - self.t_fcu_speed > 1.0:
            self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
            self.t_odom_speed = time.monotonic()

    def _on_fcu_velocity(self, m: TwistWithCovarianceStamped) -> None:
        v = m.twist.twist.linear.x
        if math.isfinite(v):
            self.speed, self.t_fcu_speed = v, time.monotonic()

    def _on_costmap(self, m: OccupancyGrid) -> None:
        self.costmap_msg = m

    def _on_drive_state(self, m: String) -> None:
        try:
            self.drive_state = json.loads(m.data)
            self.t_drive_state = time.monotonic()
        except ValueError:
            pass

    def _not_the_driver(self, cmd: str, c: dict) -> str:
        """Why a command is refused: it is not from the console that is the driver (D); "" if it may go."""
        ds = self.drive_state
        if cmd == "fetch_osm" or not ds.get("driver_lock") or time.monotonic() - self.t_drive_state > 2.0:
            return ""                                  # no driver lock (or no drive node): as before
        drv = ds.get("driver") or {}
        if drv.get("id") and c.get("src") == drv.get("id"):
            return ""
        return (f"refused '{cmd}': only the driver (D) commands the mission"
                + (f" ({drv.get('name') or 'another console'} is the driver)" if drv.get("id") else ": no console is the driver"))

    def _on_mag_cal_yaw(self, m: Float64) -> None:
        if not math.isfinite(m.data):
            return
        with self._lock:
            self.hcal.request(m.data, time.monotonic())
        self.get_logger().info(f"heading calibration: the vehicle points {m.data % 360.0:.1f} deg (the operator); "
                               f"the compass read {self.heading if self.heading is None else round(self.heading, 1)}")

    def _on_mag_cal(self, m: String) -> None:
        """ugv_fcu's answer to the calibration: the V6X refused it, or it failed there (no GPS, armed ...)."""
        try:
            a = json.loads(m.data)
        except ValueError:
            return
        with self._lock:
            self.hcal.fcu_said(str(a.get("state", "")), str(a.get("text", "")))

    def _hcal_required(self) -> bool:
        return self.require_hcal and self.heading_source == "compass"

    def _hcal_refused(self) -> bool:
        """Say why and True when the vehicle may not drive itself yet: no heading calibration that held."""
        why = self.hcal.refusal(time.monotonic()) if self._hcal_required() else ""
        if why:
            self._say(f"refused: {why}", warn=True)
        return bool(why)

    def _on_command(self, m: String) -> None:
        try:
            c = json.loads(m.data)
            cmd = c.get("cmd", "")
        except (ValueError, AttributeError):
            self._say(f"bad command: {m.data[:80]}", warn=True)
            return
        with self._lock:
            handler = getattr(self, f"_cmd_{cmd}", None)
            if handler is None:
                self._say(f"unknown command '{cmd}'", warn=True)
                return
            why = self._not_the_driver(cmd, c)
            if why:
                self._say(why, warn=True)
                return
            handler(c)

    # ── commands ────────────────────────────────────────────────────────────

    def _cmd_plan(self, c: dict) -> None:
        if self.state in ("RUNNING", "STARTING"):
            self._say("a mission is running: pause or abort it first", warn=True)
            return
        if c.get("kml"):
            try:
                pts = osm.parse_kml(str(c["kml"]))
            except ValueError as exc:
                self._say(f"KML: {exc}", warn=True)
                return
        else:
            pts = [(float(a), float(b)) for a, b in c.get("waypoints", [])]
        here = self._fix_ll()
        if c.get("from_vehicle", True) and here:
            pts = [here] + pts
        if len(pts) < 2:
            self._say("need a start and a goal (no GPS fix: put the start on the map)", warn=True)
            return
        spacing = float(c.get("spacing_m", self.spacing))
        self.stops, self.rth = pts, False
        self.state, self.busy = "PLANNING", "planning"
        self._say(f"planning through {len(pts)} points ...")
        threading.Thread(target=self._plan_thread, args=(list(pts), spacing), daemon=True).start()

    def _plan_thread(self, stops: List[LatLon], spacing: float) -> None:
        """Roads where OSM has them, off-road where it does not: decided per stretch, not by the operator."""
        notes = []
        bbox = osm.bbox_around(stops, self.osm_margin)
        doc, how = osm.get_area(bbox, self.osm_cache, self.osm_fetch)
        if doc is None:
            notes.append(f"no road data here ({how}): the whole route is off-road")
            # The operator's spacing, as on roads (this was at least 25 m: 5 m asked gave a waypoint every ~23 m).
            plan = osm.offroad_plan(stops, max(spacing, 2.0))
        else:
            graph = osm.RoadGraph.from_overpass(doc)
            plan = graph.plan(stops, spacing_m=spacing, snap_max_m=self.snap_max)
            notes.append(f"roads from {how}")
        plan.notes = notes + plan.notes
        # Where each waypoint sits along the route, for "next waypoint" in the status.
        cum = [0.0]
        for a, b in zip(plan.route, plan.route[1:]):
            cum.append(cum[-1] + haversine(a, b))
        along = []
        for w in plan.waypoints:
            k = min(range(len(plan.route)), key=lambda i: haversine(plan.route[i], w.ll())) if plan.route else 0
            along.append(cum[k] if plan.route else 0.0)
        kml_note = self._save_kml(plan, stops)
        with self._lock:
            if self.state != "PLANNING":
                return
            self.plan, self.wp_along = plan, along
            self.state, self.busy = "READY", ""
            road, off = self._split(plan)
            self._say(f"route ready: {plan.length_m / 1000:.2f} km ({road / 1000:.2f} on roads, "
                      f"{off / 1000:.2f} off-road), {len(plan.waypoints)} waypoints"
                      + ("; " + "; ".join(notes) if notes else "") + kml_note)
            self._changed()

    def _save_kml(self, plan, stops: List[LatLon]) -> str:
        """The route as KML: published (latched) on /ugv/mission/route_kml, and written to kml_dir as
        route_<time>.kml and latest.kml. '' or '; KML <file>' for the status, or why it could not be written."""
        stamp = time.strftime("%Y%m%d_%H%M%S")
        text = osm.route_kml(plan, f"UGV mission {stamp} ({len(stops)} stops)")
        self.pub_kml.publish(String(data=text))
        try:
            os.makedirs(self.kml_dir, exist_ok=True)
            name = f"route_{stamp}.kml"
            for fn in (name, "latest.kml"):
                tmp = os.path.join(self.kml_dir, fn + ".tmp")
                with open(tmp, "w") as f:
                    f.write(text)
                os.replace(tmp, os.path.join(self.kml_dir, fn))
            return f"; KML {name}"
        except OSError as exc:
            self.get_logger().warn(f"KML not written to {self.kml_dir}: {exc}")
            return ""

    def _cmd_start(self, _c: dict) -> None:
        if self.state not in ("READY", "PAUSED", "DONE", "FAILED") or self.plan is None:
            self._say("nothing to start: plan a route first", warn=True)
            return
        if self._hcal_refused():
            return
        if self.state == "PAUSED" and self.route_xy:
            self._cmd_resume(_c)
            return
        self.state, self.busy = "STARTING", "locating"
        self._say("starting: tying GPS to the map ...")
        self._calibrate_frame(self._begin)

    def _begin(self, frame: Optional[GeoFrame], why: str) -> None:
        with self._lock:
            if self.state != "STARTING":
                return
            self.busy = ""
            if frame is None:
                self.state = "FAILED"
                self._say(f"cannot start: {why}", warn=True)
                return
            self.frame = frame
            self.memory = TerrainMemory(self.memory.res, self.lethal)
            self.avoid, self.leg, self.no_way_ticks = [], 0, 0
            self.learn_from = None
            segs = self.plan.segments or [("offroad", [self.plan.route[0], self.plan.route[-1]])]
            self.segments_xy = [(kind, [frame.to_map(q) for q in pts]) for kind, pts in segs]
            self.seg_len = [sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
                            for _, pts in self.segments_xy]
            self._start_segment("start")
            self.stuck.reset(time.monotonic(), math.inf)
            self.state, self.t_start = "RUNNING", time.monotonic()
            self._request_mode("AUTO")
            self._say(f"mission running: {len(self.segments_xy)} part(s), now {self._kind_text()} "
                      f"(GPS->map: {frame.source})" + (f" — {why}" if why else ""))
            self._changed()

    def _kind(self) -> str:
        return self.segments_xy[self.leg][0] if self.segments_xy else ""

    def _kind_text(self) -> str:
        return {"road": "on the road", "offroad": "off-road", "trail": "back along the trail"}.get(self._kind(), "")

    @staticmethod
    def _split(plan) -> Tuple[float, float]:
        """Metres on roads and off-road in a plan."""
        road = off = 0.0
        for kind, pts in plan.segments:
            d = sum(haversine(a, b) for a, b in zip(pts, pts[1:]))
            if kind == "offroad":
                off += d
            else:
                road += d
        return road, off

    def _start_segment(self, why: str) -> None:
        """Drive the current segment: follow it if it is a road (or the trail), plan it if it is off-road."""
        kind, pts = self.segments_xy[self.leg]
        if kind == "offroad":
            self._replan_offroad(why)
        else:
            self.route_xy = densify(pts, 1.0)
            self.path_xy = []
            self.tracker = RouteTracker(self.route_xy, self.lookahead, self._tol())
        self.stuck.reset(time.monotonic(), math.inf)
        self._changed()

    def _tol(self) -> float:
        """At the last segment's end: the goal tolerance. Between segments: a little looser, so the vehicle
        flows on into the next one instead of stopping on the joint."""
        return self.goal_tol if self.leg >= len(self.segments_xy) - 1 else max(self.goal_tol, 5.0)

    def _cmd_pause(self, _c: dict) -> None:
        if self.state not in ("RUNNING", "STARTING"):
            return
        self.state = "PAUSED"
        self._cancel_nav()
        self._request_mode("HOLD")
        self._say("paused")

    def _cmd_override(self, _c: dict) -> None:
        """The operator took the sticks during the mission (the console, AUTONOMOUS) and asked for MANUAL itself.
        Paused like "pause", but WITHOUT asking for HOLD: sent after the console's MANUAL, a HOLD would take the drive
        back from the operator's sticks. "resume" goes on from where the operator left the vehicle (the stuck timer
        restarts there; the route tracker finds its place again)."""
        if self.state not in ("RUNNING", "STARTING"):
            return
        self.state = "PAUSED"
        self._stop_pivot()
        self._cancel_nav()
        self._say("paused: the operator took over (the console drives); Resume gives the drive back to the mission")

    def _cmd_resume(self, _c: dict) -> None:
        self.learn_from = None
        if self.state != "PAUSED" or not self.route_xy and not self.path_xy:
            self._say("nothing to resume", warn=True)
            return
        if self._hcal_refused():
            return
        self.state, self.t_start = "RUNNING", time.monotonic()
        self.stuck.reset(time.monotonic(), math.inf)
        self._request_mode("AUTO")
        self._say("resumed")

    def _cmd_abort(self, _c: dict) -> None:
        was = self.state
        self._cancel_nav()
        if was in ("RUNNING", "STARTING", "PAUSED"):
            self._request_mode("HOLD")
        self.state = "READY" if self.plan else "IDLE"
        self.route_xy, self.path_xy, self.tracker, self.subgoal, self.target_xy = [], [], None, None, None
        self._say("mission aborted")
        self._changed()

    def _cmd_clear(self, c: dict) -> None:
        self._cmd_abort(c)
        self.plan, self.stops, self.wp_along, self.state = None, [], [], "IDLE"
        self._say("cleared")
        self._changed()

    def _cmd_set_home(self, _c: dict) -> None:
        here = self._fix_ll()
        if not here:
            self._say("no GPS fix: home not set", warn=True)
            return
        self.home = here
        self._say(f"home set: {here[0]:.6f}, {here[1]:.6f}")
        self._changed()

    def _cmd_rth(self, _c: dict) -> None:
        here = self._fix_ll()
        if not here or not self.home:
            self._say("return home needs a GPS fix and a home", warn=True)
            return
        if self._hcal_refused():                       # before the plan is replaced by the way home
            return
        self._cancel_nav()
        # Back along the way it came: ground already driven over is the safest there is. The trail is cut at
        # the point nearest to the vehicle, then reversed to home.
        trail = simplify_ll(self.trail, 3.0)
        if len(trail) >= 2:
            k = min(range(len(trail)), key=lambda i: haversine(trail[i], here))
            back = [here] + trail[:k + 1][::-1]
            if haversine(back[-1], self.home) > 3.0:
                back.append(self.home)
        else:
            back = [here, self.home]
        plan = osm.Plan(route=back, length_m=sum(haversine(a, b) for a, b in zip(back, back[1:])))
        plan.waypoints = [osm.Waypoint(here[0], here[1], "start"), osm.Waypoint(self.home[0], self.home[1], "goal",
                                                                                 "home")]
        plan.legs = [{"kind": "trail", "length_m": round(plan.length_m, 1)}]
        plan.segments = [("trail", back)]
        self.plan, self.stops, self.rth, self.wp_along = plan, [here, self.home], True, [0.0, plan.length_m]
        self.state = "READY"
        self._say(f"return home: {plan.length_m:.0f} m back along the trail")
        self._cmd_start({})

    def _cmd_fetch_osm(self, c: dict) -> None:
        if "bbox" in c:
            bbox = tuple(float(v) for v in c["bbox"])
        else:
            center = tuple(c.get("center") or (self._fix_ll() or (None, None)))
            if center[0] is None:
                self._say("fetch_osm: give a center or wait for a GPS fix", warn=True)
                return
            r = float(c.get("radius_m", 3000.0))
            bbox = osm.bbox_around([offset(center, -r, -r), offset(center, r, r)], 0.0)
        self.busy = "downloading roads"
        self._say("downloading roads (OpenStreetMap) ...")

        def run():
            try:
                doc = osm.fetch_area(bbox, self.osm_cache)
                n = sum(1 for e in doc.get("elements", []) if e.get("type") == "way")
                text = f"roads cached for offline use: {n} ways"
                warn = False
            except Exception as exc:  # noqa: BLE001
                text, warn = f"road download failed: {exc}", True
            with self._lock:
                self.busy = ""
                self._say(text, warn)
        threading.Thread(target=run, daemon=True).start()

    # ── GPS <-> map ─────────────────────────────────────────────────────────

    def _calibrate_frame(self, done) -> None:
        """navsat_transform's fromLL on the vehicle's fix and a point 100 m north; or, without it, assume an
        ENU-aligned map anchored where the vehicle is."""
        here = self._fix_ll()
        robot = self._robot()
        if here is None:
            done(None, "no GPS fix")
            return
        if robot is None:
            done(None, f"no {self.map_frame} -> {self.base_frame} transform (is localization running?)")
            return
        if self.fromll is None or not self.fromll.service_is_ready():
            done(GeoFrame.from_pose(here, robot[:2]), "navsat_transform's fromLL not available: map assumed ENU")
            return
        north = offset(here, 0.0, 100.0)
        results = {}

        def ask(name, ll):
            req = FromLL.Request()
            req.ll_point = GeoPoint(latitude=ll[0], longitude=ll[1], altitude=0.0)
            fut = self.fromll.call_async(req)

            def got(f, name=name):
                try:
                    pnt = f.result().map_point
                    results[name] = (pnt.x, pnt.y)
                except Exception as exc:  # noqa: BLE001
                    results[name] = exc
                if len(results) == 2:
                    if any(isinstance(v, Exception) for v in results.values()):
                        done(GeoFrame.from_pose(here, robot[:2]), "fromLL failed: map assumed ENU")
                    else:
                        done(GeoFrame.from_two_points(here, results["d"], results["n"]), "")
            fut.add_done_callback(got)
        ask("d", here)
        ask("n", north)

    # ── execution ───────────────────────────────────────────────────────────

    def _replan_offroad(self, why: str) -> None:
        """A* from the vehicle to the end of the current off-road segment, over the terrain memory."""
        robot = self._robot()
        if robot is None or not self.segments_xy:
            return
        goal = self.segments_xy[self.leg][1][-1]
        path, how = astar(self.memory, robot[:2], goal)
        self.t_plan, self.mem_version_planned = time.monotonic(), self.memory.version
        if path is None:
            self._say(f"off-road: {how}", warn=True)
            return
        self.path_xy = densify(path, 1.0)
        self.route_xy = self.path_xy
        self.tracker = RouteTracker(self.route_xy, self.lookahead, self._tol())
        if how != "ok" or why not in ("start", "timer"):
            self._say(f"off-road path replanned ({why}): {how}")
        self._changed()

    def _detour(self, robot) -> None:
        """Road / trail: the way ahead is blocked. A* round it to a route point ~30 m further, then rejoin."""
        if not self.tracker:
            return
        i = self.tracker.i
        cum = self.tracker.cum
        j = i
        while j < len(self.route_xy) - 1 and cum[j] - cum[i] < 30.0:
            j += 1
        self.t_detour = time.monotonic()
        path, how = astar(self.memory, robot[:2], self.route_xy[j], margin_m=40.0)
        if path is None:
            self._say(f"blocked and no detour: {how}", warn=True)
            return
        self.route_xy = densify(path, 1.0) + self.route_xy[j + 1:]
        self.path_xy = densify(path, 1.0)
        self.tracker = RouteTracker(self.route_xy, self.lookahead, self._tol())
        self._say(f"detour round a blockage: {how}")
        self._changed()

    def _update_memory(self) -> Optional[Tuple[Costmap, Tf2D]]:
        """The latest terrain costmap into the mission's memory (in map). Returns it and costmap->map."""
        m = self.costmap_msg
        if m is None:
            return None
        to_map = self._anchor_tf() if m.header.frame_id == self.odom_frame else None
        to_map = to_map or self._lookup(self.map_frame, m.header.frame_id)
        if to_map is None:
            return None
        info = m.info
        cm = Costmap(info.width, info.height, info.resolution, info.origin.position.x, info.origin.position.y,
                     m.data)
        stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
        if stamp != self.costmap_used_stamp:
            self.costmap_used_stamp = stamp
            newly = self.memory.add_observation((*to_map.apply((x, y)), c) for x, y, c in cm.cells(stride=2))
            ahead = self.route_xy[self.tracker.i:self.tracker.i + 60] if self.tracker else []
            if newly and ahead and self.memory.path_blocked(ahead, inflate_m=0.5):
                robot = self._robot()
                if self._kind() == "offroad":
                    self._replan_offroad("new obstacle on the path")
                elif robot is not None and self.drive_by != "follow" \
                        and time.monotonic() - self.t_detour > self.detour_min_s:
                    self._detour(robot)                    # a road blocked (a fallen tree): round it, then back on
        return cm, to_map

    def _odom_sane(self) -> bool:
        """False when the odometry (FAST-LIO2) moved faster than this vehicle can: on 2026-12-13 the LiDAR's
        scans came empty for a while, FAST-LIO2 ran on its IMU alone and its pose went 100 km away. Then the
        route, the costmap and the vision path in odom are all wrong: stop, rather than drive on them."""
        ob = self._lookup(self.odom_frame, self.base_frame)
        now = time.monotonic()
        if ob is None:
            return True
        prev, self._odom_prev = self._odom_prev, (ob.x, ob.y, now)
        if prev is None or now - prev[2] <= 0:
            return True
        v = math.hypot(ob.x - prev[0], ob.y - prev[1]) / (now - prev[2])
        if v <= self.odom_max_speed:
            return True
        if self.state in ("RUNNING", "STARTING"):
            self.state = "PAUSED"
            self._cancel_nav()
            self._request_mode("HOLD")
            self._say(f"stopped: the LiDAR odometry jumped ({v:.0f} m/s), FAST-LIO2 has lost track. Restart the "
                      "stack (./scripts/run/system/restart.sh --no-flash) and keep the LiDAR uncovered", warn=True)
        return False

    def _lidar_ok(self) -> bool:
        """False (and the vehicle stopped) when the LiDAR has been silent for lidar_max_age_s while driving."""
        if self.lidar_max_age <= 0 or self.state not in ("RUNNING", "STARTING"):
            return True
        age = time.monotonic() - self.t_lidar if self.t_lidar else math.inf
        if age <= self.lidar_max_age:
            return True
        self.state = "PAUSED"
        self._cancel_nav()
        self._request_mode("HOLD")
        self._say("stopped: no LiDAR scan for " + (f"{age:.0f} s" if math.isfinite(age) else "the whole run")
                  + " (no obstacle check). Restart the stack (./scripts/run/system/restart.sh --no-flash); "
                  "it says if the LiDAR's ports were taken", warn=True)
        return False

    def _tick(self) -> None:
        with self._lock:
            self._update_anchor()                  # always, so it has settled by the time a mission starts
            if not self._odom_sane():
                return
            if not self._lidar_ok():
                return
            if self.state != "RUNNING":
                return
            now = time.monotonic()
            mode = self._drive_mode()
            if mode != "AUTO":
                self._cancel_nav()
                if mode == "RC" and now - self.t_start > 2.0 and self.drive_state.get("events"):
                    last = self.drive_state["events"][-1]["text"]
                    if now - self.t_start > self.wait_auto_s or "remote" in last or "refused" in last:
                        self.state = "PAUSED"
                        self._say(f"paused: the drive is not in AUTO ({last})", warn=True)
                        return
                self.message = f"waiting for the drive to be in AUTO (now {mode})"
                return
            robot = self._robot()
            if robot is None:
                self.message = f"no {self.map_frame} -> {self.base_frame}: localization?"
                self._cancel_nav()
                return
            got = self._update_memory()
            if self._kind() == "offroad" and now - self.t_plan > self.replan_s:
                self._replan_offroad("timer")
            if not self.tracker:
                return
            target, done, remaining = self.tracker.update(robot[:2])
            self.target_xy = target
            self.remaining = remaining + sum(self.seg_len[self.leg + 1:])
            if done:
                if self.leg + 1 < len(self.segments_xy):
                    self.leg += 1
                    self._start_segment("next segment")
                    self._say(f"part {self.leg + 1} of {len(self.segments_xy)}: {self._kind_text()}")
                    return
                self._cancel_nav()
                self._request_mode("HOLD")
                self.state, self.subgoal = "DONE", None
                self._say("mission complete: arrived" + (" home" if self.rth else ""))
                self._changed()
                return
            if self.stuck.update(now, remaining):
                self._remaining_at_stall = remaining
                self._on_stuck(robot)
                return
            if self.vision_stalled and remaining < getattr(self, "_remaining_at_stall", math.inf) - 5.0:
                self.vision_stalled = False          # it moved 5 m on: the next stall waits again
            if self.drive_by == "follow":
                if self.heading_source == "track" and self.track_anchor.value is None:
                    self._learn_heading()
                    return
                if self._align(robot, target, got):
                    return
                self.message = f"{remaining:.0f} m to go"
                self._follow()
                return
            if got is None:
                self.message = "no terrain costmap: driving to the route point directly"
                self._send_goal(target, math.atan2(target[1] - robot[1], target[0] - robot[0]))
                return
            cm, to_map = got
            to_cm = to_map.inverse()
            r_cm, t_cm = to_cm.apply(robot[:2]), to_cm.apply(target)
            avoid = [(to_cm.apply(p), r) for p, r in self.avoid]
            prev = to_cm.apply(self.subgoal[:2]) if self.subgoal and self.nav_active else None
            sg = select(cm, r_cm, t_cm, radii=self.radii, lethal=self.lethal, avoid=avoid,
                        memory=lambda x, y: 2.0 if self.memory.key(*to_map.apply((x, y))) in self.memory.blocked
                        else 0.0, prev=prev, w_stick=self.stick)
            if sg is None:
                # Nothing passed the quick look (three rays abreast, from 1.6 m out, on the raw terrain map).
                # Nav2's Smac, with the real footprint, may still find a way: the route point goes to it as it
                # is. Stuck (it marks the ground blocked) only when nothing moves for stuck_window, or Nav2
                # aborts (_on_result keeps the sub-goals off that spot). This used to call stuck after 3 s, and
                # every 3 s after: the marks walled the vehicle in where it stood (2026-12-10).
                self.no_way_ticks += 1
                self.message = "no clear way in view: Nav2 is looking for one"
                self._send_goal(target, self._route_yaw(target, math.atan2(target[1] - robot[1],
                                                                           target[0] - robot[0])))
                return
            self.no_way_ticks = 0
            x, y = to_map.apply((sg.x, sg.y))
            self.message = f"{remaining:.0f} m to go"
            self._send_goal((x, y), self._route_yaw((x, y), sg.yaw + to_map.yaw))

    def _publish_route_ahead(self) -> None:
        """The GPS/OSM route ahead (follow_window_m), twice a second whenever a mission is loaded, not only while
        a FollowPath goal is being sent: the vision node takes the waypoint's direction from it before the start,
        while turning on the spot, and between goals (2026-12-14: "ditambahkan sama gps, path lebih stabil")."""
        tracker = getattr(self, "tracker", None)
        if tracker is None:
            return
        try:
            win = route_window(tracker, self.follow_window)
        except Exception:                          # noqa: BLE001 - a route being replaced
            return
        if len(win) < 2:
            return
        a = self._anchor_tf()
        path = Path()
        path.header.frame_id = self.odom_frame if a else self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        if a is not None:
            inv = a.inverse()
            win = [(*inv.apply((x, y)), yaw - a.yaw) for x, y, yaw in win]
        for x, y, yaw in win:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        self.pub_follow.publish(path)

    def _follow(self) -> None:
        """Route following. The route itself, from the vehicle to follow_window_m on, goes to the controller
        (Nav2's follow_path: MPPI) as the path to drive; MPPI goes round what is on it inside its local costmap.
        No planner in between: Smac planned a new path to a new pose 6-8 m ahead every second, over a costmap
        that flickers, and the vehicle weaved and stopped (2026-12-10). Sent again every follow_resend_s as the
        window moves on, and at once when the route changes (a detour after stuck, an off-road replan)."""
        now = time.monotonic()
        if self.follow is None:
            self.message = "Nav2 FollowPath action type missing"
            return
        changed = self.route_xy is not self.sent_route
        vision = self._vision_choice(now)
        if isinstance(vision, str):           # "HOLD": stopped, waiting on the camera's road
            if self.nav_active:
                self._cancel_nav()
                self.message = "waiting: the way ahead is blocked (camera road)"
            return
        resend = self.vision_resend_s if vision is not None else self.follow_resend_s
        if self.nav_active and not changed and now - self.sent_at < resend \
                and (vision is not None) == (self.follow_src == "vision"):
            return
        if not self.nav_active and not changed and now - self.t_abort < 2.0:
            return                          # it just gave up here (no progress): a breath before asking again
        if not self.follow.server_is_ready():
            self.message = "Nav2 (follow_path) is not up"
            return
        win = route_window(self.tracker, self.follow_window)
        if len(win) < 2:
            return
        rob = self._robot()
        if rob is not None and self.route_blend_m > 0:   # start where the vehicle is, join the line gently
            win = blend_onto(win, (rob[0], rob[1]), self.route_blend_m)
        end_map = (win[-1][0], win[-1][1])
        self.subgoal = win[-1]                     # in map, for the status and the console
        a = self._anchor_tf()
        path = Path()
        path.header.frame_id = self.odom_frame if a else self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        if a is not None:                          # map -> odom: the inverse of the anchor
            inv = a.inverse()
            win = [(*inv.apply((x, y)), yaw - a.yaw) for x, y, yaw in win]
        for x, y, yaw in win:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        self.pub_follow.publish(path)              # the route ahead: also the vision node's goal direction
        goal = FollowPath.Goal()
        if vision is not None:
            vision.header.stamp = path.header.stamp
            goal.path = vision
            if self.follow_src != "vision" or self.vision_source != self.said_source:
                self._say(VISION_SAYS.get(self.vision_source, "following the road the camera sees"))
                self.said_source = self.vision_source
            self.follow_src = "vision"
        else:
            goal.path = path
            if self.follow_src == "vision":
                self._say("no usable vision path for %.0f s: following the GPS route (Nav2 FollowPath)"
                          % self.vision_grace_s)
                self.said_source = None
            self.follow_src = "route"
        goal.controller_id = self.vision_controller if self.follow_src == "vision" else self.follow_controller
        end = end_map
        self.sent_at, self.sent_xy, self.nav_active, self.sent_route = now, end, True, self.route_xy
        fut = self.follow.send_goal_async(goal)
        fut.add_done_callback(lambda f, xy=end: self._on_goal_response(f, xy))

    def _on_vision_path(self, msg: Path) -> None:
        self.vision_path, self.vision_t = msg, time.monotonic()

    def _on_vision_status(self, msg: String) -> None:
        try:
            self.vision_source = str(json.loads(msg.data).get("source") or "camera")
        except (ValueError, AttributeError):
            pass

    def _vision_ok(self, now: float, min_m: Optional[float] = None) -> Optional[Path]:
        """The vision path, if following it now: follow_source vision, fresh, long enough, in a frame Nav2 has."""
        v = self.vision_path
        if self.follow_source != "vision" or v is None or now - self.vision_t > self.vision_max_age:
            return None
        if len(v.poses) < 2 or v.header.frame_id != self.odom_frame:
            return None
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in v.poses]
        if sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])) < \
                (self.vision_min_m if min_m is None else min_m):
            return None
        return v

    def _vision_choice(self, now: float) -> Optional[Path]:
        """_vision_ok with hysteresis (vision_grace_s / vision_return_s): None = follow the GPS route."""
        good = self._vision_ok(now)
        if self.follow_src == "vision":
            if good is not None:
                self.vision_bad_since = None
                return good
            if self.vision_bad_since is None:
                self.vision_bad_since = now
            short = self._vision_ok(now, self.vision_short_min_m)
            within = now - self.vision_bad_since < self.vision_grace_s
            if short is not None and within:
                return short                  # the camera's road, cut short: it ends where it has to
            if within:                        # blocked right ahead / a moment without a path: stop and WAIT for
                return "HOLD"                 # the way out, not the GPS route on the terrain costmap (2026-12-14:
            return None                       # "collision ahead", patience exceeded, abort: stop-go every few s)
        if good is None:
            self.vision_good_since = None
            return None
        if self.vision_good_since is None:
            self.vision_good_since = now
        return good if (self.follow_src == "" or now - self.vision_good_since >= self.vision_return_s) else None

    def _learn_heading(self) -> None:
        """No heading yet (heading_source track, not driven track_min_m): straight ahead, the way the vehicle
        points (the operator points it down the road), until the GPS track says which way that is; then the
        route. The controller still goes round what is in the way; at most learn_max_m."""
        now = time.monotonic()
        self.stuck.reset(now, math.inf)
        ob = self._lookup(self.odom_frame, self.base_frame)
        if ob is None:
            self.message = f"no {self.odom_frame} -> {self.base_frame}: odometry?"
            return
        if self.learn_from is None:
            self.learn_from = (ob.x, ob.y, ob.yaw)
            self._say("heading unknown: driving straight ahead to learn it from the GPS")
        x0, y0, yaw0 = self.learn_from
        if math.hypot(ob.x - x0, ob.y - y0) > self.learn_max_m:
            self._cancel_nav()
            self.message = f"drove {self.learn_max_m:.0f} m straight and the GPS still cannot tell the heading"
            return
        self.message = (f"learning the heading from the GPS: {self.aligner.track_length():.0f} of "
                        f"{self.aligner.min_track:.0f} m")
        if self.follow is None:
            return
        if self.nav_active and now - self.sent_at < self.follow_resend_s:
            return
        if not self.nav_active and now - self.t_abort < 2.0:
            return
        if not self.follow.server_is_ready():
            self.message = "Nav2 (follow_path) is not up"
            return
        path = Path()
        path.header.frame_id = self.odom_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for k in range(int(self.learn_max_m) + 6):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x0 + k * math.cos(yaw0))
            ps.pose.position.y = float(y0 + k * math.sin(yaw0))
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw0 / 2), math.cos(yaw0 / 2)
            path.poses.append(ps)
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = self.follow_controller
        end = (path.poses[-1].pose.position.x, path.poses[-1].pose.position.y)
        self.sent_at, self.nav_active, self.sent_route = now, True, None    # the route goes at once when known
        fut = self.follow.send_goal_async(goal)
        fut.add_done_callback(lambda f, xy=end: self._on_goal_response(f, xy))

    def _route_yaw(self, xy: XY, fallback: float) -> float:
        """The route's direction beside xy: the heading the sub-goal is sent with. Nav2's Smac (Jazzy) must
        arrive AT that heading; the bearing from the vehicle swung with every sideways shift of the sub-goal, and
        a car (3.4 m turns) 6-8 m from a pose it must reach at a skewed heading often has no path ("exceeded
        maximum iterations", 2026-12-10). The road's direction is steady and drivable."""
        r = self.route_xy
        if len(r) < 2:
            return fallback
        i = min(range(len(r)), key=lambda k: (r[k][0] - xy[0]) ** 2 + (r[k][1] - xy[1]) ** 2)
        j = i
        while j < len(r) - 1 and math.hypot(r[j][0] - r[i][0], r[j][1] - r[i][1]) < 3.0:
            j += 1
        if j == i:                                   # the route's end: the direction it arrived in
            i = max(0, i - 1)
            while i > 0 and math.hypot(r[j][0] - r[i][0], r[j][1] - r[i][1]) < 3.0:
                i -= 1
        if i == j:
            return fallback
        return math.atan2(r[j][1] - r[i][1], r[j][0] - r[i][0])

    def _on_stuck(self, robot) -> None:
        """No progress: what is in front is a dead end. Remember it as blocked and plan around it."""
        if self.follow_src == "vision" and not self.vision_stalled:
            # On the camera's road a stall is first something in the way of THAT path (someone walking past, the
            # LiDAR's cut): wait, the vision node finds the way out; a detour on the terrain map (low branches and
            # the ring round the hull marked blocked) went round nothing (2026-12-14 "padahal bisa dilewati").
            # Only a second stall in a row detours.
            self.vision_stalled = True
            self.stuck.reset(time.monotonic(), math.inf)
            self.sent_route = None
            self._say("no progress on the camera's road: waiting for the way to clear (no detour yet)", warn=True)
            return
        self.vision_stalled = False
        if self.drive_by == "follow" and self._kind() != "offroad" and self.tracker:
            ahead = self.route_xy[self.tracker.i:self.tracker.i + 15]
            if ahead and not self.memory.path_blocked(ahead, inflate_m=0.5):
                # Following a road whose next 15 m the map shows clear, no progress is not a blockage: marking
                # it and detouring round nothing made loops and turns on the spot (2026-12-10).
                self.stuck.reset(time.monotonic(), math.inf)
                self.sent_route = None                 # the route again, at once
                self._say("no progress though the road ahead is clear: no detour. Check the drive: AUTO, "
                          "the Teensy armed, a speed reading", warn=True)
                return
        if self.drive_by == "follow":
            where = self.target_xy or robot[:2]          # the route point lookahead_m on (the window ends 25 m on)
        else:
            where = self.subgoal[:2] if self.subgoal else (self.target_xy or robot[:2])
        ahead = (robot[0] + 3.0 * math.cos(robot[2]), robot[1] + 3.0 * math.sin(robot[2]))
        self.memory.mark_blocked(*where, self.blocked_radius)
        self.memory.mark_blocked(*ahead, self.blocked_radius * 0.5)
        self.avoid.append((where, self.blocked_radius))
        self.avoid = self.avoid[-10:]
        self._cancel_nav()
        self._say("stuck: marked the way ahead as blocked, planning round it", warn=True)
        if self._kind() == "offroad":
            self._replan_offroad("stuck")
        else:
            self._detour(robot)
        self.stuck.reset(time.monotonic(), math.inf)

    # ── Nav2 ────────────────────────────────────────────────────────────────

    def _send_goal(self, xy: XY, yaw: float) -> None:
        now = time.monotonic()
        self.subgoal = (xy[0], xy[1], yaw)
        if self.nav is None:
            self.message = "Nav2 action types missing"
            return
        moved = self.sent_xy is None or math.hypot(xy[0] - self.sent_xy[0], xy[1] - self.sent_xy[1]) > self.resend_dist
        if not (moved or not self.nav_active or now - self.sent_at > self.resend_s):
            return
        if self.nav_active and now - self.sent_at < self.resend_min_s:
            return                  # each new goal makes Smac plan from scratch: it was every 0.5 s (2026-12-10)
        if not self.nav.server_is_ready():
            self.message = "Nav2 (navigate_to_pose) is not up"
            return
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(xy[0]), float(xy[1])
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.pose = ps
        self.sent_at, self.sent_xy, self.nav_active = now, xy, True
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f, xy=xy: self._on_goal_response(f, xy))

    def _on_goal_response(self, fut, xy) -> None:
        try:
            handle = fut.result()
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            if not handle.accepted:
                self.nav_last = "rejected"
                return
            self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, xy=xy, h=handle: self._on_result(f, xy, h))

    def _on_result(self, fut, xy, handle) -> None:
        try:
            status = fut.result().status
        except Exception:  # noqa: BLE001
            return
        names = {4: "succeeded", 5: "canceled", 6: "aborted"}
        with self._lock:
            self.nav_last = names.get(status, str(status))
            if handle is self.goal_handle:
                self.nav_active = False
            if status == 6:
                self.t_abort = time.monotonic()
            if status == 6 and self.state == "RUNNING":
                # Nav2 could not get there: keep the sub-goal choice away from that spot for a while.
                self.avoid.append((xy, 2.0))
                self.avoid = self.avoid[-10:]
                self.message = "Nav2 could not reach the sub-goal: choosing another"

    # ── turning on the spot to face the route ─────────────────────────────

    def _align(self, robot, target: XY, got) -> bool:
        """True while turning on the spot (the controller waits). Starts one when the route point ahead is more
        than align_start from the heading, at a standstill, and the hull's circle is clear."""
        if self.aligning:
            self.stuck.reset(time.monotonic(), math.inf)       # turning in place is not being stuck
            return True
        if self.heading_source == "track" and self.track_anchor.value is None:
            return False                                       # no trusted heading: never turn on a guess
        gap = self._heading_gap()
        if gap is not None and abs(gap) > self.heading_disagree:
            if not self.heading_warned:
                self.heading_warned = True
                self._say(f"compass and GPS track disagree by {math.degrees(gap):+.0f} deg: not turning on the "
                          f"spot; check the V6X / NEO 3 mounting (arrows forward)", warn=True)
            return False
        # Following the vision path: turn only to face ITS direction. The camera's path starts along the heading;
        # the LiDAR's way out (vision_path_node: blocked ahead, open to the side or behind) starts where it
        # points. Not toward the GPS route then: the vision path already leans to the goal, and turning back to
        # the route would undo its way out (2026-12-13: a truck ahead, an empty road to the right).
        v = self._vision_ok(time.monotonic())
        target_yaw = None
        if v is not None:
            target_yaw = self._path_yaw(v)
            ob = self._lookup(self.odom_frame, self.base_frame)
            if target_yaw is None or ob is None:
                return False
            d = target_yaw - ob.yaw
            err = math.atan2(math.sin(d), math.cos(d))
        else:
            err = self._align_error(robot, target)
        if abs(err) < self.align_start or abs(self.speed) > 0.3:
            return False
        if got is not None:
            cm, to_map = got
            if not pivot_clear(cm, to_map.inverse().apply(robot[:2]), self.align_sweep, self.lethal):
                self.message = "the way leaves to the side or behind, no room to turn on the spot: the controller tries"
                return False
        self._cancel_nav()
        self.aligning, self.t_align = True, time.monotonic()
        self.align_err0, self.align_checked = abs(err), False
        self.align_yaw_odom = target_yaw
        what = "the way the vision path takes" if target_yaw is not None else "the route"
        self._say(f"turning on the spot to face {what} ({math.degrees(err):+.0f} deg)")
        return True

    @staticmethod
    def _path_yaw(path: Path, ahead_m: float = 2.0) -> Optional[float]:
        """The direction a path starts in: from its first pose to the first one ahead_m along (or its last)."""
        if len(path.poses) < 2:
            return None
        p0 = path.poses[0].pose.position
        for ps in path.poses[1:]:
            q = ps.pose.position
            if math.hypot(q.x - p0.x, q.y - p0.y) >= ahead_m:
                break
        if math.hypot(q.x - p0.x, q.y - p0.y) < 0.4:
            return None
        return math.atan2(q.y - p0.y, q.x - p0.x)

    def _align_error(self, robot, target: XY) -> float:
        """How far the vehicle has to turn to drive along the route: its heading against the DIRECTION the route
        runs at the point ahead, not the bearing to that point. A vehicle on the road but a few metres off the
        OSM line saw that point to its side, turned on the spot toward it, and so off the road (2026-12-10).
        The sideways offset is the controller's to close; a route that leaves behind is still a turn. Turning to a
        vision path's direction (align_yaw_odom), the error is in odom, against that fixed yaw."""
        if self.align_yaw_odom is not None:
            ob = self._lookup(self.odom_frame, self.base_frame)
            if ob is not None:
                d = self.align_yaw_odom - ob.yaw
                return math.atan2(math.sin(d), math.cos(d))
        want = self._route_yaw(target, math.atan2(target[1] - robot[1], target[0] - robot[0]))
        d = want - robot[2]
        return math.atan2(math.sin(d), math.cos(d))

    def _stop_pivot(self, why: str = "") -> None:
        self.align_yaw_odom = None
        if self.aligning:
            self.aligning = False
            self.pub_pivot.publish(Float32(data=0.0))
            if why:
                self._say(why)

    def _pivot_tick(self) -> None:
        """10 Hz while turning: the pivot command, toward the route, until within align_done."""
        with self._lock:
            if not self.aligning:
                return
            robot = self._robot()
            if robot is None or self.state != "RUNNING" or self.target_xy is None:
                self._stop_pivot()
                return
            err = self._align_error(robot, self.target_xy)
            now = time.monotonic()
            if abs(err) < self.align_done:
                self._stop_pivot(f"facing the way ({math.degrees(err):+.0f} deg): following it")
                self.stuck.reset(now, math.inf)
                return
            if now - self.t_align > self.align_timeout:
                self._stop_pivot("could not turn to face the route: the controller tries", )
                self.t_align = now
                return
            if not self.align_checked and now - self.t_align > 2.5:
                self.align_checked = True
                if abs(err) > self.align_err0 + math.radians(5.0):      # turning the wrong way: the other sign
                    self.align_flip = -self.align_flip
                    self._say("the pivot turned the wrong way: reversed it", warn=True)
            self.message = (f"turning on the spot to face the "
                            f"{'vision path' if self.align_yaw_odom is not None else 'route'} "
                            f"({math.degrees(err):+.0f} deg)")
            cmd = self.align_flip * math.copysign(self.align_power, err)
            self.pub_pivot.publish(Float32(data=float(cmd)))

    def _cancel_nav(self) -> None:
        self._stop_pivot()
        if self.goal_handle is not None and self.nav_active:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
        self.nav_active = False
        self.sent_xy = None

    # ── status ──────────────────────────────────────────────────────────────

    def _publish_status(self) -> None:
        with self._lock:
            now = time.monotonic()
            was = self.hcal.state
            self.hcal.update(self.heading if now - self.t_heading < 1.0 else None, now)   # a silent V6X: none
            if self.hcal.state != was and was == "checking":
                text = (f"heading calibration: {self.hcal.state}: the compass reads "
                        f"{self.hcal.heading if self.hcal.heading is None else round(self.hcal.heading, 1)} deg, "
                        f"set {self.hcal.yaw:.1f}" + (f" ({self.hcal.why})" if self.hcal.why else ""))
                # Two call sites: rclpy raises when one changes its severity. This was one line for both: a calibration
                # that failed after one that held killed this node, and with it the console's GPS, position and
                # AUTONOMOUS (2026-12-22 17:50).
                if self.hcal.state == "ok":
                    self.get_logger().info(text)
                else:
                    self.get_logger().warn(text)
            here = self._fix_ll()
            ll = (lambda xy: list(self.frame.to_ll(xy))) if self.frame else (lambda xy: None)
            total = self.plan.length_m if self.plan else 0.0
            along = max(0.0, total - self.remaining) if self.state in ("RUNNING", "PAUSED") else 0.0
            wp_next = next((i for i, a in enumerate(self.wp_along) if a > along + 1.0), len(self.wp_along))
            road, off = self._split(self.plan) if self.plan else (0.0, 0.0)
            st = {
                "state": self.state, "message": self.message, "busy": self.busy,
                "vehicle": {"lat": here[0] if here else None, "lon": here[1] if here else None,
                            "fix": here is not None, "hacc": self.fix[2] if self.fix else None,
                            "heading": (self._track_heading() if self.heading_source == "track" else None)
                                       or self.heading,
                            "heading_source": ("gps-track" if self.track_anchor.value else "learning")
                                              if self.heading_source == "track" else "compass",
                            "compass_vs_track_deg": (round(math.degrees(self._heading_gap()), 1)
                                                     if self._heading_gap() is not None else None),
                            # None when nothing has measured it in the last second: the console shows "-"
                            "speed": round(self.speed, 2) if time.monotonic() - max(self.t_fcu_speed,
                                                                                    self.t_odom_speed) < 1.0 else None,
                            "speed_source": "V6X" if time.monotonic() - self.t_fcu_speed < 1.0 else
                            "odometry" if time.monotonic() - self.t_odom_speed < 1.0 else ""},
                "home": list(self.home) if self.home else None,
                "progress": {"remaining_m": round(self.remaining, 1) if self.state in ("RUNNING", "PAUSED") else None,
                             "total_m": round(total, 1), "wp_next": wp_next, "wp_total": len(self.wp_along),
                             "leg": self.leg + 1, "legs": max(1, len(self.plan.segments) if self.plan else 1),
                             "segment_kind": self._kind() if self.state in ("RUNNING", "PAUSED") else "",
                             "road_m": round(road, 1), "offroad_m": round(off, 1)},
                "subgoal": ll(self.subgoal[:2]) if self.subgoal else None,
                "target": ll(self.target_xy) if self.target_xy else None,
                "nav2": {"available": bool((self.follow if self.drive_by == "follow" else self.nav)
                                           and (self.follow if self.drive_by == "follow" else self.nav).server_is_ready()),
                         "active": self.nav_active,
                         "last": self.nav_last},
                "drive_mode": self._drive_mode(), "frame": self.frame.source if self.frame else None,
                "follow_source": self.follow_src or None,
                "geometry_version": self.geometry_version,
                "heading_cal": self.hcal.status(now, self._hcal_required()),
            }
        self.pub_status.publish(String(data=json.dumps(st, separators=(",", ":"))))
        now = time.monotonic()
        if now - self.t_geometry >= 5.0:
            self.t_geometry = now
            self._publish_geometry()

    def _publish_geometry(self) -> None:
        with self._lock:
            plan = self.plan
            path_ll = [list(self.frame.to_ll(p)) for p in self.path_xy[::3]] if self.frame and self.path_xy else []
            g = {
                "version": self.geometry_version,
                "waypoints": [w.to_dict() for w in plan.waypoints] if plan else [],
                "route": [[round(a, 7), round(b, 7)] for a, b in simplify_ll(plan.route, 3.0)] if plan else [],
                # road (OSM) and off-road stretches, in order: the console draws them differently
                "segments": [{"kind": kind, "points": [[round(a, 7), round(b, 7)] for a, b in simplify_ll(pts, 3.0)]}
                             for kind, pts in plan.segments] if plan else [],
                "legs": plan.legs if plan else [], "notes": plan.notes if plan else [],
                "path": path_ll,
                "trail": [[round(a, 7), round(b, 7)] for a, b in simplify_ll(self.trail[-6000:], 3.0)],
                "home": list(self.home) if self.home else None,
            }
        self.pub_geometry.publish(String(data=json.dumps(g, separators=(",", ":"))))


def main() -> None:
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_nav()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
