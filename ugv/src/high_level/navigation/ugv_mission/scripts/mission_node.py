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
    {"cmd": "rth"}                               back along the breadcrumb trail
    {"cmd": "set_home"} {"cmd": "clear"}
    {"cmd": "fetch_osm", "center": [lat, lon], "radius_m": 3000}   cache roads for offline use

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
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ugv_mission import osm
from ugv_mission.geo import GeoFrame, LatLon, densify, haversine, offset, simplify_ll
from ugv_mission.grid_planner import TerrainMemory, astar
from ugv_mission.subgoal import Costmap, RouteTracker, StuckDetector, select

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:  # pragma: no cover - Nav2 is in the image; this keeps planning usable without it
    NavigateToPose = None
try:
    from geographic_msgs.msg import GeoPoint
    from robot_localization.srv import FromLL
except ImportError:  # pragma: no cover
    FromLL = None

XY = Tuple[float, float]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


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
        self.speed = 0.0
        self.home: Optional[LatLon] = None
        self.trail: List[LatLon] = []
        self.drive_state: dict = {}
        self.costmap_msg: Optional[OccupancyGrid] = None
        self.costmap_used_stamp = None
        self.geometry_version = 0
        self.t_geometry = 0.0

        self.nav = ActionClient(self, NavigateToPose, p("nav_action", "navigate_to_pose").value) \
            if NavigateToPose else None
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
        # The speed shown to the operator: the CUAV V6X's (EKF2: IMU + NEO 3 Pro GNSS), else the odometry's.
        self.create_subscription(TwistWithCovarianceStamped, p("velocity_topic", "/ugv/fcu/velocity").value,
                                 self._on_fcu_velocity, 10)
        self.t_fcu_speed = -1e9
        self.t_odom_speed = -1e9
        self.create_subscription(OccupancyGrid, p("costmap_topic", "/ugv/terrain/costmap").value,
                                 self._on_costmap, 2)
        self.create_subscription(String, "/ugv/drive/state", self._on_drive_state, 10)
        self.pub_status = self.create_publisher(String, "/ugv/mission/status", 10)
        self.pub_geometry = self.create_publisher(String, "/ugv/mission/geometry", 10)
        self.pub_mode = self.create_publisher(String, "/ugv/drive/mode", 10)
        self.pub_kml = self.create_publisher(String, "/ugv/mission/route_kml",
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / p("tick_hz", 2.0).value, self._tick)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info("mission node: waiting for commands on /ugv/mission/command")

    # ── small things ────────────────────────────────────────────────────────

    def _say(self, text: str, warn: bool = False) -> None:
        self.message = text
        (self.get_logger().warn if warn else self.get_logger().info)(text)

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

    def _robot(self) -> Optional[Tuple[float, float, float]]:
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
        except ValueError:
            pass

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

    def _cmd_resume(self, _c: dict) -> None:
        if self.state != "PAUSED" or not self.route_xy and not self.path_xy:
            self._say("nothing to resume", warn=True)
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
        to_map = self._lookup(self.map_frame, m.header.frame_id)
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
                elif robot is not None:
                    self._detour(robot)                    # a road blocked (a fallen tree): round it, then back on
        return cm, to_map

    def _tick(self) -> None:
        with self._lock:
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
                self._on_stuck(robot)
                return
            if got is None:
                self.message = "no terrain costmap: driving to the route point directly"
                self._send_goal(target, math.atan2(target[1] - robot[1], target[0] - robot[0]))
                return
            cm, to_map = got
            to_cm = to_map.inverse()
            r_cm, t_cm = to_cm.apply(robot[:2]), to_cm.apply(target)
            avoid = [(to_cm.apply(p), r) for p, r in self.avoid]
            sg = select(cm, r_cm, t_cm, radii=self.radii, lethal=self.lethal, avoid=avoid,
                        memory=lambda x, y: 2.0 if self.memory.key(*to_map.apply((x, y))) in self.memory.blocked
                        else 0.0)
            if sg is None:
                self.no_way_ticks += 1
                self.message = "no way forward in view"
                if self.no_way_ticks >= 6:
                    self.no_way_ticks = 0
                    self._on_stuck(robot)
                return
            self.no_way_ticks = 0
            x, y = to_map.apply((sg.x, sg.y))
            self.message = f"{remaining:.0f} m to go"
            self._send_goal((x, y), sg.yaw + to_map.yaw)

    def _on_stuck(self, robot) -> None:
        """No progress: what is in front is a dead end. Remember it as blocked and plan around it."""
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
            if status == 6 and self.state == "RUNNING":
                # Nav2 could not get there: keep the sub-goal choice away from that spot for a while.
                self.avoid.append((xy, 2.0))
                self.avoid = self.avoid[-10:]
                self.message = "Nav2 could not reach the sub-goal: choosing another"

    def _cancel_nav(self) -> None:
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
                            "heading": self.heading,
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
                "nav2": {"available": bool(self.nav and self.nav.server_is_ready()), "active": self.nav_active,
                         "last": self.nav_last},
                "drive_mode": self._drive_mode(), "frame": self.frame.source if self.frame else None,
                "geometry_version": self.geometry_version,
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
