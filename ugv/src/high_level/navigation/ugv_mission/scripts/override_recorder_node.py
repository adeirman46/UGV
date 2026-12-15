#!/usr/bin/env python3
"""Every time the operator takes the drive from AUTO, kept: what the autonomy saw and planned, what the operator drove
instead, and why. The material to make the autonomy better (ugv_mission/override_log.py: the folder layout).

    ros2 launch ugv_mission mission.launch.py        (started with the mission node)

The console (AUTONOMOUS: a stick moved past 15 %, a gear tapped) says so on /ugv/override/event: "start" (how it
was taken), "reason" (why, picked when giving the drive back, and a note), "end" (resumed, E-STOP, ...). This node
then keeps, in out_dir/<time>_<id>/:
  - at the takeover: the vision overlay (the road found, the path planned) and the camera in the 5 s before, the
    top-down view, SAM's overlay; the mission's, the vision node's and the drive's state; the paths the autonomy had
    (the vision path, the route being followed) in their frames;
  - while the operator drives, 5 times a second: the odometry pose, the GPS, the speed and what went to the Teensy;
  - when the drive goes back: the camera and the vision overlay again; one row in LOG.md and index.jsonl.
Without the console's word (an older console, the mode switched another way) the drive going from AUTO to MANUAL
during a mission is taken as an override too (trigger "drive"). An override with no end (the console gone) ends
when the drive leaves MANUAL, or after max_override_s.

Topics:
  in   /ugv/override/event              std_msgs/String JSON (the console)
       /ugv/drive/state  /ugv/mission/status  /ugv/vision/status    std_msgs/String JSON
       /ugv/vision/path  /ugv/mission/follow_path                    nav_msgs/Path
       odom_topic (nav_msgs/Odometry)  fix_topic (sensor_msgs/NavSatFix)
       overlay_topic  camera_topic  bev_topic  sam_topic            sensor_msgs/CompressedImage
  out  /ugv/override/saved              std_msgs/String JSON: the folder and the summary, when one is written
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Dict, Optional

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, NavSatFix
from std_msgs.msg import String

from ugv_mission.override_log import OverrideRecord, PreRoll, Sample, append_log, path_points, save

MISSION_ACTIVE = ("RUNNING", "STARTING")


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class OverrideRecorder(Node):
    def __init__(self) -> None:
        super().__init__("override_recorder_node")
        p = self.declare_parameter
        default_dir = "/workspace/outputs/overrides" if os.path.isdir("/workspace/outputs") else "~/.cache/ugv/overrides"
        self.root = os.path.expanduser(p("out_dir", default_dir).value)
        if not os.path.isdir(os.path.dirname(self.root.rstrip("/")) or "/"):     # /workspace/... outside the container
            self.get_logger().warn(f"{self.root}: no such folder here; keeping overrides in ~/.cache/ugv/overrides")
            self.root = os.path.expanduser("~/.cache/ugv/overrides")
        self.sample_hz = float(p("sample_hz", 5.0).value)
        self.max_s = float(p("max_override_s", 900.0).value)
        self.drive_grace = float(p("drive_grace_s", 1.5).value)   # the console's word may come a moment after the drive's
        preroll_s = float(p("preroll_s", 5.0).value)

        self.rec: Optional[OverrideRecord] = None
        self.drive: Dict = {}
        self.mission: Dict = {}
        self.vision: Dict = {}
        self.t = {"drive": -1e9, "mission": -1e9, "vision": -1e9, "odom": -1e9, "fix": -1e9}
        self.vision_path: Optional[Path] = None
        self.follow_path: Optional[Path] = None
        self.odom = None                         # x, y, yaw, v
        self.fix = None                          # lat, lon
        self.overlay = PreRoll(preroll_s, 1.0)
        self.camera = PreRoll(preroll_s, 1.0)
        self.latest: Dict[str, bytes] = {}       # bev, sam, camera, overlay: the newest of each
        self.prev_mode = ""
        self.drive_switch: Optional[tuple] = None   # (monotonic, mission state) when the drive went AUTO -> MANUAL
        self.left_manual: Optional[float] = None    # when the drive left MANUAL during an override

        self.create_subscription(String, "/ugv/override/event", self._on_event, 20)
        self.create_subscription(String, "/ugv/drive/state", self._on_drive, 10)
        self.create_subscription(String, "/ugv/mission/status", self._on_mission, 10)
        self.create_subscription(String, p("vision_status_topic", "/ugv/vision/status").value, self._on_vision, 5)
        self.create_subscription(Path, p("vision_path_topic", "/ugv/vision/path").value, self._on_vision_path, 2)
        self.create_subscription(Path, "/ugv/mission/follow_path", self._on_follow_path, 2)
        self.create_subscription(Odometry, p("odom_topic", "/odometry/filtered").value, self._on_odom, 10)
        self.create_subscription(NavSatFix, p("fix_topic", "/ugv/gnss/fix").value, self._on_fix, 10)
        for key, topic in (("overlay", p("overlay_topic", "/ugv/vision/overlay/compressed").value),
                           ("camera", p("camera_topic", "/ugv/cam/front/image_raw/compressed").value),
                           ("bev", p("bev_topic", "/ugv/vision/bev/compressed").value),
                           ("sam", p("sam_topic", "/ugv/semantics/overlay/compressed").value)):
            if topic:
                self.create_subscription(CompressedImage, topic, lambda m, k=key: self._on_image(k, m), qos_profile_sensor_data)
        self.pub_saved = self.create_publisher(String, "/ugv/override/saved", 5)
        self.create_timer(1.0 / max(1.0, self.sample_hz), self._tick)
        self.get_logger().info(f"overrides of AUTO -> {self.root}/ (LOG.md: one row each)")

    # ── state ───────────────────────────────────────────────────────────────

    @staticmethod
    def _json(m: String) -> Optional[Dict]:
        try:
            d = json.loads(m.data)
        except ValueError:
            return None
        return d if isinstance(d, dict) else None

    def _on_mission(self, m: String) -> None:
        d = self._json(m)
        if d is not None:
            self.mission, self.t["mission"] = d, time.monotonic()

    def _on_vision(self, m: String) -> None:
        d = self._json(m)
        if d is not None:
            self.vision, self.t["vision"] = d, time.monotonic()

    def _on_vision_path(self, m: Path) -> None:
        self.vision_path = m

    def _on_follow_path(self, m: Path) -> None:
        self.follow_path = m

    def _on_odom(self, m: Odometry) -> None:
        q, pp = m.pose.pose.orientation, m.pose.pose.position
        self.odom = (pp.x, pp.y, _yaw(q), m.twist.twist.linear.x)
        self.t["odom"] = time.monotonic()

    def _on_fix(self, m: NavSatFix) -> None:
        if m.status.status >= 0 and math.isfinite(m.latitude) and math.isfinite(m.longitude):
            self.fix, self.t["fix"] = (m.latitude, m.longitude), time.monotonic()

    def _on_image(self, key: str, m: CompressedImage) -> None:
        data = bytes(m.data)
        self.latest[key] = data
        now = time.monotonic()
        if key == "overlay":
            self.overlay.add(now, data)
        elif key == "camera":
            self.camera.add(now, data)

    def _on_drive(self, m: String) -> None:
        d = self._json(m)
        if d is None:
            return
        self.drive, self.t["drive"] = d, time.monotonic()
        mode = str(d.get("mode", ""))
        now = time.monotonic()
        if self.prev_mode == "AUTO" and mode == "MANUAL" and self.rec is None:
            self.drive_switch = (now, str(self.mission.get("state", "")))
        if self.rec is not None:
            if mode == "MANUAL":
                self.left_manual = None
            elif self.left_manual is None:
                self.left_manual = now
        self.prev_mode = mode

    # ── overrides ───────────────────────────────────────────────────────────

    def _age(self, key: str) -> Optional[float]:
        a = time.monotonic() - self.t[key]
        return round(a, 2) if a < 1e8 else None

    def _snapshot(self, ev: Dict) -> Dict:
        def path(msg: Optional[Path]):
            if msg is None:
                return None
            return {"frame": msg.header.frame_id, "points": path_points(msg.poses)}
        drive = {k: v for k, v in self.drive.items() if k != "events"}
        drive["events"] = (self.drive.get("events") or [])[-4:]
        return {"console": ev, "mission": self.mission, "vision": self.vision, "drive": drive,
                "vision_path": path(self.vision_path), "follow_path": path(self.follow_path),
                "odom": ({"x": round(self.odom[0], 2), "y": round(self.odom[1], 2),
                          "yaw_deg": round(math.degrees(self.odom[2]), 1), "v": round(self.odom[3], 2)}
                         if self.odom else None),
                "fix": list(self.fix) if self.fix else None,
                "ages_s": {k: self._age(k) for k in self.t}}

    def _start(self, ev: Dict, trigger: str, rid: str) -> None:
        now = time.monotonic()
        rec = OverrideRecord(id=rid or "ov", wall=time.time(), mono=now, trigger=trigger,
                             console=str(ev.get("console", "")))
        rec.context = self._snapshot(ev)
        if ev:
            rec.apply(ev)
        files = {f"before_{age}s.jpg": data for age, data in self.overlay.taken(now)}
        files.update({f"camera_{age}s.jpg": data for age, data in self.camera.taken(now)})
        for key, name in (("camera", "camera.jpg"), ("bev", "bev.jpg"), ("sam", "sam.jpg")):
            if key in self.latest:
                files[name] = self.latest[key]
        self.rec, self.left_manual, self.drive_switch = rec, None, None
        try:
            d = save(self.root, rec, files)
        except OSError as exc:
            self.get_logger().error(f"override: cannot write under {self.root}: {exc}")
            return
        self.get_logger().warn(f"OVERRIDE ({trigger}): the operator drives; kept in {d}")

    def _finish(self, outcome: str) -> None:
        rec = self.rec
        if rec is None:
            return
        rec.finish(outcome, time.monotonic())
        self.rec, self.drive_switch = None, None
        files = {}
        if "camera" in self.latest:
            files["after_camera.jpg"] = self.latest["camera"]
        if "overlay" in self.latest:
            files["after_vision.jpg"] = self.latest["overlay"]
        try:
            d = save(self.root, rec, files)
            append_log(self.root, rec)
        except OSError as exc:
            self.get_logger().error(f"override: cannot write under {self.root}: {exc}")
            return
        s = rec.summary()
        self.get_logger().info(f"override ended ({outcome}): {s['distance_m']:.0f} m in {s['duration_s']:.0f} s, "
                               f"why: {s['reason_text'] or 'not given'} -> {d}")
        self.pub_saved.publish(String(data=json.dumps(dict(s, dir=d), default=str)))

    def _on_event(self, m: String) -> None:
        ev = self._json(m)
        if ev is None:
            return
        kind, rid = str(ev.get("event", "")), str(ev.get("id", ""))
        rec = self.rec
        if kind == "start":
            if rec is not None and rec.id == "drive" and time.monotonic() - rec.mono < 5.0:
                rec.id, rec.trigger = rid or rec.id, str(ev.get("trigger", rec.trigger))   # the drive told it first
                rec.context["console"] = ev
                rec.apply(ev)
                save(self.root, rec)
                return
            if rec is not None:
                self._finish("superseded")
            self._start(ev, str(ev.get("trigger", "")), rid)
            return
        # reason / end: for this override; an empty id (the console reloaded during one) means the open one
        if rec is None or (rid and rid != rec.id and rec.id != "drive"):
            return
        rec.apply(ev)
        if kind == "end":
            self._finish(str(ev.get("outcome", "ended")))
        else:
            save(self.root, rec)

    def _tick(self) -> None:
        now = time.monotonic()
        # the drive went AUTO -> MANUAL during a mission and the console has said nothing: an override all the same
        if self.rec is None and self.drive_switch is not None and now - self.drive_switch[0] > self.drive_grace:
            t0, st = self.drive_switch
            self.drive_switch = None
            if st in MISSION_ACTIVE and self.drive.get("mode") == "MANUAL":
                self._start({}, "drive", "drive")
        rec = self.rec
        if rec is None:
            return
        if self.left_manual is not None and now - self.left_manual > self.drive_grace:
            mode = str(self.drive.get("mode", "?"))
            self._finish("E-STOP" if self.drive.get("estop") else "resumed" if mode == "AUTO" else f"drive {mode}")
            return
        if now - rec.mono > self.max_s:
            self._finish("timeout")
            return
        sent = self.drive.get("sent") or {}
        o = self.odom if self.odom and now - self.t["odom"] < 1.0 else None
        f = self.fix if self.fix and now - self.t["fix"] < 2.0 else None
        rec.samples.append(Sample(
            t=round(now - rec.mono, 2), x=round(o[0], 3) if o else None, y=round(o[1], 3) if o else None,
            yaw_deg=round(math.degrees(o[2]), 1) if o else None, lat=f[0] if f else None, lon=f[1] if f else None,
            speed_mps=round(o[3], 2) if o else None, gear=str(sent.get("gear", "")), thr=int(sent.get("thr", 0) or 0),
            steer=int(sent.get("steer", 0) or 0), pivot_speed=int(sent.get("speed", 0) or 0),
            rotate=int(sent.get("rotate", 0) or 0)))

    def destroy_node(self) -> None:
        if self.rec is not None:
            self._finish("recorder stopped")
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = OverrideRecorder()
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
