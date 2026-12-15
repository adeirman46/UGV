"""Operator overrides of AUTO, kept to learn from. Pure: no ROS (scripts/override_recorder_node.py is the ROS side).

An override is the operator taking the sticks while the autonomy drives (the console, AUTONOMOUS: a stick moved, a
gear tapped). Each one is a case the autonomy got wrong, or the operator thought it would: what it saw and planned
just before, what the operator drove instead, and why (the operator's reason, picked when giving the drive back).
Kept on the vehicle, where the pictures are:

    outputs/overrides/
      LOG.md                       one row per override, oldest first: when, where, why, what the autonomy was doing,
                                   what the operator did, and a Fix column: the place to write the cause and its cure
      index.jsonl                  the same, one JSON object a line (for scripts)
      20261215_143012_ov1a2b/      one folder per override
        event.json                 the whole record: the console's events, the mission / vision / drive state at the
                                   takeover, the paths the autonomy had planned (odom / map), the summary
        before_-4s.jpg .. before_0s.jpg   the vision overlay (the road it saw, the path it planned) in the 5 s before
        camera.jpg  bev.jpg        the autonomy camera and the top-down view at the takeover
        after_camera.jpg  after_vision.jpg   the same when the drive went back
        track.csv                  what the operator drove: time, odom pose, GPS, speed, the sticks
"""

from __future__ import annotations

import json
import math
import os
import time
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Tuple

REASONS = {"wrong_path": "wrong path", "obstacle": "obstacle", "terrain": "bad ground", "edge": "off the road",
           "stuck": "stuck", "other": "other"}

LOG_HEAD = """# Overrides: where the operator took the drive from AUTO

One row per override (`override_recorder_node.py`, from the console's AUTONOMOUS sticks). Its folder holds what the
autonomy saw and planned in the 5 s before (`before_*.jpg`: the road found and the path planned), the camera at the
takeover and when the drive went back, and the track the operator drove instead (`track.csv`). Once the cause is
understood, write it and its cure in **Fix**: that list is what makes the next run better.

| When | Where | Why (operator) | Note | Autonomy was | Operator drove | Outcome | Folder | Fix |
|---|---|---|---|---|---|---|---|---|
"""


def haversine(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    r = 6371000.0
    p1, p2 = math.radians(a[0]), math.radians(b[0])
    dp, dl = p2 - p1, math.radians(b[1] - a[1])
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.atan2(math.sqrt(h), math.sqrt(1 - h))


class PreRoll:
    """The last `window_s` seconds of a picture stream, one frame every `every_s`: what led up to a takeover."""

    def __init__(self, window_s: float = 5.0, every_s: float = 1.0):
        self.window_s, self.every_s = window_s, every_s
        self.frames: List[Tuple[float, bytes]] = []
        self.last: Optional[Tuple[float, bytes]] = None     # the newest, whatever the spacing: the moment itself

    def add(self, t: float, data: bytes) -> None:
        self.last = (t, data)
        if self.frames and t - self.frames[-1][0] < self.every_s:
            return
        self.frames.append((t, data))
        while self.frames and t - self.frames[0][0] > self.window_s + self.every_s:
            self.frames.pop(0)

    def taken(self, now: float) -> List[Tuple[int, bytes]]:
        """[(seconds before now, rounded, <= 0; jpeg)], oldest first, within the window, the newest frame last."""
        out = [(t, d) for t, d in self.frames if now - t <= self.window_s + 0.5]
        if self.last is not None and now - self.last[0] <= self.window_s and (not out or self.last[0] > out[-1][0]):
            out.append(self.last)
        return [(-int(round(now - t)), d) for t, d in out]


@dataclass
class Sample:
    """What the operator drove, one row of track.csv."""
    t: float                       # s since the takeover
    x: Optional[float] = None      # odom
    y: Optional[float] = None
    yaw_deg: Optional[float] = None
    lat: Optional[float] = None
    lon: Optional[float] = None
    speed_mps: Optional[float] = None
    gear: str = ""
    thr: int = 0
    steer: int = 0
    pivot_speed: int = 0
    rotate: int = 0


TRACK_FIELDS = ["t", "x", "y", "yaw_deg", "lat", "lon", "speed_mps", "gear", "thr", "steer", "pivot_speed", "rotate"]


def track_csv(samples: List[Sample]) -> str:
    def cell(v):
        if v is None:
            return ""
        if isinstance(v, float):
            return f"{v:.7f}".rstrip("0").rstrip(".") if abs(v) < 1000 else f"{v:.2f}"
        return str(v)
    lines = [",".join(TRACK_FIELDS)]
    for s in samples:
        d = asdict(s)
        lines.append(",".join(cell(d[k]) for k in TRACK_FIELDS))
    return "\n".join(lines) + "\n"


@dataclass
class OverrideRecord:
    id: str                         # the console's ("ov..."), or "drive" when only the drive's mode change told it
    wall: float                     # time.time() at the takeover
    mono: float                     # time.monotonic() at the takeover
    trigger: str = ""               # stick | gear | key | gamepad | drive (seen in the drive's mode only)
    console: str = ""               # apk | browser | desktop
    context: Dict = field(default_factory=dict)   # the state at the takeover (mission, vision, drive, paths)
    reason: str = ""
    note: str = ""
    events: List[Dict] = field(default_factory=list)
    samples: List[Sample] = field(default_factory=list)
    outcome: str = ""
    end_mono: Optional[float] = None

    @property
    def folder(self) -> str:
        return time.strftime("%Y%m%d_%H%M%S", time.localtime(self.wall)) + "_" + (self.id or "ov")

    @property
    def open(self) -> bool:
        return self.end_mono is None

    def apply(self, ev: Dict) -> None:
        """A console event for this override: its reason and note (the latest counts)."""
        self.events.append(ev)
        if "reason" in ev:
            self.reason = str(ev.get("reason") or "")
        if "note" in ev:
            self.note = str(ev.get("note") or "")[:300]
        if ev.get("console"):
            self.console = str(ev["console"])

    def finish(self, outcome: str, mono: float) -> None:
        if self.end_mono is None:
            self.outcome, self.end_mono = outcome, mono

    def duration_s(self) -> float:
        return max(0.0, (self.end_mono if self.end_mono is not None else time.monotonic()) - self.mono)

    def distance_m(self) -> float:
        """How far the operator drove: along the odometry if there is one, else along the GPS."""
        xy = [(s.x, s.y) for s in self.samples if s.x is not None and s.y is not None]
        if len(xy) >= 2:
            return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(xy, xy[1:]))
        ll = [(s.lat, s.lon) for s in self.samples if s.lat is not None and s.lon is not None]
        return sum(haversine(a, b) for a, b in zip(ll, ll[1:]))

    def gears(self) -> str:
        out: List[str] = []
        for s in self.samples:
            if s.gear and (not out or out[-1] != s.gear):
                out.append(s.gear)
        return "-".join(out)

    def autonomy_was(self) -> str:
        """The autonomy at the takeover, in a few words: mission state, kind of ground, waypoint, whose path."""
        m = self.context.get("mission") or {}
        v = self.context.get("vision") or {}
        p = m.get("progress") or {}
        parts = [str(m.get("state", "")).lower() or "no mission"]
        if p.get("segment_kind"):
            parts.append(str(p["segment_kind"]))
        if p.get("wp_total"):
            parts.append(f"wp {p.get('wp_next')}/{p.get('wp_total')}")
        src = v.get("source")
        if src:
            parts.append({"camera": "camera path", "route": "GPS route (no road seen)",
                          "lidar": "LiDAR way out"}.get(src, f"path from {src}"))
        if v.get("end"):
            parts.append(f"path ends: {v['end']}")
        return " · ".join(parts)

    def where(self) -> Tuple[Optional[float], Optional[float]]:
        veh = (self.context.get("mission") or {}).get("vehicle") or {}
        if veh.get("fix") and veh.get("lat") is not None:
            return veh["lat"], veh["lon"]
        fix = self.context.get("fix")
        if fix:
            return fix[0], fix[1]
        return None, None

    def summary(self) -> Dict:
        lat, lon = self.where()
        return {"id": self.id, "folder": self.folder,
                "time": time.strftime("%Y-%m-%d %H:%M:%S %Z", time.localtime(self.wall)),
                "lat": lat, "lon": lon, "trigger": self.trigger, "console": self.console,
                "reason": self.reason, "reason_text": REASONS.get(self.reason, self.reason) if self.reason else "",
                "note": self.note, "autonomy": self.autonomy_was(),
                "duration_s": round(self.duration_s(), 1), "distance_m": round(self.distance_m(), 1),
                "gears": self.gears(), "outcome": self.outcome or "open"}

    def md_row(self) -> str:
        s = self.summary()
        esc = lambda t: str(t).replace("|", "/").replace("\n", " ")  # noqa: E731
        where = f"{s['lat']:.6f}, {s['lon']:.6f}" if s["lat"] is not None else "no fix"
        drove = f"{s['distance_m']:.0f} m in {s['duration_s']:.0f} s" + (f", gear {s['gears']}" if s["gears"] else "")
        return (f"| {s['time']} | {where} | {esc(s['reason_text'] or 'not given')} | {esc(s['note'])} | "
                f"{esc(s['autonomy'])} | {drove} | {esc(s['outcome'])} | [{s['folder']}]({s['folder']}/) |  |\n")

    def to_json(self) -> Dict:
        d = {"summary": self.summary(), "context": self.context, "events": self.events,
             "samples": len(self.samples)}
        return d


def write_atomic(path: str, data) -> None:
    tmp = path + ".tmp"
    with open(tmp, "wb" if isinstance(data, (bytes, bytearray)) else "w") as f:
        f.write(data)
    os.replace(tmp, path)


def save(root: str, rec: OverrideRecord, files: Optional[Dict[str, bytes]] = None) -> str:
    """Write (or rewrite) the override's folder: event.json, track.csv and any pictures given. -> its path."""
    d = os.path.join(root, rec.folder)
    os.makedirs(d, exist_ok=True)
    for name, data in (files or {}).items():
        if data:
            write_atomic(os.path.join(d, name), data)
    write_atomic(os.path.join(d, "event.json"), json.dumps(rec.to_json(), indent=1, default=str))
    write_atomic(os.path.join(d, "track.csv"), track_csv(rec.samples))
    return d


def append_log(root: str, rec: OverrideRecord) -> None:
    """One line in index.jsonl and one row in LOG.md (created with its header the first time)."""
    os.makedirs(root, exist_ok=True)
    with open(os.path.join(root, "index.jsonl"), "a") as f:
        f.write(json.dumps(rec.summary(), default=str) + "\n")
    log = os.path.join(root, "LOG.md")
    new = not os.path.exists(log)
    with open(log, "a") as f:
        if new:
            f.write(LOG_HEAD)
        f.write(rec.md_row())


def path_points(poses, every: int = 1, limit: int = 300) -> List[List[float]]:
    """[(x, y)] from a nav_msgs/Path's poses (anything with .pose.position), thinned to at most `limit` points."""
    pts = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in poses]
    if len(pts) > limit:
        step = math.ceil(len(pts) / limit)
        pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
    return pts[::max(1, every)]
