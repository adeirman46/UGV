"""Latitude / longitude <-> metres. Pure: no ROS.

A mission spans a few kilometres, so a local tangent plane (equirectangular
about a datum) is exact to centimetres over it; no UTM, no pyproj.

GeoFrame ties that plane to the robot's `map` frame: robot_localization's
navsat_transform puts `map` where it likes, rotated by whatever heading it
started with. Two points converted by its `fromLL` service (the datum and one
100 m north of it) are enough to recover the rotation and the offset, after
which every conversion is local arithmetic.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

R_EARTH = 6371008.8
LatLon = Tuple[float, float]
XY = Tuple[float, float]


def haversine(a: LatLon, b: LatLon) -> float:
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * R_EARTH * math.asin(min(1.0, math.sqrt(h)))


def bearing_deg(a: LatLon, b: LatLon) -> float:
    """Compass bearing a -> b, degrees clockwise from north, 0..360."""
    la1, lo1, la2, lo2 = map(math.radians, (a[0], a[1], b[0], b[1]))
    y = math.sin(lo2 - lo1) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(lo2 - lo1)
    return math.degrees(math.atan2(y, x)) % 360.0


def offset(a: LatLon, east_m: float, north_m: float) -> LatLon:
    lat = a[0] + math.degrees(north_m / R_EARTH)
    lon = a[1] + math.degrees(east_m / (R_EARTH * math.cos(math.radians(a[0]))))
    return lat, lon


class Enu:
    """East / north metres about a datum (equirectangular; exact enough for tens of km)."""

    def __init__(self, datum: LatLon):
        self.datum = datum
        self._k = R_EARTH * math.cos(math.radians(datum[0]))

    def to_xy(self, p: LatLon) -> XY:
        return (math.radians(p[1] - self.datum[1]) * self._k, math.radians(p[0] - self.datum[0]) * R_EARTH)

    def to_ll(self, xy: XY) -> LatLon:
        return (self.datum[0] + math.degrees(xy[1] / R_EARTH), self.datum[1] + math.degrees(xy[0] / self._k))


@dataclass
class GeoFrame:
    """map = origin + R(theta) * enu(lat, lon). theta: the map's x axis, counter-clockwise from east."""

    datum: LatLon
    origin: XY = (0.0, 0.0)
    theta: float = 0.0
    source: str = "assumed"   # "fromLL" when calibrated against navsat_transform

    def __post_init__(self):
        self._enu = Enu(self.datum)

    @staticmethod
    def from_two_points(datum: LatLon, map_datum: XY, map_north: XY, north_m: float = 100.0) -> "GeoFrame":
        """datum and the point north_m north of it, both as navsat_transform put them in `map`."""
        dx, dy = map_north[0] - map_datum[0], map_north[1] - map_datum[1]
        # ENU north is +y; in map it shows up rotated by theta: (−sin θ, cos θ).
        theta = math.atan2(-dx, dy)
        return GeoFrame(datum, map_datum, theta, "fromLL")

    @staticmethod
    def from_pose(fix: LatLon, map_xy: XY) -> "GeoFrame":
        """Fallback: the map is ENU-aligned (navsat_transform with an ENU IMU) and the robot is at `fix`."""
        return GeoFrame(fix, map_xy, 0.0, "assumed ENU")

    def to_map(self, p: LatLon) -> XY:
        e, n = self._enu.to_xy(p)
        c, s = math.cos(self.theta), math.sin(self.theta)
        return (self.origin[0] + c * e - s * n, self.origin[1] + s * e + c * n)

    def to_ll(self, xy: XY) -> LatLon:
        dx, dy = xy[0] - self.origin[0], xy[1] - self.origin[1]
        c, s = math.cos(self.theta), math.sin(self.theta)
        return self._enu.to_ll((c * dx + s * dy, -s * dx + c * dy))

    def heading_deg(self, map_yaw: float) -> float:
        """A yaw in `map` (rad, CCW from map x) -> compass heading (deg, CW from north)."""
        enu_yaw = map_yaw - self.theta
        return (90.0 - math.degrees(enu_yaw)) % 360.0


# ── polylines ───────────────────────────────────────────────────────────────

def path_length_ll(pts: Sequence[LatLon]) -> float:
    return sum(haversine(a, b) for a, b in zip(pts, pts[1:]))


def path_length(pts: Sequence[XY]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def densify(pts: Sequence[XY], step: float) -> List[XY]:
    """Points every `step` metres along the polyline, the corners kept."""
    if not pts:
        return []
    out = [tuple(pts[0])]
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


def densify_ll(pts: Sequence[LatLon], step: float) -> List[LatLon]:
    if not pts:
        return []
    enu = Enu(pts[0])
    return [enu.to_ll(p) for p in densify([enu.to_xy(p) for p in pts], step)]


def simplify_ll(pts: Sequence[LatLon], min_step_m: float) -> List[LatLon]:
    """Drop points closer than min_step_m to the last kept one (the last point always stays)."""
    if len(pts) < 3:
        return list(pts)
    out = [pts[0]]
    for p in pts[1:-1]:
        if haversine(out[-1], p) >= min_step_m:
            out.append(p)
    out.append(pts[-1])
    return out
