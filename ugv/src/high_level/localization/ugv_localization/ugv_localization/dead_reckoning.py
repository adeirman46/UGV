"""odom -> base_link without FAST-LIO2 (2026-12-13, the operator: "dont use fast lio2").

FAST-LIO2 diverged that morning: the LiDAR's scans came empty for two minutes, it ran on its IMU alone, its pose
went 100 km away, and the route, the costmaps and the vision path in odom went with it. This is dead reckoning:
the V6X's forward speed (its EKF2 velocity in the body frame) along the V6X's heading (compass-referenced), so
odom's axes point east / north. It drifts a little with distance (the GPS takes that out: ekf_map's
map -> odom) and cannot jump.

Standing still the V6X's velocity is GNSS noise (2026-12-13 under the carport: forward up to 0.66 km/h,
sideways 1.5 km/h), so the vehicle only moves while it is driven: the Teensy's throttle is out, or the
UGV's dashboard (its own track speed, whole km/h) shows a speed. Otherwise the speed is exactly 0. Sideways
speed is never used: tracks do not slide sideways on purpose.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple


class DeadReckoning:
    def __init__(self, tau_s: float = 0.3, hold_s: float = 1.5, speed_timeout_s: float = 0.5,
                 dash_timeout_s: float = 2.5, max_dt_s: float = 0.2, max_speed_mps: float = 11.5,
                 check_above_mps: float = 4.0, dash_slack_kmh: float = 10.0) -> None:
        self.tau = tau_s                  # low-pass on the V6X's speed
        self.hold = hold_s                # still moving this long after the throttle went to 0 (coasting)
        self.speed_timeout = speed_timeout_s
        self.dash_timeout = dash_timeout_s
        self.max_dt = max_dt_s
        # Faster than max_speed is not this vehicle: ignored. 4.0 -> 11.5 m/s on 2026-12-22: the console's sticks may
        # go to 30 km/h, and above 14.4 km/h the speed froze (the map, and the drive Teensy's 30 km/h limit with it).
        # Above check_above the UGV's dashboard (its own track speed, a second or two late) must agree within
        # dash_slack, or be silent: a GNSS jump by a building does not count as driving fast.
        self.max_speed = max_speed_mps
        self.check_above = check_above_mps
        self.dash_slack = dash_slack_kmh
        self.x = self.y = self.z = 0.0
        self.yaw: Optional[float] = None  # ENU, from the V6X
        self.pitch = 0.0                  # REP-103: + nose down; for the height on a slope
        self.wz = 0.0
        self.v = 0.0                      # the speed used, m/s, + forward
        self._v_in = 0.0
        self._t_v = -math.inf
        self._t_thr = -math.inf
        self._dash = 0.0
        self._t_dash = -math.inf
        self._t = None

    # ── inputs ──────────────────────────────────────────────────────────────

    def heading(self, yaw: float, wz: float = 0.0, pitch: float = 0.0) -> None:
        self.yaw, self.wz, self.pitch = yaw, wz, pitch

    def speed(self, forward_mps: float, now: float) -> None:
        if not math.isfinite(forward_mps) or abs(forward_mps) > self.max_speed:
            return
        if abs(forward_mps) > self.check_above and now - self._t_dash < self.dash_timeout \
                and abs(forward_mps) * 3.6 > self._dash + self.dash_slack:
            return
        self._v_in, self._t_v = forward_mps, now

    def throttle(self, out_pct: float, now: float) -> None:
        if out_pct and abs(out_pct) > 0.0:
            self._t_thr = now

    def dashboard(self, kmh: Optional[float], now: float) -> None:
        if kmh is not None and math.isfinite(kmh):
            self._dash, self._t_dash = kmh, now

    # ── the estimate ────────────────────────────────────────────────────────

    def moving(self, now: float) -> bool:
        if now - self._t_thr < self.hold:
            return True
        return now - self._t_dash < self.dash_timeout and self._dash >= 1.0

    def step(self, now: float) -> Tuple[float, float, Optional[float], float]:
        """Advance to `now`: (x, y, yaw, v). No heading yet: the pose stays where it is."""
        if self._t is None:
            self._t = now
            return self.x, self.y, self.yaw, self.v
        dt = min(max(now - self._t, 0.0), self.max_dt)
        self._t = now
        if not self.moving(now):
            self.v = 0.0                                   # stopped is stopped: no creeping on GNSS noise
        else:
            target = self._v_in if now - self._t_v < self.speed_timeout else self.v
            self.v += (1.0 - math.exp(-dt / self.tau)) * (target - self.v)
        if self.yaw is not None and dt > 0.0:
            flat = self.v * math.cos(self.pitch) * dt
            self.x += flat * math.cos(self.yaw)
            self.y += flat * math.sin(self.yaw)
            self.z -= self.v * math.sin(self.pitch) * dt          # nose up (pitch < 0): climbing
        return self.x, self.y, self.yaw, self.v


def yaw_of(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def pitch_of(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
