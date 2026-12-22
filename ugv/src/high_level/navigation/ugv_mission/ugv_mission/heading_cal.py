"""The operator's heading calibration, required before the vehicle drives itself (2026-12-17).

The operator says where the vehicle really points: the console (AUTONOMOUS, Calibrate) turns an arrow on the map
to it and sends that true heading, in degrees from north, on /ugv/fcu/mag_cal_yaw. scripts/run/inspect/mag_cal.sh
sends the same. ugv_fcu calibrates the V6X's compass to it (PX4's fixed-heading calibration, compass.py). This
module checks that the heading the stack uses then reads it: within tol_deg for hold_s, within timeout_s. Until a
check has held, the mission refuses start, resume and rth (require_heading_cal in mission.yaml).

ugv_fcu says what the V6X answered on /ugv/fcu/mag_cal: no V6X, armed, refused, or failed (no GPS, say). That
fails the check at once, with the reason.

The calibration lasts until the stack restarts (a power-up), or valid_s if that is above 0. It can be done again
at any time.
"""

from __future__ import annotations

from typing import Optional


def angle_diff(a: float, b: float) -> float:
    """a - b in degrees, -180..180."""
    return (a - b + 180.0) % 360.0 - 180.0


class HeadingCal:
    """none -> checking -> ok | failed. A new request starts over, from any state."""

    def __init__(self, tol_deg: float = 10.0, hold_s: float = 1.5, timeout_s: float = 30.0,
                 valid_s: float = 0.0) -> None:
        self.tol, self.hold, self.timeout, self.valid = float(tol_deg), float(hold_s), float(timeout_s), float(valid_s)
        self.state = "none"
        self.yaw: Optional[float] = None       # the true heading the operator set, deg
        self.err: Optional[float] = None       # the heading read minus yaw, deg (the last check)
        self.heading: Optional[float] = None   # the heading read at the last check
        self.why = ""                          # why it failed
        self.fcu = ""                          # the V6X's last answer (ugv_fcu)
        self.t0 = 0.0                          # when it was asked
        self.t_ok: Optional[float] = None      # when it held
        self._in_since: Optional[float] = None

    def request(self, yaw: float, now: float) -> None:
        self.state, self.yaw, self.t0 = "checking", float(yaw) % 360.0, now
        self.err = self.heading = self.t_ok = self._in_since = None
        self.why = self.fcu = ""

    def fcu_said(self, state: str, text: str) -> None:
        """ugv_fcu's answer: refused / failed end a check at once; accepted / done are only shown."""
        if self.state != "checking":
            return
        self.fcu = text or state
        if state in ("refused", "failed"):
            self.state, self.why = "failed", f"the V6X: {text or state}"

    def update(self, heading: Optional[float], now: float) -> None:
        if self.state != "checking":
            return
        if heading is not None:
            self.heading = heading % 360.0
            self.err = angle_diff(self.heading, self.yaw)
            if abs(self.err) <= self.tol:
                if self._in_since is None:
                    self._in_since = now
                if now - self._in_since >= self.hold:
                    self.state, self.t_ok = "ok", now
                return
            self._in_since = None
        if now - self.t0 > self.timeout:
            self.state = "failed"
            self.why = (f"the compass still reads {self.heading:.0f} deg, not {self.yaw:.0f}"
                        if self.heading is not None else "no compass heading (is the V6X connected?)")

    def ok(self, now: float) -> bool:
        return self.state == "ok" and (self.valid <= 0 or self.t_ok is None or now - self.t_ok <= self.valid)

    def refusal(self, now: float) -> str:
        """Why the vehicle may not drive itself yet; "" when it may."""
        if self.ok(now):
            return ""
        if self.state == "checking":
            return "the heading calibration is still being checked: wait a moment"
        if self.state == "failed":
            return f"the heading calibration failed ({self.why}): calibrate again"
        if self.state == "ok":
            return "the heading calibration is too old: calibrate again"
        return "calibrate the heading first (AUTONOMOUS: Calibrate, turn the arrow to where the vehicle points)"

    def status(self, now: float, required: bool) -> dict:
        state = "expired" if self.state == "ok" and not self.ok(now) else self.state
        r = lambda v: None if v is None else round(v, 1)   # noqa: E731
        return {"state": state, "required": bool(required), "yaw": r(self.yaw), "err": r(self.err),
                "heading": r(self.heading), "age_s": None if self.t_ok is None else round(now - self.t_ok),
                "tol_deg": self.tol, "why": self.why, "fcu": self.fcu}
