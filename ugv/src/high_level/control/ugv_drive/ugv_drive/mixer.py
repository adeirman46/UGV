"""Turn what the operator or Nav2 wants into the remote's sticks. Pure: no ROS.

The UGV's controller does not take a speed. It takes what the remote sends:
a gear (R N D), a throttle stick, a steering stick, and, for turning in place,
a rotation-speed stick with a direction. The console (MANUAL) sends exactly
that, as the remote does, so it does not come through here. Nav2 sends
/cmd_vel in m/s and rad/s, which needs to know what a stick position DOES on
the ground — the calibration (drive.sh --calibrate measures it with FAST-LIO2).
Until then /cmd_vel is refused.

/cmd_vel becomes an Intent (D / R / PIVOT / STOP and how much), and the
GearSequencer turns intents into what is sent, never changing gear while a
speed stick is up: speed to zero, wait until it IS zero, change gear, wait,
then speed again. That is what the firmware's gear cut would otherwise do
abruptly, and what the gearbox wants.

Signs: ROS turn rate +w is LEFT (counter-clockwise). The remote's steering and
rotate sticks are + = RIGHT. The curvature model is the car's,
w = v * kappa, in both D and R.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from ugv_drive.protocol import NativeCmd

Table = List[Tuple[float, float]]


def _sign(x: float) -> float:
    return 1.0 if x > 0 else -1.0 if x < 0 else 0.0


def interp(table: Sequence[Tuple[float, float]], x: float) -> float:
    """Piecewise-linear y(x), clamped at the ends. Table sorted by x."""
    if not table:
        return 0.0
    if x <= table[0][0]:
        return table[0][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def inverse(table: Sequence[Tuple[float, float]], y: float) -> float:
    """The smallest x with y(x) = y on a table whose y never falls (a dead band is a flat start).

    y <= 0 -> 0. Above the table's top -> its last x (saturated)."""
    if y <= 0 or not table:
        return 0.0
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if y1 > y0 and y0 <= y <= y1:
            return x0 + (x1 - x0) * (y - y0) / (y1 - y0)
    return table[-1][0]


@dataclass
class Calibration:
    """What the outputs do on the ground, in OUTPUT % — what the UART frame
    carries, after the firmware's limits — so it holds whatever L is, and under
    the SAFE build's tighter caps for the DGX (hlim, hsteer) too."""

    calibrated: bool = False
    forward: Table = None      # output % -> m/s, gear D
    reverse: Table = None      # output % -> m/s (positive), gear R
    pivot: Table = None        # rotation-speed output % -> rad/s, gear N
    curvature: Table = None    # steering output % of travel -> 1/m, in D
    pivot_rotate_pct: int = 100
    measured: str = ""

    @staticmethod
    def from_dict(d: dict) -> "Calibration":
        def table(key):
            t = d.get(key) or [[0, 0.0], [100, 0.0]]
            return sorted((float(a), float(b)) for a, b in t)
        return Calibration(
            calibrated=bool(d.get("calibrated", False)),
            forward=table("forward"), reverse=table("reverse"),
            pivot=table("pivot"), curvature=table("curvature"),
            pivot_rotate_pct=int(d.get("pivot_rotate_pct", 100)),
            measured=str(d.get("measured", "")))

    def problems(self) -> List[str]:
        """Why this calibration cannot drive /cmd_vel. Empty = usable."""
        if not self.calibrated:
            return ["not calibrated yet (drive.sh --calibrate)"]   # the tables are placeholders: one reason
        out = []
        for name in ("forward", "pivot", "curvature"):
            t = getattr(self, name) or []
            if not t or max(y for _, y in t) <= 0:
                out.append(f"{name} table never moves")
            elif any(b[1] < a[1] for a, b in zip(t, t[1:])):
                out.append(f"{name} table falls somewhere: speed must not drop as the stick rises")
        return out

    @property
    def v_max(self) -> float:
        return interp(self.forward, 100.0)

    def kappa_max(self, steer_limit_pct: float = 100.0) -> float:
        """The tightest curve the steering reaches when its travel is capped at steer_limit_pct."""
        return interp(self.curvature, steer_limit_pct)


@dataclass(frozen=True)
class Intent:
    mode: str = "STOP"   # D | R | PIVOT | STOP
    thr: float = 0.0     # stick %, D / R
    steer: float = 0.0   # stick %, + right
    speed: float = 0.0   # stick %, PIVOT
    rotate: float = 0.0  # stick %, + right (PIVOT direction)


STOP = Intent()


def stick_from_output(out_pct: float, limit_pct: float) -> float:
    """Output % (after the firmware's limit) -> stick %. Saturates at 100."""
    if limit_pct <= 0:
        return 0.0
    return min(100.0, out_pct * 100.0 / limit_pct)


# ── twist: Nav2, through the calibration ────────────────────────────────────

class TwistMapper:
    """(v m/s, w rad/s) -> Intent, with hysteresis between driving and pivoting.

    Optional PI on the measured velocity (closed_loop): the calibration gives the
    feed-forward, the odometry corrects slopes, mud and a battery going flat."""

    def __init__(self, cal: Calibration, pivot_in_v: float = 0.05, pivot_out_v: float = 0.15,
                 min_w: float = 0.05, min_v: float = 0.03, closed_loop: bool = False,
                 kp: float = 0.5, ki: float = 0.3, i_max: float = 0.3):
        self.cal = cal
        self.pivot_in_v, self.pivot_out_v = pivot_in_v, pivot_out_v
        self.min_w, self.min_v = min_w, min_v
        self.closed_loop, self.kp, self.ki, self.i_max = closed_loop, kp, ki, i_max
        self._pivoting = False
        self._iv = 0.0
        self._iw = 0.0

    def reset(self) -> None:
        self._pivoting = False
        self._iv = self._iw = 0.0

    def intent(self, v: float, w: float, limit_pct: float, dt: float = 0.04,
               v_meas: Optional[float] = None, w_meas: Optional[float] = None,
               steer_limit_pct: float = 100.0) -> Intent:
        """limit_pct / steer_limit_pct: what the firmware scales the DGX's sticks by (ST hlim, hsteer)."""
        cal = self.cal
        kmax = max(cal.kappa_max(steer_limit_pct), 1e-6)
        turning = abs(w) >= self.min_w
        # Pivot only when slow: near zero speed, or slow and asked to turn tighter than the steering can.
        # At speed a too-tight turn just saturates the steering; stopping to pivot there would be worse.
        too_tight = abs(w) > kmax * abs(v) * 1.05
        if self._pivoting:
            self._pivoting = turning and abs(v) < self.pivot_out_v
        else:
            self._pivoting = turning and (abs(v) < self.pivot_in_v or (abs(v) < self.pivot_out_v and too_tight))

        if self._pivoting:
            self._iv = 0.0
            if abs(w) < self.min_w:
                return STOP
            w_cmd = abs(w)
            if self.closed_loop and w_meas is not None:
                self._iw = max(-self.i_max, min(self.i_max, self._iw + (abs(w) - abs(w_meas)) * dt))
                w_cmd = max(0.0, abs(w) + self.kp * (abs(w) - abs(w_meas)) + self.ki * self._iw)
            out = inverse(cal.pivot, w_cmd)
            return Intent("PIVOT", speed=stick_from_output(out, limit_pct),
                          rotate=-_sign(w) * cal.pivot_rotate_pct)

        self._iw = 0.0
        if abs(v) < self.min_v:
            self._iv = 0.0
            return STOP
        v_cmd = abs(v)
        if self.closed_loop and v_meas is not None:
            self._iv = max(-self.i_max, min(self.i_max, self._iv + (abs(v) - abs(v_meas)) * dt))
            v_cmd = max(0.0, abs(v) + self.kp * (abs(v) - abs(v_meas)) + self.ki * self._iv)
        table = cal.forward if v > 0 else cal.reverse
        out = inverse(table, v_cmd)
        kappa = w / v                                   # + = turning left, in D and in R
        steer = stick_from_output(inverse(cal.curvature, abs(kappa)), steer_limit_pct)
        return Intent("D" if v > 0 else "R", thr=stick_from_output(out, limit_pct),
                      steer=-_sign(kappa) * steer)


# ── the gear sequencer ──────────────────────────────────────────────────────

class GearSequencer:
    """Intents in, the stick positions to send out; never a gear change with a speed stick up.

    D -> R, D -> pivot, ...: speed sticks to zero; wait until the Teensy reports
    zero OUTPUT (its fall ramp) and, with odometry, the vehicle has stopped;
    change gear; hold it `shift_s`; then speed again. STOP keeps the gear."""

    def __init__(self, settle_s: float = 0.3, shift_s: float = 0.3, stop_timeout_s: float = 3.0,
                 still_v: float = 0.05, still_w: float = 0.05):
        self.settle_s, self.shift_s, self.stop_timeout_s = settle_s, shift_s, stop_timeout_s
        self.still_v, self.still_w = still_v, still_w
        self.gear = "N"
        self.phase = "run"     # run | stopping | shifting
        self._target = "N"
        self._t_phase = 0.0
        self._t_zero: Optional[float] = None

    def reset(self, gear: str = "N") -> None:
        self.gear, self.phase, self._target, self._t_zero = gear, "run", gear, None

    @staticmethod
    def gear_for(intent: Intent, current: str) -> str:
        return {"D": "D", "R": "R", "PIVOT": "N"}.get(intent.mode, current)

    def update(self, intent: Intent, now: float, output_zero: bool = True,
               v_meas: Optional[float] = None, w_meas: Optional[float] = None) -> NativeCmd:
        target = self.gear_for(intent, self.gear)
        if self.phase == "stopping" and target == self.gear:
            self.phase = "run"                      # changed its mind: carry on in this gear
        if self.phase == "run" and target != self.gear:
            self.phase, self._target, self._t_phase, self._t_zero = "stopping", target, now, None

        if self.phase == "stopping":
            self._target = target
            still = (v_meas is None or abs(v_meas) < self.still_v) and (w_meas is None or abs(w_meas) < self.still_w)
            if output_zero and still:
                if self._t_zero is None:
                    self._t_zero = now
            else:
                self._t_zero = None
            settled = self._t_zero is not None and now - self._t_zero >= self.settle_s
            timed_out = output_zero and now - self._t_phase >= self.stop_timeout_s
            if settled or timed_out:
                self.gear, self.phase, self._t_phase = self._target, "shifting", now
            return NativeCmd(self.gear)

        if self.phase == "shifting":
            if now - self._t_phase >= self.shift_s:
                self.phase = "run"
            else:
                return NativeCmd(self.gear)

        if intent.mode in ("D", "R"):
            return NativeCmd(self.gear, thr=round(intent.thr), steer=round(intent.steer))
        if intent.mode == "PIVOT":
            return NativeCmd(self.gear, speed=round(intent.speed), rotate=round(intent.rotate))
        return NativeCmd(self.gear)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── auto_teensy.cpp (drive.yaml firmware: auto): the Teensy holds a speed itself ──
# RE_UGV_UART/combined/auto_teensy.cpp takes "C <km/h> <steer %>" and holds the speed with its PID on the measured
# speed (pid_teensy.cpp's), so /cmd_vel needs no throttle calibration: only how tight the UGV turns at full
# steering. No pivot on that path (wasd_ugv.cpp / pid_teensy.cpp never use it): turning on the spot becomes
# creeping round on full lock, and Nav2 is set up as a car (MPPI Ackermann, the same minimum radius).

def still(kmh: float, band_kmh: float) -> float:
    """A measured speed for the Teensy: under band_kmh it is 0. The firmware shifts gear only at a reading of
    exactly 0, and an odometry standing still reads a few hundredths."""
    return 0.0 if abs(kmh) < band_kmh else kmh


def speed_steer(v: float, w: float, max_kmh: float, min_turn_radius_m: float, creep_kmh: float = 1.0,
                steer_sign: float = 1.0, reverse_steer_sign: float = 1.0, v_dead: float = 0.05,
                w_dead: float = 0.05, min_kmh: float = 0.0) -> Tuple[float, int]:
    """Nav2's (v m/s, w rad/s, + = left) -> (km/h, signed: + forward; steering % of travel, + = right).

    Steering from the curvature: kappa = w / v (1/m), full travel = 1 / min_turn_radius_m, so
    steer % = -100 * kappa * min_turn_radius_m. The car's model, in both directions: backing with w > 0 needs
    the wheel the other way, which kappa's sign already gives. If the UGV's controller mirrors the steering in
    reverse, reverse_steer_sign -1; if left and right are swapped altogether, steer_sign -1."""
    if not (math.isfinite(v) and math.isfinite(w)):
        return 0.0, 0
    if abs(v) < v_dead:
        if abs(w) < w_dead:
            return 0.0, 0
        return float(creep_kmh), int(round(-math.copysign(100.0, w) * steer_sign))
    kmh = max(-max_kmh, min(max_kmh, v * 3.6))
    if 0.0 < abs(kmh) < min_kmh:
        # A tracked vehicle needs a breakaway throttle: asked for 0.36 km/h, the Teensy's PID never got there,
        # the vehicle sat still and Nav2 gave up "no progress" every 10 s (2026-12-10). A deliberate move goes
        # at least min_kmh; zero stays zero.
        kmh = math.copysign(min_kmh, kmh)
    steer = -100.0 * (w / v) * min_turn_radius_m * steer_sign
    if v < 0:
        steer *= reverse_steer_sign
    return kmh, int(round(max(-100.0, min(100.0, steer))))
