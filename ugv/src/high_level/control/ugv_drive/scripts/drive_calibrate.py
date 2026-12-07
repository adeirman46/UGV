#!/usr/bin/env python3
"""Measure what the drive outputs do on the ground, and write config/calibration.yaml.

    ./scripts/run/operate/drive.sh --calibrate          (starts the V6X reader if needed)

The UGV's controller takes stick positions, not speeds, and its protocol has no
speed in it. So instead of reverse-engineering one, this MEASURES it: it drives
the vehicle at a few output levels through the Teensy, reads the speed the CUAV
V6X measures (EKF2: its IMU held to the NEO 3 Pro's GNSS Doppler velocity, and
its gyro for turning; --speed lio uses FAST-LIO2's pose instead), and writes the
tables ugv_drive needs to turn Nav2's m/s and rad/s into sticks:

    forward    throttle output % -> m/s in D
    reverse    the same in R (each forward run is followed by a reverse one: it ends near where it began)
    pivot      rotation-speed output % -> rad/s in N (left, then right)
    curvature  steering output % -> 1/m in D (left and right, each followed by a straight reverse)

Speeds are averaged over the steady second half of each run. With --speed fcu
the V6X needs a GNSS fix (open sky); with --speed lio, any odometry with a good
pose works (distance / time).

SAFETY. The remote in your hand, hands-off (gear N, sticks at rest) — the
Teensy refuses otherwise. Touch any stick to stop at once: that is a takeover
and this tool stops too. Space: ~8 m clear ahead AND behind, 4 m to each side.
Nothing else may drive the Teensy: stop drive.sh / autonomy first.
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from datetime import datetime

import rclpy
import yaml
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from ugv_drive.link import TeensyLink
from ugv_drive.mixer import stick_from_output
from ugv_drive.protocol import NativeCmd, why_text


class Abort(Exception):
    pass


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Calibrator(Node):
    def __init__(self, args):
        super().__init__("drive_calibrate")
        self.args = args
        self._lock = threading.Lock()
        self.no_fix = False
        self.last_vel_t = 0.0
        self.poses = []          # (t, x, y, yaw), last 30 s          (--speed lio)
        self.vels = []           # (t, forward m/s, yaw rate rad/s)   (--speed fcu)
        if args.speed == "lio":
            self.create_subscription(Odometry, args.odom, self._on_odom, 50)
        else:
            self.create_subscription(TwistWithCovarianceStamped, args.fcu_velocity, self._on_vel, 50)
        self.link = TeensyLink(args.port, log=lambda s: print("  " + s))

    def _on_odom(self, m: Odometry) -> None:
        p = m.pose.pose
        with self._lock:
            self.poses.append((time.monotonic(), p.position.x, p.position.y, yaw_of(p.orientation)))
            cut = time.monotonic() - 30.0
            while self.poses and self.poses[0][0] < cut:
                self.poses.pop(0)

    def _on_vel(self, m: TwistWithCovarianceStamped) -> None:
        v, w = m.twist.twist.linear.x, m.twist.twist.angular.z
        with self._lock:
            self.last_vel_t = time.monotonic()
            if math.isfinite(v) and math.isfinite(w):
                self.vels.append((time.monotonic(), v, w))
                cut = time.monotonic() - 30.0
                while self.vels and self.vels[0][0] < cut:
                    self.vels.pop(0)
            else:
                self.no_fix = True

    # ── helpers ─────────────────────────────────────────────────────────────

    def pose(self):
        with self._lock:
            return self.poses[-1] if self.poses else None

    def window(self, t0: float, t1: float):
        with self._lock:
            return [p for p in self.poses if t0 <= p[0] <= t1]

    def st(self):
        return self.link.status if self.link.status_age() < 1.0 else None

    def check(self) -> None:
        st = self.st()
        if st is None:
            raise Abort("no status from the Teensy")
        if not st.host:
            raise Abort("the drive went back to the remote: " + why_text(st.why))
        if self.args.speed == "lio":
            if self.pose() is None or time.monotonic() - self.pose()[0] > 0.5:
                raise Abort(f"no odometry on {self.args.odom}")
        else:
            with self._lock:
                fresh = self.vels and time.monotonic() - self.vels[-1][0] < 0.6
            if not fresh:
                raise Abort(f"no speed from the V6X on {self.args.fcu_velocity}"
                            + (" (it has no GNSS fix: calibrate under open sky)" if self.no_fix else ""))

    def hold(self, cmd: NativeCmd, seconds: float, until=None) -> None:
        """Send cmd at 25 Hz for `seconds` (or until until() is true), checking everything each time."""
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.link.send(cmd.line())
            self.check()
            if until and until():
                return
            time.sleep(0.04)

    def stop_and_settle(self, gear: str) -> None:
        """Speed sticks to zero, wait for zero output and a still vehicle, then a little more."""
        self.hold(NativeCmd(gear), 1.0)
        t_end = time.monotonic() + 6.0
        while time.monotonic() < t_end:
            self.link.send(NativeCmd(gear).line())
            self.check()
            st = self.st()
            now = time.monotonic()
            if self.args.speed == "lio":
                w = self.window(now - 0.5, now)
                still = len(w) > 2 and math.hypot(w[-1][1] - w[0][1], w[-1][2] - w[0][2]) < 0.03
            else:
                with self._lock:
                    recent = [x for x in self.vels if x[0] >= now - 0.5]
                still = len(recent) > 2 and max(abs(x[1]) for x in recent) < 0.05 and \
                    max(abs(x[2]) for x in recent) < 0.05
            if st and not st.moving_output and still:
                break
            time.sleep(0.04)
        self.hold(NativeCmd(gear), 0.5)

    def shift(self, gear: str) -> None:
        self.hold(NativeCmd(gear), 0.5)

    def measure(self, cmd: NativeCmd, seconds: float, max_dist: float, max_turn: float):
        """Run cmd; return (|v| m/s, w rad/s signed) over the second half of the run."""
        if self.args.speed != "lio":
            return self.measure_fcu(cmd, seconds, max_dist, max_turn)
        start = self.pose()
        t0 = time.monotonic()

        def far():
            p = self.pose()
            return (math.hypot(p[1] - start[1], p[2] - start[2]) > max_dist
                    or abs(math.atan2(math.sin(p[3] - start[3]), math.cos(p[3] - start[3]))) > max_turn)

        self.hold(cmd, seconds, until=far)
        t1 = time.monotonic()
        w = self.window(t0 + (t1 - t0) / 2, t1)
        if len(w) < 3 or w[-1][0] - w[0][0] < 0.3:
            return 0.0, 0.0
        dt = w[-1][0] - w[0][0]
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(w, w[1:]))
        dyaw = sum(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])) for a, b in zip(w, w[1:]))
        return dist / dt, dyaw / dt

    def measure_fcu(self, cmd: NativeCmd, seconds: float, max_dist: float, max_turn: float):
        """The same from the V6X's speed and yaw rate: distance and turn integrated for the limits."""
        t0 = time.monotonic()
        state = {"dist": 0.0, "turn": 0.0, "t": t0}

        def far():
            with self._lock:
                new = [x for x in self.vels if x[0] > state["t"]]
            for t, v, w in new:
                dt = min(0.2, t - state["t"])
                state["dist"] += abs(v) * dt
                state["turn"] += w * dt
                state["t"] = t
            return state["dist"] > max_dist or abs(state["turn"]) > max_turn

        self.hold(cmd, seconds, until=far)
        t1 = time.monotonic()
        with self._lock:
            half = [x for x in self.vels if t0 + (t1 - t0) / 2 <= x[0] <= t1]
        if len(half) < 3:
            return 0.0, 0.0
        return (sum(abs(x[1]) for x in half) / len(half), sum(x[2] for x in half) / len(half))

    # ── the procedure ───────────────────────────────────────────────────────

    def run(self) -> dict:
        a = self.args
        self.link.start()
        t_end = time.monotonic() + 5.0
        while self.st() is None and time.monotonic() < t_end:
            time.sleep(0.1)
        st = self.st()
        if st is None:
            raise Abort("no Teensy (UGV-DRIVE) answering — is RE_UGV_UART/combined flashed and plugged in?")
        print(f"  {self.link.banner or 'Teensy'}: limit {st.lim} %, DGX limit {st.hlim} %, DGX steering {st.hsteer} %")
        print("  taking the drive (the remote must be on, gear N, sticks at rest) ...")
        t_end = time.monotonic() + 3.0
        while time.monotonic() < t_end and not (self.st() and self.st().host):
            self.link.send("H 1")
            time.sleep(0.4)
        if not (self.st() and self.st().host):
            raise Abort("the Teensy would not hand over: " + why_text(self.st().ready if self.st() else "?"))
        print("  arming (gear N, stop, 2 s) ...")
        t_end = time.monotonic() + 4.0
        while time.monotonic() < t_end and not self.st().armed:
            self.link.send(NativeCmd("N").line())
            self.check()
            time.sleep(0.04)
        if not self.st().armed:
            raise Abort("did not arm")

        hlim = self.st().hlim or self.st().lim
        hsteer = self.st().hsteer or 100
        levels = [x for x in a.levels if x <= hlim]
        if not levels:
            raise Abort(f"no level <= the DGX's speed limit {hlim} %")
        out = {"forward": [[0, 0.0]], "reverse": [[0, 0.0]], "pivot": [[0, 0.0]], "curvature": [[0, 0.0]]}

        print(f"\n  forward / reverse at output {levels} % (stick = output x 100 / {hlim})")
        for lvl in levels:
            stick = stick_from_output(lvl, hlim)
            for gear, key in (("D", "forward"), ("R", "reverse")):
                self.shift(gear)
                v, _ = self.measure(NativeCmd(gear, thr=round(stick)), a.run_s, a.max_dist, math.pi)
                self.stop_and_settle(gear)
                out[key].append([lvl, round(v, 3)])
                print(f"    {gear} {lvl:3d} %  ->  {v:5.2f} m/s")
        self.shift("N")

        print(f"\n  pivot at output {levels} %")
        for lvl in levels:
            stick = stick_from_output(lvl, hlim)
            ws = []
            for sign in (-1, 1):  # rotate stick - = left
                _, w = self.measure(NativeCmd("N", speed=round(stick), rotate=sign * 100), a.pivot_s, 99.0,
                                    math.radians(170))
                self.stop_and_settle("N")
                ws.append(abs(w))
            out["pivot"].append([lvl, round(sum(ws) / 2, 3)])
            print(f"    N {lvl:3d} %  ->  {ws[0]:5.2f} / {ws[1]:5.2f} rad/s (left / right)")

        thr_lvl = max(x for x in levels if x <= a.curve_level) if any(x <= a.curve_level for x in levels) else levels[0]
        steer_levels = [x for x in a.steer_levels if x <= hsteer] or [hsteer]
        print(f"\n  curvature at throttle {thr_lvl} %, steering output {steer_levels} % of travel")
        for s in steer_levels:
            stick_s = round(stick_from_output(s, hsteer))
            ks = []
            for sign in (-1, 1):  # steering stick - = left
                self.shift("D")
                v, w = self.measure(NativeCmd("D", thr=round(stick_from_output(thr_lvl, hlim)), steer=sign * stick_s),
                                    a.run_s, a.max_dist, math.radians(120))
                self.stop_and_settle("D")
                ks.append(abs(w) / v if v > 0.05 else 0.0)
                self.shift("R")              # back out straight, to stay inside the space
                self.measure(NativeCmd("R", thr=round(stick_from_output(thr_lvl, hlim))), a.run_s, a.max_dist, math.pi)
                self.stop_and_settle("R")
            out["curvature"].append([s, round(sum(ks) / 2, 4)])
            print(f"    steer {s:3d} %  ->  kappa {ks[0]:.3f} / {ks[1]:.3f} 1/m  (radius ~{1 / max(1e-3, sum(ks) / 2):.1f} m)")
        self.shift("N")
        self.hold(NativeCmd("N"), 0.5)
        return out


def monotone(table):
    """Speeds never drop as the stick rises (noise can make them): keep the running maximum."""
    best, res = 0.0, []
    for x, y in sorted(table):
        best = max(best, y)
        res.append([x, best])
    return res


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="auto")
    ap.add_argument("--speed", choices=("fcu", "lio"), default="fcu",
                    help="fcu: the CUAV V6X's EKF velocity + gyro (default); lio: FAST-LIO2's pose")
    ap.add_argument("--fcu-velocity", default="/ugv/fcu/velocity")
    ap.add_argument("--odom", default="/Odometry", help="with --speed lio: an Odometry with a good pose")
    ap.add_argument("--out", required=True, help="calibration.yaml to write")
    ap.add_argument("--levels", type=int, nargs="+", default=[3, 5, 7, 10, 15, 20, 30],
                    help="output %% of full speed to test (those above the DGX's limit are skipped)")
    ap.add_argument("--steer-levels", type=int, nargs="+", default=[25, 50, 100],
                    help="steering output %% of travel (above the DGX's cap: skipped)")
    ap.add_argument("--curve-level", type=int, default=7, help="throttle output %% for the curvature runs")
    ap.add_argument("--run-s", type=float, default=4.0)
    ap.add_argument("--pivot-s", type=float, default=4.0)
    ap.add_argument("--max-dist", type=float, default=6.0, help="stop a run after this many metres")
    ap.add_argument("--yes", action="store_true", help="do not ask")
    args, ros_args = ap.parse_known_args()

    print(__doc__.split("SAFETY.")[1])
    if not args.yes and input("  Clear space, remote in hand, hands-off? Type yes: ").strip().lower() != "yes":
        return 1
    rclpy.init(args=[sys.argv[0], *ros_args])
    node = Calibrator(args)
    time.sleep(1.5)  # DDS discovery: let an already-running drive node show up
    if node.count_publishers("/ugv/drive/state"):
        print("  ugv_drive is running and owns the Teensy: stop it first (drive.sh / autonomy).")
        return 1
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    try:
        tables = node.run()
    except (Abort, KeyboardInterrupt) as exc:
        node.link.send("H 0")
        print(f"\n  STOPPED: {exc or 'Ctrl-C'}. Nothing written.")
        return 1
    finally:
        node.link.send("H 0")
        time.sleep(0.1)
        node.link.stop()
    doc = {"calibrated": True,
           "measured": f"{datetime.now():%Y-%m-%d %H:%M} by drive_calibrate.py; surface: (write it here)",
           "forward": monotone(tables["forward"]), "reverse": monotone(tables["reverse"]),
           "pivot": monotone(tables["pivot"]), "curvature": monotone(tables["curvature"]),
           "pivot_rotate_pct": 100}
    with open(args.out, "w") as f:
        f.write("# ugv_drive calibration: what the drive outputs do on the ground. Written by drive_calibrate.py.\n"
                "# Output % = what the UART frame carries (after the Teensy's limits). Re-run on a new surface.\n")
        yaml.safe_dump(doc, f, sort_keys=False, default_flow_style=None)
    print(f"\n  written: {args.out}\n  top speed measured {doc['forward'][-1][1]:.2f} m/s at {doc['forward'][-1][0]} %")
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
