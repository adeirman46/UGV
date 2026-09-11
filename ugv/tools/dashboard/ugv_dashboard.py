#!/usr/bin/env python3
"""A live view of the vehicle, in a terminal.

    ./scripts/run/inspect/dashboard.sh

Subscribes to what the board publishes over micro-ROS and draws it. No X11, so
it works over ssh on a vehicle in a field — which is the case that matters.

The agent has to be running:

    ./scripts/run/module/uros.sh

If nothing appears, that is the first thing to check. The dashboard says so
rather than showing an empty screen.

Keys:  q quit · r reset counters · h freeze/unfreeze
"""

import argparse
import curses
import math
import os
import sys
import time


sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402

QUALITY = stream.QUALITY
num = stream.num


# ── Drawing ──────────────────────────────────────────────────────────────────

class Ui:
    def __init__(self, scr):
        self.scr = scr
        curses.curs_set(0)
        scr.nodelay(True)
        self.color = curses.has_colors()
        if self.color:
            curses.start_color()
            curses.use_default_colors()
            curses.init_pair(1, curses.COLOR_GREEN, -1)    # good
            curses.init_pair(2, curses.COLOR_YELLOW, -1)   # warn
            curses.init_pair(3, curses.COLOR_RED, -1)      # bad
            curses.init_pair(4, curses.COLOR_CYAN, -1)     # label
            curses.init_pair(5, curses.COLOR_WHITE, -1)    # value
            curses.init_pair(6, curses.COLOR_MAGENTA, -1)  # heading

    def c(self, name):
        if not self.color:
            return curses.A_NORMAL
        return {
            "good": curses.color_pair(1) | curses.A_BOLD,
            "ok": curses.color_pair(1),
            "warn": curses.color_pair(2) | curses.A_BOLD,
            "bad": curses.color_pair(3) | curses.A_BOLD,
            "label": curses.color_pair(4),
            "value": curses.color_pair(5) | curses.A_BOLD,
            "dim": curses.A_DIM,
            "head": curses.color_pair(6) | curses.A_BOLD,
        }.get(name, curses.A_NORMAL)

    def put(self, y, x, text, style="value"):
        h, w = self.scr.getmaxyx()
        if y < 0 or y >= h or x >= w:
            return
        try:
            self.scr.addstr(y, x, text[: max(0, w - x - 1)], self.c(style))
        except curses.error:
            pass

    def box(self, y, x, h, w, title):
        self.put(y, x, "┌" + "─" * (w - 2) + "┐", "dim")
        for i in range(1, h - 1):
            self.put(y + i, x, "│", "dim")
            self.put(y + i, x + w - 1, "│", "dim")
        self.put(y + h - 1, x, "└" + "─" * (w - 2) + "┘", "dim")
        self.put(y, x + 2, " " + title + " ", "label")

    def field(self, y, x, label, value, style="value", width=13):
        self.put(y, x, label.ljust(width), "label")
        self.put(y, x + width, value, style)

    def bar(self, y, x, width, frac, style="ok"):
        frac = max(0.0, min(1.0, frac))
        filled = int(round(frac * width))
        self.put(y, x, "█" * filled, style)
        self.put(y, x + filled, "░" * (width - filled), "dim")


def compass(heading_deg):
    """A 3-line rose with the heading marked. Reads at a glance, which a number
    does not: "is it pointing the way I think" is a shape question."""
    if heading_deg is None:
        return ["   ?   ", "  ? ?  ", "   ?   "]
    h = heading_deg % 360.0
    # Eight sectors, and the arrow that names each.
    idx = int((h + 22.5) // 45) % 8
    arrows = "↑↗→↘↓↙←↖"
    labels = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
    return [
        "    N    ",
        f"  W {arrows[idx]} E  ",
        f"    S    {labels[idx]}",
    ]


def draw(ui, st, frozen=False):
    ui.scr.erase()
    h, w = ui.scr.getmaxyx()
    silent = st.silent_for()

    imu, gns, fus, sta = st.snapshot()

    # ── Header ───────────────────────────────────────────────────────────────
    fw = sta.get("fw", "?")
    title = f" UGV  micro-ROS  fw {fw} "
    ui.put(0, 0, title.ljust(w - 1), "head")
    if frozen:
        ui.put(0, w - 12, " FROZEN ", "warn")

    if silent > 2.0:
        ui.put(2, 2, "NO DATA", "bad")
        ui.put(3, 2, f"no messages on /ugv/* for {silent:.0f}s.", "value")
        ui.put(5, 2, "  is the agent running?    ./scripts/run/module/uros.sh", "dim")
        ui.put(6, 2, "  is the board flashed?    ./scripts/ugv.sh flash sensor_hub", "dim")
        ui.put(7, 2, "  is it plugged in?        lsusb | grep -i st-link", "dim")
        ui.put(8, 2, "  what does ROS see?       ros2 topic list", "dim")
        ui.scr.refresh()
        return

    left, right = 0, w // 2
    colw = w // 2 - 1

    # ── Fused solution — the headline ────────────────────────────────────────
    ui.box(2, left, 9, colw, "FUSED SOLUTION")
    lat, lon = num(fus, "lat"), num(fus, "lon")
    sigma = num(fus, "sigma")
    spd = num(fus, "speed")
    hdg = num(fus, "heading")

    ui.field(3, left + 2, "latitude", f"{lat:.7f}" if lat is not None else "—")
    ui.field(4, left + 2, "longitude", f"{lon:.7f}" if lon is not None else "—")
    ui.field(5, left + 2, "speed", f"{spd:5.2f} m/s" if spd is not None else "—")
    ui.field(6, left + 2, "heading", f"{hdg:5.1f}°" if hdg is not None else "—")

    # sigma is the filter's own opinion of itself, and it is the number to read.
    if sigma is None:
        sstyle, stext = "dim", "—"
    elif sigma < 0.5:
        sstyle, stext = "good", f"{sigma:5.2f} m"
    elif sigma < 5.0:
        sstyle, stext = "ok", f"{sigma:5.2f} m"
    else:
        sstyle, stext = "warn", f"{sigma:5.2f} m  (dead reckoning)"
    ui.field(7, left + 2, "accuracy σ", stext, sstyle)

    # The compass only fits when the column is wide enough to hold it clear of
    # the value text. Values start at x+15 and the rose is 9 wide, so below about
    # 42 columns the two overlap and the heading eats the longitude — which is
    # exactly what a 60-column terminal showed. Narrow: drop the rose, keep the
    # numbers. A decoration that destroys data is worse than no decoration.
    if colw >= 42:
        for i, row in enumerate(compass(hdg)):
            ui.put(4 + i, left + colw - 12, row, "head")

    # ── GNSS ─────────────────────────────────────────────────────────────────
    ui.box(2, right, 9, colw, "GNSS")
    q = int(num(gns, "quality", 0) or 0)
    qname, qstyle = QUALITY.get(q, ("?", "bad"))
    sats = int(num(gns, "sats", 0) or 0)

    ui.field(3, right + 2, "fix", f"{qname}  (quality {q})", qstyle)
    ui.field(4, right + 2, "satellites", f"{sats}", "good" if sats >= 8 else
             ("ok" if sats >= 4 else "warn"))
    bar_x = right + 2 + 13 + 5
    bar_w = min(20, (right + colw - 2) - bar_x)   # never past the box's own edge
    if bar_w >= 4:
        ui.bar(4, bar_x, bar_w, min(sats, 20) / 20.0, "good" if sats >= 8 else "warn")
    acc = num(gns, "accuracy")
    ui.field(5, right + 2, "accuracy", f"{acc:.2f} m" if acc is not None else "—")
    alt = num(gns, "alt")
    ui.field(6, right + 2, "altitude", f"{alt:.1f} m" if alt is not None else "—")
    ui.field(7, right + 2, "rate", f"{st.rate['fix'].hz():4.1f} Hz",
             "ok" if st.rate["fix"].hz() > 0.5 else "warn")
    ui.field(8, right + 2, "utc", gns.get("utc", "—") or "—", "dim")

    # ── IMU ──────────────────────────────────────────────────────────────────
    ui.box(11, left, 9, colw, "IMU")
    ax, ay, az = num(imu, "ax"), num(imu, "ay"), num(imu, "az")
    gx, gy, gz = num(imu, "gx"), num(imu, "gy"), num(imu, "gz")
    ihz = st.rate["imu"].hz()

    ui.field(12, left + 2, "rate", f"{ihz:4.1f} Hz",
             "good" if ihz > 20 else ("warn" if ihz > 1 else "bad"))

    # |a| must read 1 g at rest. Anything else is a scale-factor error, which is
    # invisible in every other reading and silently scales every acceleration the
    # filter integrates.
    if None not in (ax, ay, az):
        g = math.sqrt(ax * ax + ay * ay + az * az)
        gstyle = "good" if 9.4 < g < 10.2 else "bad"
        ui.field(13, left + 2, "gravity |a|", f"{g:5.2f} m/s²", gstyle)
        ui.field(14, left + 2, "accel xyz",
                 f"{ax:6.2f} {ay:6.2f} {az:6.2f}")
    if None not in (gx, gy, gz):
        dps = math.degrees(math.sqrt(gx * gx + gy * gy + gz * gz))
        ui.field(15, left + 2, "gyro |ω|", f"{dps:5.2f} °/s")
        ui.field(16, left + 2, "gyro xyz",
                 f"{math.degrees(gx):6.1f} {math.degrees(gy):6.1f} {math.degrees(gz):6.1f}")

    bad = int(num(sta, "imu_bad", 0) or 0)
    ui.field(17, left + 2, "bad frames", f"{bad}", "good" if bad == 0 else "warn")

    # ── Health ───────────────────────────────────────────────────────────────
    ui.box(11, right, 9, colw, "HEALTH")
    filt = sta.get("filter", "—")
    fstyle = {"running": "good", "degraded": "warn",
              "waiting-gnss": "warn", "boot": "dim"}.get(filt, "bad")
    ui.field(12, right + 2, "filter", filt, fstyle)

    estop = (sta.get("estop", "0") == "1")
    src = sta.get("estop_src", "none")
    ui.field(13, right + 2, "e-stop",
             f"ASSERTED ({src})" if estop else "clear",
             "bad" if estop else "good")

    # The e-stop latency floor, against the firmware's 300 ms command timeout.
    loop_ms = num(sta, "loop_max_ms")
    if loop_ms is not None:
        lstyle = "good" if loop_ms < 50 else ("warn" if loop_ms < 200 else "bad")
        ui.field(14, right + 2, "worst loop", f"{int(loop_ms)} ms  (of 300 budget)", lstyle)

    age = num(sta, "cmd_age_ms")
    if age is not None:
        txt = "never commanded" if age > 4e9 else f"{int(age)} ms ago"
        ui.field(15, right + 2, "last command", txt, "dim" if age > 4e9 else "ok")

    vb = num(sta, "vbat")
    ui.field(16, right + 2, "battery", f"{vb:.2f} V" if vb is not None else "not sensed",
             "dim" if vb is None else "ok")
    ui.field(17, right + 2, "link",
             f"{st.ok_lines} msgs", 
             "good")

    # ── Events ───────────────────────────────────────────────────────────────
    ey = 20
    if ey + 4 < h:
        ui.box(ey, left, min(8, h - ey - 1), w - 1, "BOARD EVENTS")
        for i, (result, detail) in enumerate(list(st.events)[-(h - ey - 3):]):
            style = "bad" if result in ("rejected", "bad-field", "estop") else "dim"
            ui.put(ey + 1 + i, left + 2, f"{result:>10}  {detail}", style)

    ui.put(h - 1, 0, " q quit   r reset counters   h freeze ".ljust(w - 1), "dim")
    ui.scr.refresh()


def run(scr, reader):
    ui = Ui(scr)
    frozen = False
    last_draw = 0.0

    while True:
        ch = scr.getch()
        if ch in (ord("q"), ord("Q")):
            break
        if ch in (ord("r"), ord("R")):
            reader.ok_lines = 0
            reader.events.clear()
        if ch in (ord("h"), ord("H")):
            frozen = not frozen

        now = time.monotonic()
        if not frozen and now - last_draw > 0.1:   # 10 fps: smooth, invisible in top
            draw(ui, reader)
            last_draw = now
        time.sleep(0.005)


def snapshot(reader, seconds):
    """Listen for `seconds`, then print one plain-text summary and exit.

    No curses, so it pipes into a log, a CI job, or a bug report — a screenshot
    of a live dashboard is not something anyone can paste into an issue.
    """
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(0.05)

    imu, gns, fus, sta = reader.snapshot()
    q = int(num(gns, "quality", 0) or 0)
    ax, ay, az = num(imu, "ax"), num(imu, "ay"), num(imu, "az")
    g = math.sqrt(ax * ax + ay * ay + az * az) if None not in (ax, ay, az) else None

    def line(label, value):
        print(f"  {label:<16} {value}")

    if reader.silent_for() > 2.0:
        print("NO DATA — nothing on /ugv/*.")
        print("  is the agent running?   ./scripts/run/module/uros.sh")
        print("  what does ROS see?      ros2 topic list")
        return 1

    print(f"UGV micro-ROS   firmware {sta.get('fw','?')}")
    print()
    print("FUSED")
    lat, lon = num(fus, "lat"), num(fus, "lon")
    line("position", f"{lat:.7f}, {lon:.7f}" if lat is not None else "—")
    line("speed", f"{num(fus,'speed',0):.2f} m/s")
    line("heading", f"{num(fus,'heading',0):.1f} deg")
    line("accuracy sigma", f"{num(fus,'sigma',0):.2f} m")
    line("rate", f"{reader.rate['odom'].hz():.1f} Hz")
    print()
    print("GNSS")
    line("fix", f"{QUALITY.get(q,('?',''))[0]} (quality {q})")
    line("accuracy", f"{num(gns,'accuracy',0):.2f} m")
    line("rate", f"{reader.rate['fix'].hz():.1f} Hz")
    print()
    print("IMU")
    line("rate", f"{reader.rate['imu'].hz():.1f} Hz")
    line("gravity |a|", f"{g:.2f} m/s^2" if g else "—")
    line("bad frames", sta.get("imu_bad", "?"))
    print()
    print("HEALTH")
    line("filter", sta.get("filter", "—"))
    line("e-stop", "ASSERTED " + sta.get("estop_src", "")
         if sta.get("estop") == "1" else "clear")
    line("worst loop", f"{int(num(sta,'loop_max_ms',0) or 0)} ms (of 300 budget)")
    line("messages", str(reader.ok_lines))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--once", action="store_true",
                    help="listen briefly, print one plain-text summary, exit")
    ap.add_argument("--seconds", type=float, default=5.0,
                    help="how long --once listens (default 5)")
    args = ap.parse_args()

    reader = stream.BoardReader("ugv_dashboard")
    reader.start()
    try:
        if args.once:
            return snapshot(reader, args.seconds)
        curses.wrapper(run, reader)
        return 0
    except KeyboardInterrupt:
        # Ctrl-C is how you leave a terminal program. A traceback for it says
        # something went wrong, and nothing did — 130 is the shell's own
        # convention for "interrupted", which a script wrapping this can test.
        return 130
    finally:
        reader.stop()


if __name__ == "__main__":
    sys.exit(main())
