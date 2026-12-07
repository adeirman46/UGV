#!/usr/bin/env python3
"""Forward the UGV's speed from its RS485 display bus to the Teensy (src/pid_teensy.cpp), and log the bus.

    python3 speed_to_teensy.py                       the only USB485 adapter and the only Teensy
    python3 speed_to_teensy.py --rs485 /dev/ttyUSB1 --teensy /dev/ttyACM0
    python3 speed_to_teensy.py --no-log              no log files

Leave it running; then drive in the Teensy's serial monitor (pio device monitor): F or B, then W A S D (m), or a
speed + Enter (p). The speed is decoded by ../../high_level_control/RE_Speed_and_Battery/RE.py (as RE.py live /
stream.sh, either A/B wiring). The PID runs on the Teensy; this only brings it the speed, because the display bus
reaches only the PC. Each reading goes as STX "M <km/h>" LF in one write, which the Teensy keeps apart from the keys.

ONE PROGRAM PER ADAPTER: do not run stream.sh / RE.py live at the same time. Two readers on one serial port split
its bytes between them and both lose readings (2026-12-07: gaps up to 5.6 s, the PID starved of speed). So this
logs the bus the way stream.sh does (RE_Speed_and_Battery/logs/live_<time>.log and .csv; RE.py live --replay reads
them; "teensy" lines are what was sent), shows speed, battery and gear, and warns if anything else opens the adapter.

The Teensy's port is opened only for each write and closed again, so:
  - DTR stays the monitor's alone: the Teensy still stops the UGV when the monitor is closed;
  - the ttyACM number is never held across a Teensy reboot (upload): it comes back as the same one;
  - it never reads, so the monitor gets all the Teensy says.
Ctrl-C: sends STX "Q" LF: the Teensy pauses the PID (throttle held) until readings come back; 0 or SPACE stops.
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import select
import sys
import termios
import time
import tty
from pathlib import Path

RE_DIR = Path(__file__).resolve().parents[2] / "high_level_control" / "RE_Speed_and_Battery"
sys.path.insert(0, str(RE_DIR))
import RE  # noqa: E402  (the RS485 port, framer, display-bus decoder and log format)

BAUD, FORMAT = 115200, "8N1"
SPEED_KEY, BATTERY_KEY, GEAR_KEY = "text 02", "text 07", "text 04"
SPEED_TEXT = re.compile(r"\s*-?(\d+(?:\.\d+)?)\s*")  # the display's speed: a number and nothing else
STX = b"\x02"


def find_teensy(given: str | None) -> str | None:
    if given:
        return given
    ids = sorted(glob.glob("/dev/serial/by-id/usb-Teensyduino_*"))  # the same name whatever ttyACM number it got
    if len(ids) == 1:
        return ids[0]
    acm = sorted(glob.glob("/dev/ttyACM*"))
    if len(acm) == 1:
        return acm[0]
    plain = [d for d in acm if RE.usb_info(d)["product"] == "USB Serial"]  # a Teensy has no name of its own
    return plain[0] if len(plain) == 1 else None


def send(given: str | None, line: str) -> str | None:
    """Open the Teensy, write one message, close it. Returns the port it went to, None if it did not go."""
    path = find_teensy(given)
    if not path:
        return None
    try:
        fd = os.open(path, os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError:
        return None
    try:
        # Raw, no echo (udev's Teensy rule sets that already): a tty that echoed would send the Teensy's own lines
        # back to it as keys.
        if termios.tcgetattr(fd)[3] & (termios.ECHO | termios.ICANON):
            tty.setraw(fd)
        os.write(fd, STX + line.encode() + b"\n")
        return path
    except (OSError, termios.error):
        return None  # not reading, unplugged, flashing: dropped
    finally:
        os.close(fd)


def other_readers(dev: str) -> list[str]:
    """The other processes that have the adapter open: "<pid> <program>" each."""
    real, me, found = os.path.realpath(dev), os.getpid(), []
    for proc in glob.glob("/proc/[0-9]*"):
        pid = int(proc[6:])
        if pid == me:
            continue
        try:
            if not any(os.readlink(f"{proc}/fd/{fd}") == real for fd in os.listdir(f"{proc}/fd")):
                continue
            with open(f"{proc}/cmdline", "rb") as f:
                words = f.read().decode(errors="replace").split("\0")
        except OSError:  # gone, or not ours to look at
            continue
        scripts = [i for i, w in enumerate(words) if w.endswith((".py", ".sh"))]
        name = " ".join([os.path.basename(words[scripts[0]])] + words[scripts[0] + 1:scripts[0] + 2]) if scripts \
            else os.path.basename(words[0])
        found.append(f"{pid} {name.strip()}")
    return found


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rs485", help="the USB485 adapter (default: the only /dev/ttyUSB*)")
    ap.add_argument("--teensy", help="the Teensy (default: /dev/serial/by-id/usb-Teensyduino_*, or the only ttyACM)")
    ap.add_argument("--invert", choices=("auto", "yes", "no"), default="auto",
                    help="A/B swapped: decode inverted (auto: whichever decodes)")
    ap.add_argument("--no-log", action="store_true", help="do not write logs/live_<time>.log / .csv")
    a = ap.parse_args()

    tty_out = sys.stdout.isatty()
    red = (lambda s: f"\x1b[1;31m{s}\x1b[0m") if tty_out else (lambda s: s)
    path = RE.find_port(a.rs485)
    port = RE.Port(path)
    if port.configure(BAUD, FORMAT) is None:
        sys.exit(f"{path}: the adapter refuses {BAUD} baud")
    framer = RE.Framer(RE.default_gap(BAUD, FORMAT), proto="raw")
    log, log_path, csv_path = None, None, None
    if not a.no_log:
        (RE_DIR / "logs").mkdir(exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        log_path, csv_path = RE_DIR / "logs" / f"live_{stamp}.log", RE_DIR / "logs" / f"live_{stamp}.csv"
        log = RE.Log(str(log_path), port=path, baud=BAUD, format=FORMAT, source="speed_to_teensy")
    live = RE.Live(a.invert, str(csv_path) if csv_path else None)
    print(f"RS485 {path} -> Teensy" + (f"; log {os.path.relpath(log_path)}" if log_path else ""), flush=True)

    t0 = time.monotonic()
    t_bytes = t_speed = t_sent = t_others = -10.0
    speed, sent, n_speed, where, others_shown = None, 0, 0, None, []
    t_show = 0.0
    try:
        while True:
            readable = select.select([port.fd], [], [], 0.1)[0]
            now = time.monotonic() - t0
            frames = []
            if readable:
                data, errs = port.read()
                if data:
                    t_bytes = now
                    if log:
                        log.chunk(now, data, errs)
                    frames = framer.feed(now, data, errs)
            for fr in frames + framer.poll(now):
                live.burst(fr.t, fr.data)
                f = live.fields.get(SPEED_KEY)
                if f and f["n"] != n_speed:  # a new speed reading (the same number again counts too)
                    n_speed = f["n"]
                    m = SPEED_TEXT.fullmatch(f["value"])
                    if m:
                        speed, t_speed = float(m.group(1)), now
                        msg = f"M {speed:g}"
                        where = send(a.teensy, msg)
                        if where:
                            sent, t_sent = sent + 1, now
                        if log:
                            log.note(now, "teensy", msg if where else "not-sent")
            if now - t_others >= 2.0:
                t_others = now
                others = other_readers(path)
                if others != others_shown:
                    sys.stdout.write("\r\x1b[K")
                    if others:
                        print(red(f"! {path} is ALSO open in: {', '.join(others)}. The two split the bus and both "
                                  f"lose speed readings: close it (this logs the bus too)."), flush=True)
                    else:
                        print("ok: nothing else has the adapter open now", flush=True)
                    others_shown = others
            if now - t_show >= 0.5:
                t_show = now
                if now - t_bytes > 2:
                    state = red("! RS485 silent (UGV on? wires?)")
                elif now - t_speed > 3:
                    state = red("! no speed on the bus")
                else:
                    state = f"{speed:g} km/h"
                parts = [state]
                for key, label, unit in ((BATTERY_KEY, "bat", "%"), (GEAR_KEY, "gear", "")):
                    if key in live.fields:
                        parts.append(f"{label} {live.fields[key]['value']}{unit}")
                if now - t_sent < 3:
                    parts.append(f"{sent} sent")
                else:
                    parts.append(red("! Teensy not taking it" if find_teensy(a.teensy) else "! no Teensy"))
                if others_shown:
                    parts.append(red("! 2 READERS"))
                sys.stdout.write("\r" + " | ".join(parts) + "\x1b[K")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        send(a.teensy, "Q")
        if log:
            log.close()
        print()
    live.summary(time.monotonic() - t0)
    if log_path:
        print(f"log {os.path.relpath(log_path)}  csv {os.path.relpath(csv_path)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
