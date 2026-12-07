#!/usr/bin/env python3
"""Forward the UGV's speed from the RS485 display bus to the Teensy. Only that: control it in the serial monitor.

    python3 speed_to_teensy.py                       the only USB485 adapter and the only Teensy
    python3 speed_to_teensy.py --rs485 /dev/ttyUSB1 --teensy /dev/ttyACM0

Leave it running; then, in the Teensy's serial monitor
    pio device monitor -p /dev/serial/by-id/usb-Teensyduino_USB_Serial_15355310-if00
(that name stays when the ttyACM number changes): p (PID mode), then a
speed in km/h + Enter. The PID runs on the Teensy (src/main.cpp); this only brings it the speed, because the
display bus reaches only the PC. Each reading goes as STX "M <speed>" LF in one write, which the Teensy keeps apart
from what is typed. It never reads from the Teensy, so the serial monitor gets all the Teensy says.
Ctrl-C: sends "R" (remote mode) and quits. Without readings the Teensy goes back to remote mode by itself in 2.5 s.
"""

from __future__ import annotations

import argparse
import errno
import glob
import os
import re
import select
import sys
import termios
import time
import tty
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "high_level_control" / "RE_Speed_and_Battery"))
import RE  # noqa: E402  (the RS485 port, framer and display-bus decoder)

BAUD, FORMAT = 115200, "8N1"
SPEED_KEY = "text 02"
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


class Teensy:
    """The Teensy's USB serial, write only. Gone (unplugged, flashing): let go at once (main() watches for the
    hang-up), opened again when it is back. Holding the old one keeps its ttyACM number taken, so the Teensy would
    come back as the next one: ttyACM0, ttyACM1, ttyACM0, ... on every upload."""

    def __init__(self, given: str | None):
        self.given, self.path, self.fd, self.t_try = given, None, None, -10.0

    def ready(self, now: float) -> bool:
        if self.fd is None and now - self.t_try >= 1.0:
            self.t_try = now
            path = find_teensy(self.given)
            if path:
                try:
                    fd = os.open(path, os.O_WRONLY | os.O_NOCTTY | os.O_NONBLOCK)
                    tty.setraw(fd)  # no echo: the tty must never send the Teensy's own lines back to it
                    self.fd, self.path = fd, path
                except (OSError, termios.error):
                    pass
        return self.fd is not None

    def send(self, line: str) -> bool:
        if self.fd is None:
            return False
        try:
            os.write(self.fd, STX + line.encode() + b"\n")
            return True
        except BlockingIOError:
            return False  # the Teensy is not reading: dropped
        except OSError as e:
            if e.errno not in (errno.EIO, errno.ENXIO, errno.ENODEV):
                raise
            self.close()
            return False

    def close(self) -> None:
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def shown(self) -> str:
        return os.path.realpath(self.path) if self.path else "?"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rs485", help="the USB485 adapter (default: the only /dev/ttyUSB*)")
    ap.add_argument("--teensy", help="the Teensy (default: the only /dev/ttyACM*)")
    ap.add_argument("--invert", choices=("auto", "yes", "no"), default="auto",
                    help="A/B swapped: decode inverted (auto: whichever decodes)")
    a = ap.parse_args()

    port = RE.Port(RE.find_port(a.rs485))
    if port.configure(BAUD, FORMAT) is None:
        sys.exit(f"{port.path}: the adapter refuses {BAUD} baud")
    framer = RE.Framer(RE.default_gap(BAUD, FORMAT), proto="raw")
    tries = {"auto": (False, True), "yes": (True,), "no": (False,)}[a.invert]
    teensy = Teensy(a.teensy)
    t0 = time.monotonic()
    t_bytes = t_speed = -10.0
    speed, sent = None, 0
    t_show = 0.0
    try:
        while True:
            poll = select.poll()
            poll.register(port.fd, select.POLLIN)
            if teensy.fd is not None:
                poll.register(teensy.fd, 0)  # only POLLHUP / POLLERR: the Teensy rebooted or was unplugged
            events = dict(poll.poll(100))
            if teensy.fd is not None and teensy.fd in events:
                teensy.close()
            readable = port.fd in events
            now = time.monotonic() - t0
            frames = []
            if readable:
                data, errs = port.read()
                if data:
                    t_bytes = now
                    frames = framer.feed(now, data, errs)
            for fr in frames + framer.poll(now):
                for key, val in RE.display_items(fr.data, tries)[0]:
                    m = SPEED_TEXT.fullmatch(val) if key == SPEED_KEY else None
                    if m:
                        speed, t_speed = float(m.group(1)), now
                        if teensy.ready(now) and teensy.send(f"M {speed:g}"):
                            sent += 1
            if now - t_show >= 0.5:
                t_show = now
                teensy.ready(now)
                if now - t_bytes > 2:
                    state = f"! RS485 {port.path}: bus silent (UGV on? adapter wires?)"
                elif now - t_speed > 3:
                    state = "! no speed on the display bus"
                else:
                    state = f"speed {speed:g} km/h"
                where = f"-> Teensy {teensy.shown()} ({sent} sent)" if teensy.fd is not None else "! no Teensy (/dev/ttyACM*)"
                sys.stdout.write(f"\r{state}   {where}\x1b[K")
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        teensy.send("R")
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
