#!/usr/bin/env python3
"""The rear camera's tilt, from the DGX: commands to the Teensy that drives it.

The Teensy turns these channel values into a 50 Hz PWM pulse on pin 3 (the
camera's brown PWM wire; it follows CH15 by default) and, only if switched on
with --sbus, an S.Bus stream on pin 1.

    python3 ugv/tools/rear_camera/siyi_sbus.py --find          which port the Teensy is on
    python3 ugv/tools/rear_camera/siyi_sbus.py --status        what it is sending now
    python3 ugv/tools/rear_camera/siyi_sbus.py --set 15 1700   one channel, in microseconds
    python3 ugv/tools/rear_camera/siyi_sbus.py --sweep 15      1500 -> 1700 -> 1300 -> 1500, to see it move
    python3 ugv/tools/rear_camera/siyi_sbus.py --sweep --sbus  the same, with S.Bus on pin 1 too
    python3 ugv/tools/rear_camera/siyi_sbus.py --center        every channel back to 1500
    python3 ugv/tools/rear_camera/siyi_sbus.py --mute          stop sending S.Bus (--unmute resumes)
    python3 ugv/tools/rear_camera/siyi_sbus.py --peek --port /dev/ttyACM0   what ANY board prints, sending nothing

The Teensy (scripts/low_level_control/rear-camera) sends a full S.Bus frame
every 14 ms by itself. This script only changes what is in that frame. Values
are pulse widths in microseconds, as SIYI's apps show them: 1500 is centre,
and 1050 / 1950 are the ends of an MK15 stick.

Needs only pyserial, so it runs on the host as well as in the container.
"""

from __future__ import annotations

import argparse
import glob
import sys
import time

import serial

BANNER = "SIYI-SBUS"          # the firmware's USB product name and its "?" reply
CENTER_US = 1500
MIN_US, MAX_US = 880, 2159    # what the firmware accepts (S.Bus 0..2047)


def find_ports() -> list[str]:
    """Only boards that NAME themselves SIYI-SBUS (firmware's usb_names.c).
    Opening anything else could steal bytes from the V6X or another Teensy."""
    return sorted(glob.glob(f"/dev/serial/by-id/*{BANNER}*"))


def other_teensies() -> list[str]:
    return [p for p in sorted(glob.glob("/dev/serial/by-id/usb-Teensyduino_*")) if BANNER not in p]


class SbusLink:
    """The USB serial link to the Teensy. Reopens itself if the cable comes out."""

    RETRY_S = 2.0

    def __init__(self, port: str | None = None) -> None:
        self.port = port
        self.open_port = ""
        self.status = ""
        self.error = ""
        self._ser: serial.Serial | None = None
        self._next_try = 0.0

    @property
    def connected(self) -> bool:
        return self._ser is not None

    def open(self) -> bool:
        ports = [self.port] if self.port else find_ports()
        if not ports:
            self.error = f"no {BANNER} Teensy on USB"
            others = other_teensies()
            if others:
                self.error += f" (a Teensy without the rear-camera firmware is: {others[0]})"
            return False
        try:
            ser = serial.Serial(ports[0], 115200, timeout=0.3, write_timeout=0.3)
        except (serial.SerialException, OSError) as e:
            self.error = f"{ports[0]}: {e}"
            if "ermission" in str(e):
                self.error += " (needs group dialout: sudo usermod -aG dialout $USER, then log in again)"
            return False
        try:
            ser.reset_input_buffer()
            ser.write(b"?\n")
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                line = ser.readline().decode(errors="replace").strip()
                if line.startswith(BANNER):
                    self._ser, self.open_port, self.status, self.error = ser, ports[0], line, ""
                    return True
        except (serial.SerialException, OSError) as e:
            self.error = f"{ports[0]}: {e}"
            ser.close()
            return False
        ser.close()
        self.error = f"{ports[0]} did not answer as {BANNER}: is the rear-camera firmware on it?"
        return False

    def ensure(self) -> bool:
        """Connected, or one reopen attempt every RETRY_S, so a caller in a GUI
        loop never blocks for long on a Teensy that is not there."""
        if self._ser is not None:
            return True
        now = time.monotonic()
        if now < self._next_try:
            return False
        self._next_try = now + self.RETRY_S
        return self.open()

    def send(self, line: str) -> bool:
        """Fire and forget. The OK replies are drained, not waited for."""
        if not self.ensure():
            return False
        try:
            self._ser.write((line + "\n").encode())
            if self._ser.in_waiting:
                self._ser.read(self._ser.in_waiting)
            return True
        except (serial.SerialException, OSError) as e:
            self.error = f"lost {self.open_port}: {e}"
            self.close()
            return False

    def ask(self, line: str, timeout: float = 1.0) -> str:
        """Send one command and return the Teensy's one-line answer."""
        if not self.ensure():
            raise RuntimeError(self.error)
        self._ser.reset_input_buffer()
        self._ser.write((line + "\n").encode())
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            reply = self._ser.readline().decode(errors="replace").strip()
            if reply:
                return reply
        raise RuntimeError(f"no answer to {line!r} from {self.open_port}")

    def set(self, ch: int, us: float) -> bool:
        return self.send(f"C {int(ch)} {int(round(us))}")

    def center_all(self) -> bool:
        return self.send("R")

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except (serial.SerialException, OSError):
                pass
        self._ser = None


def peek(port: str, seconds: float = 2.5) -> str:
    """What a board prints by itself. Sends nothing: safe on a board that is
    not ours, to see what it is before flashing over it."""
    with serial.Serial(port, 115200, timeout=0.2) as ser:
        buf, end = b"", time.monotonic() + seconds
        while time.monotonic() < end:
            buf += ser.read(512)
    return buf.decode(errors="replace").strip()[:400] or "(nothing in %.1f s)" % seconds


def sweep(link: SbusLink, ch: int, lo: int, hi: int, seconds: float) -> None:
    """Centre -> high -> low -> centre, at 50 Hz, printing as it goes."""
    legs = [(CENTER_US, hi), (hi, lo), (lo, CENTER_US)]
    per_leg = seconds / 3
    for a, b in legs:
        steps = max(1, int(per_leg * 50))
        for i in range(steps + 1):
            us = a + (b - a) * i / steps
            if not link.set(ch, us):
                raise RuntimeError(link.error)
            if i % 25 == 0:
                print(f"  CH{ch} {us:6.0f} us", flush=True)
            time.sleep(1 / 50)
    link.set(ch, CENTER_US)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help=f"serial port (default: the /dev/serial/by-id/*{BANNER}* one)")
    do = ap.add_mutually_exclusive_group(required=True)
    do.add_argument("--find", action="store_true", help="print the Teensy's port and exit")
    do.add_argument("--status", action="store_true", help="what the Teensy is sending")
    do.add_argument("--set", nargs=2, type=int, metavar=("CH", "US"), help="one channel to a pulse width")
    do.add_argument("--sweep", nargs="?", type=int, const=15, metavar="CH", help="sweep a channel (default 15, the tilt)")
    do.add_argument("--center", action="store_true", help="every channel to 1500 us")
    do.add_argument("--mute", action="store_true", help="stop sending S.Bus frames (the line idles)")
    do.add_argument("--unmute", action="store_true", help="send S.Bus frames again")
    do.add_argument("--peek", action="store_true", help="print what --port sends by itself; sends nothing")
    ap.add_argument("--sbus", action="store_true", help="with --sweep: also send S.Bus on pin 1 (default PWM only)")
    ap.add_argument("--plain", action="store_true", help="with --sweep --sbus: S.Bus un-inverted (I 0)")
    # Narrow on purpose: at 1950 us the gimbal stalled at an end and its motor got hot.
    ap.add_argument("--min", type=int, default=1300, help="sweep low end, us (default 1300)")
    ap.add_argument("--max", type=int, default=1700, help="sweep high end, us (default 1700)")
    ap.add_argument("--seconds", type=float, default=6.0, help="sweep duration (default 6)")
    args = ap.parse_args()

    if args.find:
        ports = [args.port] if args.port else find_ports()
        if not ports:
            print(f"no {BANNER} Teensy on USB", file=sys.stderr)
            return 1
        print(ports[0])
        return 0

    if args.peek:
        if not args.port:
            ap.error("--peek needs --port")
        try:
            print(peek(args.port))
        except (serial.SerialException, OSError) as e:
            print(f"{args.port}: {e}", file=sys.stderr)
            return 1
        return 0

    link = SbusLink(args.port)
    if not link.open():
        print(link.error, file=sys.stderr)
        return 1
    try:
        if args.status:
            print(f"{link.open_port}\n{link.ask('?')}")
        elif args.set or args.center or args.mute or args.unmute:
            reply = link.ask("C {} {}".format(*args.set) if args.set else
                             "R" if args.center else "O 0" if args.mute else "O 1")
            print(reply)
            return 1 if reply.startswith("ERR") else 0
        else:
            print(link.ask("O 1" if args.sbus else "O 0"), link.ask("I 0" if args.plain else "I 1"),
                  link.ask(f"P {args.sweep}"))
            print(f"sweeping CH{args.sweep}: {CENTER_US} -> {args.max} -> {args.min} -> {CENTER_US} us "
                  f"over {args.seconds:.0f} s — watch the camera")
            sweep(link, args.sweep, args.min, args.max, args.seconds)
            print("done — back at 1500 us")
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
