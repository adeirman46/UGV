#!/usr/bin/env python3
"""Feed the CH32V003 known S.Bus, record its UART: how it turns one into the other.

    BAYCKRC receiver --S.Bus--> Teensy pin 0 | pin 8 --S.Bus--> CH32V003 S.Bus input
    CH32V003 UART TX ----------> USB-TTL adapter RX            (GND shared by all)

The Teensy runs this folder's firmware (USB name UGV-SBUS-MITM): it passes the
receiver through, and "C <ch> <us>" over USB overrides a channel. The receiver does
not even need to be on: with no S.Bus coming in, the Teensy makes the frames itself.

    python3 sbus_sweep.py                    CH1..CH7, 1000 -> 2000 us in steps of 50
    python3 sbus_sweep.py --ch 2             one channel
    python3 sbus_sweep.py --ch 1-16 --step 100
    python3 sbus_sweep.py --csv sweep.csv    every recorded step, to a file

Every channel is held at 1500 us (PRND N, throttle 0) and one at a time is stepped
through its range; the packet the module settles on is recorded at each step. At the end: which bytes followed which channel,
by what rule, and the checksum: everything an emulator needs to replace the module.

Stdlib only (no pyserial). The module's UART: 100000 baud 8N1, 14-byte packets.
"""

from __future__ import annotations

import argparse
import csv
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from uart_table import find_checksums  # noqa: E402

TCGETS2, TCSETS2 = 0x802C542A, 0x402C542B
TIOCGSERIAL, TIOCSSERIAL, ASYNC_LOW_LATENCY = 0x541E, 0x541F, 1 << 13
BOTHER, CBAUD = 0o010000, 0o010017
NAMES = {1: "STEERING", 2: "THROTTLE", 3: "THROTTLE PIVOT", 4: "STEERING PIVOT",
         5: "AIM UP/DOWN", 6: "AIM L/R", 7: "PRND"}


def open_raw(port: str, baud: int) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    buf = bytearray(44)
    fcntl.ioctl(fd, TCGETS2, buf)
    _i, _o, c, _l, line, cc, _is, _os = struct.unpack("@IIIIB19sII", buf)
    c &= ~(CBAUD | termios.CSIZE | termios.PARENB | termios.PARODD | termios.CSTOPB | termios.CRTSCTS)
    c |= BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL
    cc = bytearray(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    fcntl.ioctl(fd, TCSETS2, struct.pack("@IIIIB19sII", 0, 0, c, 0, line, bytes(cc), baud, baud))
    return fd


def find_one(patterns: list[str], what: str) -> str:
    for pat in patterns:
        found = sorted(glob.glob(pat))
        if found:
            return found[0]
    sys.exit(f"{what} not found on USB ({' or '.join(patterns)})")


class Teensy:
    """The S.Bus man in the middle: one command per line, one OK/ERR reply each."""

    def __init__(self, port: str) -> None:
        self.fd = open_raw(port, 115200)  # USB: the rate is ignored
        self.buf = b""
        time.sleep(0.1)
        self._drain()

    def _drain(self) -> None:
        while select.select([self.fd], [], [], 0.02)[0]:
            try:
                os.read(self.fd, 4096)
            except BlockingIOError:
                break

    def cmd(self, line: str) -> str:
        os.write(self.fd, (line + "\n").encode())
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:
            while b"\n" in self.buf:
                reply, self.buf = self.buf.split(b"\n", 1)
                reply = reply.decode(errors="replace").strip()
                if reply.startswith(("OK", "ERR", "UGV-SBUS-MITM")):  # not the channel prints
                    return reply
            if select.select([self.fd], [], [], 0.05)[0]:
                try:
                    self.buf += os.read(self.fd, 4096)
                except BlockingIOError:
                    pass
        sys.exit(f"the Teensy did not answer '{line}': is it running this folder's firmware?")


class Module:
    """The CH32V003's UART through the USB-TTL adapter."""

    def __init__(self, port: str, baud: int, gap: float = 0.004) -> None:
        self.fd = open_raw(port, baud)
        self.gap = gap
        try:  # 1 ms USB latency, so the gap between packets shows
            ser = bytearray(72)
            fcntl.ioctl(self.fd, TIOCGSERIAL, ser)
            struct.pack_into("i", ser, 16, struct.unpack_from("i", ser, 16)[0] | ASYNC_LOW_LATENCY)
            fcntl.ioctl(self.fd, TIOCSSERIAL, ser)
        except OSError:
            pass

    def packets(self, seconds: float) -> list[bytes]:
        termios.tcflush(self.fd, termios.TCIFLUSH)
        out, cur, last = [], bytearray(), None
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            if select.select([self.fd], [], [], 0.002)[0]:
                try:
                    data = os.read(self.fd, 4096)
                except BlockingIOError:
                    data = b""
                now = time.monotonic()
                if data and last is not None and now - last > self.gap and cur:
                    out.append(bytes(cur))
                    cur = bytearray()
                cur += data
                if data:
                    last = now
        return out[1:]  # the first may have started before the flush

    def settle(self, keepalive=None, max_s: float = 3.0) -> tuple[bytes | None, bool]:
        """The packet the module settles on: two 0.2 s windows in a row agree."""
        prev = None
        t_end = time.monotonic() + max_s
        while time.monotonic() < t_end:
            if keepalive:
                keepalive()
            pk = self.packets(0.2)
            if not pk:
                prev = None
                continue
            top = Counter(pk).most_common(1)[0][0]
            if top == prev:
                return top, True
            prev = top
        return prev, False


def fit(xs: list[float], ys: list[float]) -> tuple[float, float, float]:
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    syy = sum((y - my) ** 2 for y in ys)
    if sxx == 0:
        return 0.0, my, 0.0
    a = sxy / sxx
    return a, my - a * mx, 1.0 if syy == 0 else sxy * sxy / (sxx * syy)


def describe(xs: list[int], ys: list[int]) -> str | None:
    """How ys follow xs: a straight line, two slopes meeting at 1500 us, steps, or not simply."""
    if len(set(ys)) == 1:
        return None
    a, b, r2 = fit(xs, ys)
    if r2 >= 0.99:
        return f"straight line: {ys[0]} at {xs[0]} us .. {ys[-1]} at {xs[-1]} us   (= {a:.4f} x us {b:+.1f})"
    lo = [(x, y) for x, y in zip(xs, ys) if x <= 1500]
    hi = [(x, y) for x, y in zip(xs, ys) if x >= 1500]
    if len(lo) >= 3 and len(hi) >= 3:
        r_lo = fit([x for x, _ in lo], [y for _, y in lo])[2]
        r_hi = fit([x for x, _ in hi], [y for _, y in hi])[2]
        if r_lo >= 0.99 and r_hi >= 0.99:
            mid = dict(zip(xs, ys)).get(1500, "?")
            return f"two slopes: {lo[0][1]} at {lo[0][0]} -> {mid} at 1500 -> {hi[-1][1]} at {hi[-1][0]} us"
    if len(set(ys)) <= 6:
        runs, start = [], 0
        for i in range(1, len(ys) + 1):
            if i == len(ys) or ys[i] != ys[start]:
                runs.append(f"{xs[start]}-{xs[i - 1]}: {ys[start]}")
                start = i
        return "steps: " + " | ".join(runs)
    return "changes, but not by a simple rule"


def analyze(ch: int, rest: bytes, rows: list[tuple[int, bytes | None, bool]]) -> list[str]:
    good = [(us, p) for us, p, _ in rows if p is not None and len(p) == len(rest)]
    if len(good) < 3:
        return ["  too few packets recorded"]
    xs = [us for us, _ in good]
    changed = sorted({i for _, p in good for i in range(len(rest)) if p[i] != rest[i]})
    if not changed:
        return [f"  nothing changed: the module ignores CH{ch} (or needs another channel set first)"]
    out, skip = [], set()
    for i in changed:
        if i in skip:
            continue
        u8 = [p[i] for _, p in good]
        s8 = [b - 256 if b > 127 else b for b in u8]
        d = describe(xs, u8)
        label = f"byte {i:2d}"
        if d and not d.startswith("straight") and describe(xs, s8, ) and describe(xs, s8).startswith("straight"):
            d, label, vals = describe(xs, s8), f"byte {i:2d} (signed)", s8
        else:
            vals = u8
        if (not d or not d.startswith("straight")) and i + 1 in changed:  # a 16-bit value?
            for be in (False, True):
                v16 = [(p[i] << 8 | p[i + 1]) if be else (p[i + 1] << 8 | p[i]) for _, p in good]
                d16 = describe(xs, v16)
                if d16 and d16.startswith("straight"):
                    d, label, vals = d16, f"bytes {i},{i + 1} ({'big' if be else 'little'}-endian 16-bit)", v16
                    skip.add(i + 1)
                    break
        out.append(f"  {label}: {d}")
        out.append(f"      values: {' '.join(str(v) for v in vals)}")
    return out


def parse_channels(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return [c for c in out if 1 <= c <= 16]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ch", default="1-7", help="channels, e.g. 2 or 1-7 or 1,4,7 (default 1-7)")
    ap.add_argument("--lo", type=int, default=1000)
    ap.add_argument("--hi", type=int, default=2000)
    ap.add_argument("--step", type=int, default=50)
    ap.add_argument("--baud", type=int, default=100000, help="the module's UART (default 100000)")
    ap.add_argument("--teensy", help="default: /dev/serial/by-id/*SBUS-MITM*")
    ap.add_argument("--adapter", help="default: the first FTDI / ttyUSB")
    ap.add_argument("--csv", help="save every step here")
    args = ap.parse_args()

    teensy = Teensy(args.teensy or find_one(["/dev/serial/by-id/*SBUS-MITM*"], "the UGV-SBUS-MITM Teensy"))
    module = Module(args.adapter or find_one(["/dev/serial/by-id/*FTDI*", "/dev/ttyUSB*"], "the USB-TTL adapter"),
                    args.baud)
    teensy.cmd("P 0")  # no channel prints while sweeping
    print("Teensy:", teensy.cmd("?"))
    keep = lambda: teensy.cmd("K")  # noqa: E731  overrides lapse after 0.5 s without a command

    # What the module sends from the receiver alone, then with everything held neutral.
    teensy.cmd("R")
    passthru, _ = module.settle()
    teensy.cmd("N")
    rest, _ = module.settle(keep)
    print(f"receiver only:         {passthru.hex(' ').upper() if passthru else '(no packets)'}")
    print(f"all channels 1500 us:  {rest.hex(' ').upper() if rest else '(no packets)'}")
    if rest is None:
        teensy.cmd("R")
        sys.exit("no packets from the module: adapter RX on its UART TX? module powered?")

    rows_csv, distinct = [], Counter()
    for ch in parse_channels(args.ch):
        teensy.cmd("N")
        rest_ch, _ = module.settle(keep)
        rest_ch = rest_ch or rest
        print(f"\nCH{ch} {NAMES.get(ch, '')}: {args.lo} -> {args.hi} us, step {args.step}; others 1500 us")
        print(f"    rest {rest_ch.hex(' ').upper()}")
        rows = []
        for us in range(args.lo, args.hi + 1, args.step):
            teensy.cmd(f"C {ch} {us}")
            p, stable = module.settle(keep)
            rows.append((us, p, stable))
            if p is not None:
                distinct[p] += 1
                marks = "".join(("*" if i >= len(rest_ch) or b != rest_ch[i] else " ") + f"{b:02X}"
                                for i, b in enumerate(p))
            else:
                marks = " (no packets)"
            print(f"  {us:5d}{marks}{'' if stable else '   (still changing)'}", flush=True)
            rows_csv.append({"channel": ch, "us": us, "packet": p.hex(" ") if p else "", "stable": stable})
        teensy.cmd(f"C {ch} 1500")
        print("\n".join(analyze(ch, rest_ch, rows)))

    teensy.cmd("R")  # every channel back to the receiver
    teensy.cmd("P 1")
    pk = [p for p in distinct if len(p) == len(rest)] + [rest]
    pk = list(dict.fromkeys(pk))
    print(f"\nchecksum, from {len(pk)} different packets:")
    if len(pk) >= 3:
        for h in find_checksums(pk) or ["none of sum / xor / CRC-8 / CRC-16 fits the last bytes"]:
            print("  " + h)
    else:
        print("  needs 3+ different packets")
    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["channel", "us", "packet", "stable"])
            w.writeheader()
            w.writerows(rows_csv)
        print(f"saved {len(rows_csv)} steps to {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
