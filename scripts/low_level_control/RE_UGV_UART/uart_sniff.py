#!/usr/bin/env python3
"""What the UGV's S.Bus -> UART module (a CH32V003) sends, read through a USB-TTL adapter.

    python3 uart_sniff.py                       live: every packet, the moment it arrives
    python3 uart_sniff.py --changes             only packets that differ from the one before
    python3 uart_sniff.py --log run.txt         ... and every packet to a file, timestamped
    python3 uart_sniff.py --dec                 bytes in decimal
    python3 uart_sniff.py --decode              the fields: channels A-D, flag bytes, CRC check
    python3 uart_sniff.py --seconds 120         stop after two minutes, then list the distinct packets

Found on the bench (2026-12-03): 100000 baud, one packet every ~22 ms. The framing is
8E2: the CH32V003 has a single UART, which takes S.Bus (8E2) in and so sends 8E2 out.
Read as 8N1 the parity bit throws the byte boundaries off, and one packet comes out as
two or three different "kinds" (12-14 bytes) that change by themselves.
"*" marks a byte that changed since the packet before. Move one control at a time.

Wiring: adapter RX <- module TX, adapter GND <- module GND, nothing else (the
adapter's VCC stays unconnected). Stdlib only, no pyserial: termios2 sets the
non-standard baud, and the FTDI's latency timer goes down to 1 ms so the gap
between packets is visible from user space.
"""

from __future__ import annotations

import argparse
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time

TCGETS2, TCSETS2 = 0x802C542A, 0x402C542B  # Linux, struct termios2 (44 bytes)
TIOCGSERIAL, TIOCSSERIAL, ASYNC_LOW_LATENCY = 0x541E, 0x541F, 1 << 13
BOTHER, CBAUD = 0o010000, 0o010017


def find_port() -> str:
    for pattern in ("/dev/serial/by-id/*FTDI*", "/dev/serial/by-id/*FT232*", "/dev/ttyUSB*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    sys.exit("no USB-serial adapter found (--port /dev/ttyUSBx)")


FORMATS = {"8N1": (0, 0, 0), "8E1": (1, 0, 0), "8O1": (1, 1, 0),  # parity on, odd, two stop bits
           "8N2": (0, 0, 1), "8E2": (1, 0, 1), "8O2": (1, 1, 1)}


def open_port(port: str, baud: int, fmt: str = "8E2") -> int:
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except PermissionError:
        sys.exit(f"{port}: permission denied (sudo usermod -aG dialout $USER, then log in again)")
    buf = bytearray(44)
    fcntl.ioctl(fd, TCGETS2, buf)
    _i, _o, c, _l, line, cc, _is, _os = struct.unpack("@IIIIB19sII", buf)
    c &= ~(CBAUD | termios.CSIZE | termios.PARENB | termios.PARODD | termios.CSTOPB | termios.CRTSCTS)
    c |= BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL  # any baud
    parenb, parodd, two = FORMATS[fmt]
    if parenb:
        c |= termios.PARENB
    if parodd:
        c |= termios.PARODD
    if two:
        c |= termios.CSTOPB
    cc = bytearray(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    fcntl.ioctl(fd, TCSETS2, struct.pack("@IIIIB19sII", 0, 0, c, 0, line, bytes(cc), baud, baud))
    # The FTDI holds bytes back for up to 16 ms by default: long enough to glue
    # two packets together. Low latency makes it 1 ms.
    try:
        ser = bytearray(72)
        fcntl.ioctl(fd, TIOCGSERIAL, ser)
        flags = struct.unpack_from("i", ser, 16)[0]
        struct.pack_into("i", ser, 16, flags | ASYNC_LOW_LATENCY)
        fcntl.ioctl(fd, TIOCSSERIAL, ser)
    except OSError:
        print("(could not set low latency: packets may run together)", file=sys.stderr)
    # While the port was closed the chip kept filling (and overflowing) its own
    # buffer; that stale tail still arrives after a flush. Drain it first.
    t_end = time.monotonic() + 0.3
    while time.monotonic() < t_end:
        if select.select([fd], [], [], 0.05)[0]:
            try:
                os.read(fd, 4096)
            except BlockingIOError:
                pass
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def crc8(data: bytes) -> int:
    """CRC-8, poly 0x07, init 0: both check bytes of the module's frame."""
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def fmt_decoded(p: bytes) -> str | None:
    """A 15-byte frame -> 'A 20000  B 20048  C 20000  D 19926 | b10 8A  b12 FF | crc ok', else None.

    DC <crc8 of 2..12> <A> <B> <C> <D> (uint16 big-endian, 20000 = centre) b10 b11 b12 CD <crc8 of 0..13>
    """
    if len(p) != 15 or p[0] != 0xDC:
        return None
    ch = "  ".join(f"{n} {p[2 + 2 * i] << 8 | p[3 + 2 * i]:5d}" for i, n in enumerate("ABCD"))
    ok = crc8(p[2:13]) == p[1] and crc8(p[:14]) == p[14]
    return f"{ch} | b10 {p[10]:02X}  b11 {p[11]:02X}  b12 {p[12]:02X} | crc {'ok' if ok else 'BAD'}"


def fmt_bytes(p: bytes, ref: bytes | None, dec: bool, color: bool) -> str:
    out = []
    for i, b in enumerate(p):
        changed = ref is not None and (i >= len(ref) or ref[i] != b)
        cell = f"{b:3d}" if dec else f"{b:02X}"
        if changed:
            out.append(f"\x1b[1;33m*{cell}\x1b[0m" if color else f"*{cell}")
        else:
            out.append(f" {cell}")
    return "".join(out)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", help="default: the first FTDI / ttyUSB")
    ap.add_argument("--baud", type=int, default=100000)
    ap.add_argument("--format", default="8E2", choices=sorted(FORMATS),
                    help="framing (default 8E2: the CH32V003 has one UART, and S.Bus sets it to 8E2)")
    ap.add_argument("--gap", type=float, default=4.0, help="ms of silence that ends a packet (default 4)")
    ap.add_argument("--log", help="write every packet here: seconds, then hex")
    ap.add_argument("--changes", action="store_true", help="print only packets that differ from the one before")
    ap.add_argument("--dec", action="store_true", help="bytes in decimal")
    ap.add_argument("--decode", action="store_true", help="show the frame's fields: channels A-D, flags, CRC")
    ap.add_argument("--no-color", action="store_true")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl-C)")
    args = ap.parse_args()

    port = args.port or find_port()
    fd = open_port(port, args.baud, args.format)
    color = not args.no_color and sys.stdout.isatty()
    log = open(args.log, "w") if args.log else None
    print(f"{port}: {args.baud} baud {args.format}, a packet ends after {args.gap:g} ms of silence. Ctrl-C stops.")

    t0 = time.monotonic()
    gap = args.gap / 1000
    hold = max(3 * gap, 0.010)  # a short packet may still be finished within this
    cur, t_last, t_start = bytearray(), 0.0, 0.0
    synced = False  # bytes before the first silence may be the tail of a packet
    lengths: dict[int, int] = {}

    def usual_length() -> int:
        """The most common packet length once 20 packets are in, else 0."""
        if sum(lengths.values()) < 20:
            return 0
        return max(lengths, key=lengths.get)

    def ends(now: float) -> bool:
        """Has the packet in `cur` ended? A pause on the USB side can split a packet
        in two; one shorter than usual waits up to `hold` for the rest."""
        quiet = now - t_last
        if quiet <= gap:
            return False
        n = usual_length()
        return not (n and len(cur) < n and quiet <= hold)
    shown: bytes | None = None
    same = count = 0
    window, last_print = 0, t0
    distinct: dict[bytes, list] = {}

    def packet(p: bytes, t: float) -> None:
        nonlocal shown, same, count, window, last_print
        count += 1
        window += 1
        d = distinct.setdefault(p, [0, t - t0])
        d[0] += 1
        if log:
            log.write(f"{t - t0:.4f} {p.hex(' ')}\n")
        if not args.changes or p != shown:
            extra = f"   ({same} the same before)" if args.changes and same else ""
            body = (fmt_decoded(p) if args.decode else None) or fmt_bytes(p, shown, args.dec, color)
            print(f"{t - t0:9.3f} {len(p):2d}B {body}{extra}", flush=True)
            shown, same, last_print = p, 0, time.monotonic()
        else:
            same += 1

    try:
        while True:
            now = time.monotonic()
            if args.seconds and now - t0 >= args.seconds:
                break
            r, _, _ = select.select([fd], [], [], 0.002)
            now = time.monotonic()
            if r:
                try:
                    data = os.read(fd, 4096)
                except BlockingIOError:
                    data = b""
                for b in data:  # one read holds two packets only if their gap < the 1 ms latency
                    if cur and ends(now):
                        if synced:
                            lengths[len(cur)] = lengths.get(len(cur), 0) + 1
                            packet(bytes(cur), t_start)
                        synced = True
                        cur.clear()
                    if not cur:
                        t_start = now
                    cur.append(b)
                    t_last = now
            if cur and ends(now):
                if synced:
                    lengths[len(cur)] = lengths.get(len(cur), 0) + 1
                    packet(bytes(cur), t_start)
                synced = True
                cur.clear()
            if now - last_print > 5:  # only reached when nothing printed for 5 s
                rate = window / (now - last_print)
                print(f"{now - t0:9.3f} .. {rate:.1f} packets a second, none changed" if rate
                      else f"{now - t0:9.3f} .. nothing for 5 s: wires on RX and GND?", flush=True)
                window, last_print = 0, now
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
        if log:
            log.close()
    print(f"\n{count} packets, {len(distinct)} different:")
    for p, (n, first) in sorted(distinct.items(), key=lambda kv: kv[1][1])[:40]:
        print(f"  first at {first:8.3f} s, x{n:<5d} {p.hex(' ').upper()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
