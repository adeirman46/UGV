#!/usr/bin/env python3
"""What is an RC receiver sending? CRSF, S.Bus, iBUS, or nothing; read through a USB-TTL adapter.

    adapter RX <- the receiver's signal wire (the one that goes to the CH32V003)
    adapter GND <- receiver GND        (nothing else; adapter TX stays unconnected)

    python3 rc_detect.py               listen at each protocol's rate, say which one it is
    python3 rc_detect.py --seconds 2   longer per try

  CRSF   (ExpressLRS default)  420000 baud 8N1, normal levels: C8 <len> 16 <22 bytes> <CRC-8/DVB-S2>
  iBUS   (FlySky)              115200 8N1: 20 40 <28 bytes> <0xFFFF - sum, LE>
  S.Bus  (Futaba/FrSky)        100000 8E2, INVERTED: this adapter cannot un-invert, so S.Bus
                               shows only as busy, unreadable bytes in ~3 ms bursts

Stdlib only.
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

TCGETS2, TCSETS2, BOTHER, CBAUD = 0x802C542A, 0x402C542B, 0o010000, 0o010017


def crc8_dvb_s2(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0xD5) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def configure(fd: int, baud: int, parity_even: bool = False, two_stop: bool = False) -> None:
    buf = bytearray(44)
    fcntl.ioctl(fd, TCGETS2, buf)
    _i, _o, c, _l, line, cc, _is, _os = struct.unpack("@IIIIB19sII", buf)
    c &= ~(CBAUD | termios.CSIZE | termios.PARENB | termios.PARODD | termios.CSTOPB | termios.CRTSCTS)
    c |= BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL
    if parity_even:
        c |= termios.PARENB
    if two_stop:
        c |= termios.CSTOPB
    cc = bytearray(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    fcntl.ioctl(fd, TCSETS2, struct.pack("@IIIIB19sII", 0, 0, c, 0, line, bytes(cc), baud, baud))
    time.sleep(0.05)
    termios.tcflush(fd, termios.TCIFLUSH)


def listen(fd: int, secs: float) -> bytes:
    data, t_end = bytearray(), time.monotonic() + secs
    while time.monotonic() < t_end:
        if select.select([fd], [], [], 0.02)[0]:
            try:
                data += os.read(fd, 4096)
            except BlockingIOError:
                pass
    return bytes(data)


def bursts(fd: int, secs: float, gap: float = 0.002) -> list[tuple[float, bytes]]:
    """(start time, bytes) of each burst of traffic; 1 ms USB latency makes the gaps visible."""
    try:
        ser = bytearray(72)
        fcntl.ioctl(fd, 0x541E, ser)
        struct.pack_into("i", ser, 16, struct.unpack_from("i", ser, 16)[0] | (1 << 13))
        fcntl.ioctl(fd, 0x541F, ser)
    except OSError:
        pass
    termios.tcflush(fd, termios.TCIFLUSH)
    out, cur, t0, last = [], bytearray(), 0.0, None
    t_end = time.monotonic() + secs
    while time.monotonic() < t_end:
        if select.select([fd], [], [], 0.002)[0]:
            try:
                d = os.read(fd, 4096)
            except BlockingIOError:
                d = b""
            now = time.monotonic()
            if d:
                if last is not None and now - last > gap and cur:
                    out.append((t0, bytes(cur)))
                    cur = bytearray()
                if not cur:
                    t0 = now
                cur += d
                last = now
    return out[1:]  # the first may have started before listening did


def crsf_frames(d: bytes) -> list[tuple[int, int, bytes]]:
    """Valid CRSF frames: (address, type, payload)."""
    out, i = [], 0
    while i + 4 <= len(d):
        addr, ln = d[i], d[i + 1]
        if addr in (0xC8, 0xEE, 0xEA, 0xEC) and 2 <= ln <= 62 and i + 2 + ln <= len(d):
            body = d[i + 2:i + 2 + ln]
            if crc8_dvb_s2(body[:-1]) == body[-1]:
                out.append((addr, body[0], body[1:-1]))
                i += 2 + ln
                continue
        i += 1
    return out


def crsf_channels(payload: bytes) -> list[int]:
    bits = int.from_bytes(payload[:22], "little")
    return [(bits >> (11 * k)) & 0x7FF for k in range(16)]


def ibus_frames(d: bytes) -> list[list[int]]:
    out = []
    for i in range(len(d) - 31):
        if d[i] == 0x20 and d[i + 1] == 0x40:
            f = d[i:i + 32]
            if (0xFFFF - sum(f[:30])) & 0xFFFF == f[30] | f[31] << 8:
                out.append([f[2 + 2 * k] | f[3 + 2 * k] << 8 for k in range(14)])
    return out


def sbus_frames(d: bytes) -> list[list[int]]:
    out = []
    for i in range(len(d) - 24):
        if d[i] == 0x0F and (d[i + 24] == 0x00 or d[i + 24] & 0x0F == 0x04):
            bits = int.from_bytes(d[i + 1:i + 23], "little")
            out.append([(bits >> (11 * k)) & 0x7FF for k in range(16)])
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=1.5)
    args = ap.parse_args()
    port = args.port or next(iter(sorted(glob.glob("/dev/serial/by-id/*FTDI*")) + sorted(glob.glob("/dev/ttyUSB*"))), None)
    if not port:
        sys.exit("no USB-serial adapter found")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    print(f"{port}: listening to the receiver ({args.seconds:g} s per try). Move a stick while it runs.\n")
    found = False

    for baud in (420000, 416666):
        configure(fd, baud)
        d = listen(fd, args.seconds)
        fr = crsf_frames(d)
        rc = [p for a, t, p in fr if t == 0x16 and len(p) >= 22]
        print(f"CRSF  @ {baud}: {len(d)} bytes, {len(fr)} valid frames, {len(rc)} with channels")
        if rc:
            ch = crsf_channels(rc[-1])
            print(f"   -> CRSF. CH1..8 now: {ch[:8]}  (172..992..1811 = 1000..1500..2000 us)")
            found = True
            break

    configure(fd, 115200)
    d = listen(fd, args.seconds)
    ib = ibus_frames(d)
    print(f"iBUS  @ 115200: {len(d)} bytes, {len(ib)} valid frames")
    if ib:
        print(f"   -> iBUS. CH1..8 now: {ib[-1][:8]} us")
        found = True

    configure(fd, 100000, parity_even=True, two_stop=True)
    d = listen(fd, args.seconds)
    sb = sbus_frames(d)
    print(f"S.Bus @ 100000 8E2 (normal levels): {len(d)} bytes, {len(sb)} valid frames")
    if sb:
        print(f"   -> NON-inverted S.Bus. CH1..8 now: {sb[-1][:8]}")
        found = True
    elif d and not found:
        # Not CRSF, iBUS or plain S.Bus. Describe the bursts: their period says what sent
        # them (S.Bus: 7, 9 or 14 ms, ~21-23 unreadable bytes each when inverted), and
        # whether whole bursts differ says whether the data moves.
        bs = bursts(fd, max(args.seconds, 2.0))
        lens = sorted(len(b) for _, b in bs)
        periods = sorted(bs[i + 1][0] - bs[i][0] for i in range(len(bs) - 1))
        distinct = len({b for _, b in bs})
        period_ms = 1000 * periods[len(periods) // 2] if periods else 0
        print(f"   no valid frame of any kind. {len(bs)} bursts, about {lens[len(lens) // 2] if lens else 0} bytes"
              f" every {period_ms:.1f} ms, {distinct} different")
        print("   " + ("the data CHANGES between bursts: something live is on this wire" if distinct > 1
                      else "every burst identical: nothing on this wire is changing"))
        if 6 <= period_ms <= 15:
            print("   a 7 / 9 / 14 ms period fits INVERTED S.Bus, which this adapter cannot decode")
        print(f"   sample: {bs[0][1][:24].hex(' ') if bs else d[:24].hex(' ')}")
        found = True
    if not found and not d:
        print("\nNOTHING at any rate: the receiver sends nothing. Power? Bound (LED solid)? Right wire?")
    os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
