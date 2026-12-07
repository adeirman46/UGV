#!/usr/bin/env python3
"""Reverse-engineer the UGV's RS485 bus (speed, battery) through a USB-RS485 adapter ("USB485 V1").

    python3 RE.py ports                           the adapters plugged in, and their chips
    python3 RE.py scan                            find the baud rate: listen at each, score what comes in
    python3 RE.py sniff -b 9600 --log idle.log    live: one row per message kind, bytes that change light up
    python3 RE.py analyze idle.log --volts 51.6   the fields that hold the pack voltage you measured
    python3 RE.py analyze speed.log               the fields that follow the speed levels you marked (keys 0-9)
    python3 RE.py analyze speed.log --field L14-AA5501:6:i16le --plot     one field over time
    python3 RE.py probe                           bus silent? ask it, read-only: Modbus IDs, JBD / Daly BMS
    python3 RE.py probe -b 9600 --dump 1 --watch --log regs.log           poll a Modbus device's registers
    python3 RE.py live                            the UGV's speed, battery, gear, mileage (./stream.sh logs it)
    python3 RE.py live --replay logs/x.log        ... decoded from a log instead

Wiring, to listen: adapter A (A+, D+, 485+) to the bus's A, B (B-, D-, 485-) to B, GND to the UGV's
ground. Leave the adapter's 5V / VCC terminal free. A and B the wrong way round harms nothing; it
gives garbage at every baud, so swap them when `scan` finds nothing that makes sense. To tell them
apart: UGV on, bus idle, multimeter between the two wires: A is the one 0.2-5 V above B.

A session:
  1. scan                     -> the baud rate (and the parity, if the adapter's driver reports errors)
  2. sniff --log idle.log     -> which messages there are, how often, which bytes move
  3. battery: measure the pack voltage with a multimeter, then: analyze idle.log --volts <V>
     Confirm the winner: plug the charger in (it rises) or drive (it sags) and watch that field.
  4. speed: UGV on stands, wheels / tracks off the ground. sniff --log speed.log, press 0 while
     stopped, drive slowly and press 1, faster 2, 3 ... back to 0; r flips the next levels to reverse.
     analyze speed.log ranks every field by how well it follows those levels.
  5. analyze speed.log --field <id> --plot shows the winner; its scale (rpm, m/s) comes from GNSS
     speed or from counting wheel turns.

Log format (text): "<seconds> rx <hex bytes>" for every read, "<seconds> mark +3" for every level
key, "tx" for what probe sent. A byte written "3a!" arrived with a framing / parity error.

Stdlib only (matplotlib for --plot). termios2 sets any baud. Framing and parity errors come back
marked when the adapter's driver reports them (FTDI does; `scan` tells you whether yours does).
"""

from __future__ import annotations

import argparse
import bisect
import csv
import errno
import fcntl
import glob
import os
import re
import select
import shutil
import statistics
import struct
import sys
import termios
import time
import tty
from collections import Counter, defaultdict, deque
from dataclasses import dataclass
from datetime import datetime

# ── serial port ─────────────────────────────────────────────────────────────
TCGETS2, TCSETS2 = 0x802C542A, 0x402C542B  # Linux, struct termios2 (44 bytes)
TIOCGSERIAL, TIOCSSERIAL, ASYNC_LOW_LATENCY = 0x541E, 0x541F, 1 << 13
BOTHER, CBAUD, IBSHIFT = 0o010000, 0o010017, 16
FORMATS = {"8N1": (0, 0, 0), "8E1": (1, 0, 0), "8O1": (1, 1, 0),  # parity on, odd, two stop bits
           "8N2": (0, 0, 1), "8E2": (1, 0, 1), "8O2": (1, 1, 1)}
SCAN_BAUDS = (1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400, 57600, 76800, 100000,
              115200, 125000, 230400, 250000, 460800, 500000, 921600, 1000000)
PROBE_BAUDS = (9600, 19200, 115200, 38400, 57600, 4800)
CHIPS = {"1a86:7523": "CH340", "1a86:7522": "CH340K", "1a86:5523": "CH341", "1a86:55d3": "CH343",
         "1a86:55d4": "CH9102", "0403:6001": "FT232R", "0403:6015": "FT230X", "0403:6010": "FT2232",
         "0403:6014": "FT232H", "10c4:ea60": "CP210x", "067b:2303": "PL2303"}


def char_time(baud: int, fmt: str) -> float:
    return (1 + 8 + (fmt[1] != "N") + int(fmt[2])) / baud


def default_gap(baud: int, fmt: str) -> float:
    """Silence that ends a frame: 5 characters, at least 5 ms (USB delivers in 1-16 ms lumps)."""
    return max(0.005, 5 * char_time(baud, fmt))


class Port:
    """A tty in raw mode at any baud. Bytes that arrive with a framing / parity error (or a break)
    come back flagged, when the driver reports them: PARMRK turns them into FF 00 <byte>."""

    def __init__(self, path: str):
        self.path = path
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except PermissionError:
            sys.exit(f"{path}: permission denied (sudo usermod -aG dialout $USER, then log in again)")
        except FileNotFoundError:
            sys.exit(f"{path}: no such port (python3 RE.py ports)")
        self._esc = 0
        self.baud, self.fmt = 0, "8N1"
        # The FTDI holds bytes back up to 16 ms by default, long enough to glue two frames together.
        try:
            ser = bytearray(72)
            fcntl.ioctl(self.fd, TIOCGSERIAL, ser)
            struct.pack_into("i", ser, 16, struct.unpack_from("i", ser, 16)[0] | ASYNC_LOW_LATENCY)
            fcntl.ioctl(self.fd, TIOCSSERIAL, ser)
        except OSError:
            pass

    def configure(self, baud: int, fmt: str = "8N1") -> int | None:
        """Set baud and framing; returns the baud the adapter really runs at, None if it refuses."""
        buf = bytearray(44)
        fcntl.ioctl(self.fd, TCGETS2, buf)
        _i, _o, c, _l, line, cc, _is, _os = struct.unpack("@IIIIB19sII", buf)
        c &= ~(CBAUD | (CBAUD << IBSHIFT) | termios.CSIZE | termios.PARENB | termios.PARODD
               | termios.CSTOPB | termios.CRTSCTS)
        c |= BOTHER | termios.CS8 | termios.CREAD | termios.CLOCAL
        parenb, parodd, two = FORMATS[fmt]
        c |= (termios.PARENB if parenb else 0) | (termios.PARODD if parodd else 0) | (termios.CSTOPB if two else 0)
        cc = bytearray(cc)
        cc[termios.VMIN] = cc[termios.VTIME] = 0
        iflag = termios.INPCK | termios.PARMRK  # error -> FF 00 x, break -> FF 00 00, a real FF -> FF FF
        try:
            fcntl.ioctl(self.fd, TCSETS2, struct.pack("@IIIIB19sII", iflag, 0, c, 0, line, bytes(cc), baud, baud))
            fcntl.ioctl(self.fd, TCGETS2, buf)
        except OSError:
            return None
        self.baud, self.fmt = baud, fmt
        self.drain(0.15)
        return struct.unpack("@IIIIB19sII", buf)[7] or baud

    def drain(self, seconds: float) -> None:
        """Throw away what is buffered (the chip kept filling while nobody read)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if select.select([self.fd], [], [], 0.02)[0]:
                self.read()
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self._esc = 0

    def read(self) -> tuple[bytes, list[int]]:
        """What has arrived, and the indexes of the bytes that came with an error."""
        try:
            raw = os.read(self.fd, 4096)
        except BlockingIOError:
            return b"", []
        except OSError as e:
            if e.errno in (errno.EIO, errno.ENXIO, errno.ENODEV):
                sys.exit(f"\n{self.path}: the adapter went away (unplugged?)")
            raise
        out, errs = bytearray(), []
        for b in raw:
            if self._esc == 0:
                if b == 0xFF:
                    self._esc = 1
                else:
                    out.append(b)
            elif self._esc == 1:
                if b == 0x00:
                    self._esc = 2
                else:
                    out.append(0xFF)
                    if b != 0xFF:
                        out.append(b)
                    self._esc = 0
            else:
                errs.append(len(out))
                out.append(b)
                self._esc = 0
        return bytes(out), errs

    def write(self, data: bytes) -> None:
        os.write(self.fd, data)
        termios.tcdrain(self.fd)


def usb_info(dev: str) -> dict:
    p = os.path.realpath(f"/sys/class/tty/{os.path.basename(dev)}/device")
    drv = os.path.basename(os.path.realpath(p + "/driver")) if os.path.exists(p + "/driver") else "?"
    while p != "/" and not os.path.exists(p + "/idVendor"):
        p = os.path.dirname(p)

    def rd(attr: str) -> str:
        try:
            with open(f"{p}/{attr}") as f:
                return f.read().strip()
        except OSError:
            return ""
    vid = f"{rd('idVendor')}:{rd('idProduct')}"
    return {"id": vid, "chip": CHIPS.get(vid, "?"), "driver": drv, "product": rd("product"),
            "maker": rd("manufacturer"), "serial": rd("serial")}


def find_port(given: str | None) -> str:
    if given:
        return given
    usb = sorted(glob.glob("/dev/ttyUSB*"))
    if len(usb) == 1:
        return usb[0]
    if not usb:
        sys.exit("no USB-RS485 adapter (/dev/ttyUSB*) found: python3 RE.py ports")
    sys.exit(f"several adapters ({', '.join(usb)}): pick one with --port (python3 RE.py ports)")


# ── checksums ───────────────────────────────────────────────────────────────
def _table(poly: int, reflected: bool, width: int) -> list[int]:
    t, top, mask = [], 1 << (width - 1), (1 << width) - 1
    for i in range(256):
        c = i if reflected else i << (width - 8)
        for _ in range(8):
            if reflected:
                c = (c >> 1) ^ poly if c & 1 else c >> 1
            else:
                c = ((c << 1) ^ poly) & mask if c & top else (c << 1) & mask
        t.append(c)
    return t


_MODBUS, _CCITT = _table(0xA001, True, 16), _table(0x1021, False, 16)
_CRC8, _MAXIM = _table(0x07, False, 8), _table(0x8C, True, 8)


def crc16_modbus(d: bytes, c: int = 0xFFFF) -> int:
    for b in d:
        c = (c >> 8) ^ _MODBUS[(c ^ b) & 0xFF]
    return c


def crc16_ccitt(d: bytes, c: int) -> int:
    for b in d:
        c = ((c << 8) & 0xFFFF) ^ _CCITT[((c >> 8) ^ b) & 0xFF]
    return c


def crc8(d: bytes, table: list[int]) -> int:
    c = 0
    for b in d:
        c = table[c ^ b]
    return c


def _xor(d: bytes) -> int:
    x = 0
    for b in d:
        x ^= b
    return x


CHECKS8 = {"sum8": lambda d: sum(d) & 0xFF, "-sum8": lambda d: -sum(d) & 0xFF, "~sum8": lambda d: ~sum(d) & 0xFF,
           "xor8": _xor, "CRC-8": lambda d: crc8(d, _CRC8), "CRC-8/MAXIM": lambda d: crc8(d, _MAXIM)}
CHECKS16 = {  # name: (function, big-endian)
    "sum16 LE": (lambda d: sum(d) & 0xFFFF, False), "sum16 BE": (lambda d: sum(d) & 0xFFFF, True),
    "0x10000-sum BE": (lambda d: -sum(d) & 0xFFFF, True), "0x10000-sum LE": (lambda d: -sum(d) & 0xFFFF, False),
    "CRC-16/MODBUS": (crc16_modbus, False), "CRC-16/MODBUS BE": (crc16_modbus, True),
    "CRC-16/ARC": (lambda d: crc16_modbus(d, 0), False),
    "CRC-16/CCITT-FALSE": (lambda d: crc16_ccitt(d, 0xFFFF), True),
    "CRC-16/CCITT-FALSE LE": (lambda d: crc16_ccitt(d, 0xFFFF), False),
    "CRC-16/XMODEM": (lambda d: crc16_ccitt(d, 0), True), "CRC-16/XMODEM LE": (lambda d: crc16_ccitt(d, 0), False),
}


def find_checksum(frames: list[bytes]) -> str | None:
    """A check byte / word that every one of these (same-length) frames satisfies: at the end, or
    just before one trailing end byte, over the bytes from 0-4 up to it. Needs frames that differ."""
    n = len(frames[0])
    for width, algos in ((2, CHECKS16), (1, CHECKS8)):
        need = 2 if width == 2 else 3  # 8-bit checks match by chance too easily on fewer
        for trail in (0, 1):
            pos = n - trail - width
            for start in range(0, min(5, pos - 1)):
                samples = list({d[start:pos + width] for d in frames})
                if len(samples) < need:
                    continue
                for name, algo in algos.items():
                    fn, be = algo if width == 2 else (algo, False)
                    ok = 0
                    for s in samples:
                        want = s[-1] if width == 1 else int.from_bytes(s[-2:], "big" if be else "little")
                        ok += fn(s[:-width]) == want
                    if ok >= max(need, 0.9 * len(samples)):
                        return f"{name} of bytes {start}..{pos - 1} at byte {pos}"
    return None


# ── known protocols ─────────────────────────────────────────────────────────
MB_FCS = (1, 2, 3, 4, 5, 6, 15, 16)


def mb_len(b: bytes, i: int, n: int) -> int:
    """Length of a CRC-valid Modbus RTU frame starting at b[i], else 0."""
    a, f = b[i], b[i + 1]
    if a > 247:
        return 0
    if f in (1, 2, 3, 4):
        cands = (8, 5 + b[i + 2])
    elif f in (5, 6):
        cands = (8,)
    elif f in (15, 16):
        cands = (8, 9 + b[i + 6]) if i + 6 < n else (8,)
    elif f & 0x80 and (f & 0x7F) in MB_FCS:
        cands = (5,)
    else:
        return 0
    for length in cands:
        if i + length <= n and crc16_modbus(b[i:i + length]) == 0:
            return length
    return 0


def modbus_split(b: bytes) -> list[tuple[int, int]]:
    """(start, end) of every Modbus RTU frame in b (a request and its answer often arrive as one lump)."""
    out, i = [], 0
    while i + 4 <= len(b):
        length = mb_len(b, i, len(b))
        if length:
            out.append((i, i + length))
            i += length
        else:
            i += 1
    return out


def mb_request(slave: int, fc: int, start: int, count: int) -> bytes:
    req = struct.pack(">BBHH", slave, fc, start, count)
    return req + struct.pack("<H", crc16_modbus(req))


class Modbus:
    """Names Modbus frames; a response gets its register numbers from the request before it."""

    def __init__(self):
        self.asked: dict[tuple[int, int], tuple[int, int]] = {}

    def name(self, f: bytes) -> tuple[str, str, int | None, int]:
        """-> kind, text, number of the register at byte `doff` (None: not registers), doff."""
        a, fc = f[0], f[1]
        if fc & 0x80:
            return f"MB{a}-{fc:02X}-exc", f"Modbus {a}: exception {f[2]} to FC{fc & 0x7F}", None, 0
        if fc in (5, 6):
            reg, val = struct.unpack_from(">HH", f, 2)
            return f"MB{a}-{fc:02X}-{reg:04X}", f"Modbus {a}: write 0x{reg:04X} = {val}", reg if fc == 6 else None, 4
        start, count = struct.unpack_from(">HH", f, 2)
        if fc in (15, 16):
            if len(f) == 8:
                return f"MB{a}-{fc:02X}-{start:04X}x{count}-ok", f"Modbus {a}: wrote {count} at 0x{start:04X}", None, 0
            regs = struct.unpack_from(f">{f[6] // 2}H", f, 7) if fc == 16 else ()
            return (f"MB{a}-{fc:02X}-{start:04X}x{count}", f"Modbus {a}: write at 0x{start:04X}: "
                    + " ".join(map(str, regs[:16])), start if fc == 16 else None, 7)
        asked = self.asked.get((a, fc))
        if len(f) == 8 and not (fc in (1, 2) and f[2] == 3 and asked):  # bit reads can answer in 8 bytes
            self.asked[(a, fc)] = (start, count)
            return f"MB{a}-{fc:02X}-{start:04X}x{count}-req", f"Modbus {a}: read {count} at 0x{start:04X} (FC{fc})", None, 0
        n = f[2]
        if fc in (1, 2):
            return f"MB{a}-{fc:02X}-" + (f"{asked[0]:04X}" if asked else "unk"), f"Modbus {a}: bits " + f[3:3 + n].hex(" "), None, 3
        regs = struct.unpack_from(f">{n // 2}H", f, 3)
        reg0 = asked[0] if asked and asked[1] == n // 2 else None
        kind = f"MB{a}-{fc:02X}-" + (f"{reg0:04X}x{n // 2}" if reg0 is not None else f"unk-x{n // 2}")
        at = f"0x{reg0:04X}: " if reg0 is not None else ""
        return kind, f"Modbus {a}: {at}" + " ".join(map(str, regs[:16])) + (" ..." if len(regs) > 16 else ""), reg0, 3


def jbd(f: bytes) -> str | None:
    """JBD / Xiaoxiang BMS: DD <cmd> <status> <len> <data> <0x10000-sum, BE> 77."""
    if len(f) < 7 or f[0] != 0xDD or f[-1] != 0x77 or len(f) != f[3] + 7:
        return None
    if -sum(f[2:-3]) & 0xFFFF != f[-3] << 8 | f[-2]:
        return None
    if f[1] == 0xA5:
        return f"JBD BMS request 0x{f[2]:02X}"
    d = f[4:-3]
    if f[1] == 0x03 and len(d) >= 23:
        v, i, rem, _, cyc = struct.unpack_from(">HhHHH", d, 0)
        return f"JBD BMS: {v / 100:.2f} V  {i / 100:+.2f} A  SOC {d[19]} %  {rem / 100:.2f} Ah left  {d[21]} cells  {cyc} cycles"
    if f[1] == 0x04 and len(d) >= 2:
        return "JBD BMS cells: " + " ".join(f"{c / 1000:.3f}" for c in struct.unpack_from(f">{len(d) // 2}H", d)) + " V"
    return f"JBD BMS reply 0x{f[1]:02X}"


def daly(f: bytes) -> str | None:
    """Daly BMS: A5 <addr> <cmd> 08 <8 bytes> <sum8>."""
    if len(f) != 13 or f[0] != 0xA5 or f[3] != 0x08 or sum(f[:12]) & 0xFF != f[12]:
        return None
    if f[1] in (0x40, 0x80):
        return f"Daly BMS request 0x{f[2]:02X}"
    if f[2] == 0x90:
        v, _, i, soc = struct.unpack_from(">HHHH", f, 4)
        return f"Daly BMS: {v / 10:.1f} V  {(i - 30000) / 10:+.1f} A  SOC {soc / 10:.1f} %"
    return f"Daly BMS reply 0x{f[2]:02X}"


BMS_QUERIES = (("JBD basic info", bytes.fromhex("DDA50300FFFD77")),
               ("JBD cell voltages", bytes.fromhex("DDA50400FFFC77")),
               ("Daly 0x90 (host 0x40)", bytes.fromhex("A5409008") + bytes(8) + b"\x7D"),
               ("Daly 0x90 (host 0x80)", bytes.fromhex("A5809008") + bytes(8) + b"\xBD"))


# ── frames ──────────────────────────────────────────────────────────────────
@dataclass
class Frame:
    t: float
    data: bytes
    errs: int = 0               # bytes that arrived with a framing / parity error
    tx: bool = False            # sent by probe
    kind: str = ""
    text: str | None = None     # decoded, when it is a known protocol
    reg0: int | None = None     # Modbus: the register number at byte `doff`
    doff: int = 0
    mark: str | None = None     # the speed level marked when it arrived
    since: float = 0.0          # seconds since that level was marked


class Framer:
    """Bytes with arrival times in, frames out. A frame ends after `gap` s of silence; a lump that
    is mostly Modbus RTU is cut into its frames; with `sync`, a new frame starts at every sync."""

    def __init__(self, gap: float, sync: bytes | None = None, proto: str = "auto"):
        self.gap, self.sync, self.proto = gap, sync, proto
        self.buf, self.errs = bytearray(), set()
        self.t_first = self.t_last = 0.0

    def feed(self, t: float, data: bytes, errs=(), tx: bool = False) -> list[Frame]:
        if tx:
            return self.flush() + [Frame(t, bytes(data), len(errs), tx=True)]
        out = self.poll(t)
        if not self.buf:
            self.t_first = t
        self.errs.update(len(self.buf) + e for e in errs)
        self.buf += data
        self.t_last = t
        return out

    def poll(self, now: float) -> list[Frame]:
        return self.flush() if self.buf and now - self.t_last > self.gap else []

    def flush(self) -> list[Frame]:
        if not self.buf:
            return []
        b, errs, t = bytes(self.buf), self.errs, self.t_first
        self.buf, self.errs = bytearray(), set()
        return [Frame(t, b[s:e], sum(s <= i < e for i in errs)) for s, e in self.split(b)]

    def split(self, b: bytes) -> list[tuple[int, int]]:
        if self.proto != "raw":
            mb = modbus_split(b)
            if mb and (self.proto == "modbus" or sum(e - s for s, e in mb) >= 0.8 * len(b)):
                cuts = sorted({0, len(b), *(x for se in mb for x in se)})
                return list(zip(cuts, cuts[1:]))
        if self.sync:
            at, i = [0], b.find(self.sync, 1)
            while i > 0:
                at.append(i)
                i = b.find(self.sync, i + 1)
            return list(zip(at, at[1:] + [len(b)]))
        return [(0, len(b))]


class Kinds:
    """Frames of unknown protocols sorted into kinds: the length and the first `k` bytes. A byte of
    that prefix that takes more than 6 values is data, not a type code, and leaves the key."""

    def __init__(self, k: int = 3):
        self.k, self.vals, self.data_at, self.gen = k, {}, set(), 0

    def key(self, d: bytes, learn: bool = True) -> str:
        n, j = len(d), min(self.k, len(d))
        while j > 0:
            p = (n, bytes(d[:j - 1]))
            if p in self.data_at:
                j -= 1
                continue
            if learn:
                seen = self.vals.setdefault(p, set())
                seen.add(d[j - 1])
                if len(seen) > 6:
                    self.data_at.add(p)
                    self.gen += 1
                    j -= 1
                    continue
            break
        return f"L{n}-{d[:j].hex().upper()}" if j else f"L{n}"


class Namer:
    def __init__(self, k: int = 3):
        self.kinds, self.mb = Kinds(k), Modbus()

    def __call__(self, fr: Frame, learn: bool = True) -> Frame:
        d = fr.data
        if len(d) >= 4 and mb_len(d, 0, len(d)) == len(d):
            fr.kind, fr.text, fr.reg0, fr.doff = self.mb.name(d)
        else:
            fr.kind, fr.text = self.kinds.key(d, learn), jbd(d) or daly(d)
        return fr


class Row:
    """The latest frame of one kind, and when each of its bytes last changed."""

    def __init__(self, fr: Frame):
        self.fr, self.n, self.t0 = fr, 1, fr.t
        self.when = [-1e9] * len(fr.data)
        self.moved = [False] * len(fr.data)

    def update(self, fr: Frame) -> None:
        old, d = self.fr.data, fr.data
        if len(d) != len(old):
            self.when = (self.when + [fr.t] * len(d))[:len(d)]
            self.moved = (self.moved + [True] * len(d))[:len(d)]
        for i, b in enumerate(d):
            if i >= len(old) or old[i] != b:
                self.when[i], self.moved[i] = fr.t, True
        self.fr, self.n = fr, self.n + 1

    def hz(self) -> float:
        dt = self.fr.t - self.t0
        return (self.n - 1) / dt if dt > 0 else 0.0

    def changing(self) -> str:
        """The bytes (or Modbus registers) that ever changed, e.g. '6-7 12'."""
        fr = self.fr
        if fr.reg0 is not None:
            return " ".join(f"r0x{fr.reg0 + (i - fr.doff) // 2:04X}" for i in range(fr.doff, len(fr.data) - 2, 2)
                            if self.moved[i] or self.moved[i + 1])
        out, i = [], 0
        while i < len(self.moved):
            if self.moved[i]:
                j = i
                while j + 1 < len(self.moved) and self.moved[j + 1]:
                    j += 1
                out.append(f"{i}" if i == j else f"{i}-{j}")
                i = j
            i += 1
        return " ".join(out)


# ── log ─────────────────────────────────────────────────────────────────────
class Log:
    def __init__(self, path: str, **head):
        self.f = open(path, "w", buffering=1)
        head["started"] = datetime.now().isoformat(timespec="seconds")
        self.f.write("# RE.py log " + " ".join(f"{k}={v}" for k, v in head.items()) + "\n")

    def chunk(self, t: float, data: bytes, errs=(), tx: bool = False) -> None:
        es = set(errs)
        self.f.write(f"{t:.6f} {'tx' if tx else 'rx'} " + " ".join(f"{b:02x}" + "!" * (i in es) for i, b in enumerate(data)) + "\n")

    def note(self, t: float, what: str, value: str) -> None:
        self.f.write(f"{t:.6f} {what} {value}\n")

    def close(self) -> None:
        self.f.close()


def read_log(path: str) -> tuple[dict, list]:
    head, entries = {}, []
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                head.update(tok.split("=", 1) for tok in line[1:].split() if "=" in tok)
                continue
            parts = line.split()
            if len(parts) < 2:
                continue
            t, what = float(parts[0]), parts[1]
            if what in ("rx", "tx"):
                data, errs = bytearray(), []
                for tok in parts[2:]:
                    if tok.endswith("!"):
                        errs.append(len(data))
                    data.append(int(tok.rstrip("!"), 16))
                entries.append((t, what, bytes(data), errs))
            elif what in ("mark", "event"):
                entries.append((t, what, parts[2] if len(parts) > 2 else "", None))
    return head, entries


# ── keyboard: speed levels ──────────────────────────────────────────────────
class Marker:
    """Keys 0-9 set the speed level you are driving at; r flips the digits that follow to reverse
    (negative levels): r 2 = reverse at level 2. r alone changes nothing yet."""

    def __init__(self):
        self.level: int | None = None
        self.reverse = False
        self.events = 0

    @property
    def label(self) -> str | None:
        return None if self.level is None else f"{self.level:+d}" if self.level else "0"

    def key(self, ch: str) -> tuple[str, str] | None:
        """-> what to write to the log, if anything."""
        if ch.isdigit():
            self.level = -int(ch) if self.reverse else int(ch)
            return "mark", self.label
        if ch in "rR":
            self.reverse = not self.reverse
            return None
        if ch == " ":
            self.events += 1
            return "event", str(self.events)
        return None

    def show(self) -> str:
        lv = "none yet" if self.level is None else self.label
        return f"level {lv}{'  (r: next digits are reverse)' if self.reverse else ''}"


class Keys:
    """Single key presses from the terminal, no Enter needed."""

    def __init__(self):
        self.fd = sys.stdin.fileno() if sys.stdin.isatty() else None
        if self.fd is not None:
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def read(self) -> str:
        return os.read(self.fd, 64).decode(errors="ignore") if self.fd is not None else ""

    def close(self) -> None:
        if self.fd is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


# ── views ───────────────────────────────────────────────────────────────────
class Paint:
    def __init__(self, on: bool):
        self.on = on

    def __call__(self, s: str, code: str) -> str:
        return f"\x1b[{code}m{s}\x1b[0m" if self.on else s

    def cell(self, s: str, recent: bool, moved: bool) -> str:
        if not self.on:
            return ("*" if recent else " ") + s
        return self(s, "1;33") if recent else self(s, "36") if moved else self(s, "2")


class Table:
    """One row per message kind, redrawn in place: bytes that changed in the last second in
    yellow, bytes that ever changed in cyan, constant bytes dim. Modbus answers as registers."""
    LEFT = 38  # where the bytes start

    def __init__(self, board: dict[str, Row], paint: Paint):
        self.board, self.paint, self.t_draw = board, paint, -1.0
        sys.stdout.write("\x1b[?25l\x1b[2J")

    def draw(self, now: float, head: list[str], force: bool = False) -> None:
        if not force and now - self.t_draw < 0.1:
            return
        self.t_draw = now
        w, h = shutil.get_terminal_size((110, 30))
        per = max(8, (w - self.LEFT) // 3)
        ruler = ("".join(f"{i:<3d}" for i in range(per)) if any(r.fr.reg0 is None for r in self.board.values())
                 else "[first register]  then each register, decimal")
        lines = head + [self.paint(f"{'kind':<22} {'frames':>7} {'Hz':>6} " + ruler, "4")]
        for kind in sorted(self.board):
            lines += self.row(self.board[kind], now, w, per)
        if len(lines) > h - 1:
            lines = lines[:h - 2] + [self.paint(f"... more kinds below: make the terminal taller", "2")]
        sys.stdout.write("\x1b[H" + "".join(ln + "\x1b[K\n" for ln in lines) + "\x1b[J")
        sys.stdout.flush()

    def row(self, r: Row, now: float, w: int, per: int) -> list[str]:
        fr, p = r.fr, self.paint
        hz = r.hz()
        cells: list[str] = []
        if fr.reg0 is not None:  # Modbus registers, in decimal
            cells.append(p(f"[{fr.reg0:04X}]", "2"))
            for i in range(fr.doff, len(fr.data) - 2, 2):
                v = fr.data[i] << 8 | fr.data[i + 1]
                cells.append(p.cell(f"{v:5d}", now - max(r.when[i:i + 2]) < 1.0, r.moved[i] or r.moved[i + 1]))
            per = max(4, (w - self.LEFT) // 6)
        else:
            cells = [p.cell(f"{b:02X}", now - r.when[i] < 1.0, r.moved[i]) for i, b in enumerate(fr.data)]
        age = now - fr.t
        stale = p(f"  {age:.0f} s ago", "2") if hz and age > max(3.0, 3 / hz) else ""
        out = [f"{fr.kind[:22]:<22} {r.n:>7} {hz:>6.1f} " + " ".join(cells[:per]) + stale]
        out += [" " * self.LEFT + " ".join(cells[i:i + per]) for i in range(per, len(cells), per)]
        if fr.text and fr.reg0 is None and not fr.kind.startswith("MB"):
            out.append(" " * self.LEFT + p(fr.text, "32"))
        return out

    def close(self) -> None:
        sys.stdout.write("\x1b[?25h")
        sys.stdout.flush()


class Scroll:
    """One line per frame; bytes that differ from the last frame of the same kind are marked."""

    def __init__(self, paint: Paint, changes_only: bool):
        self.paint, self.changes_only, self.prev = paint, changes_only, {}

    def add(self, fr: Frame) -> None:
        p = self.prev.get(fr.kind)
        if self.changes_only and p is not None and p.data == fr.data:
            return
        self.prev[fr.kind] = fr
        cells = " ".join(self.paint.cell(f"{b:02X}", p is not None and (i >= len(p.data) or p.data[i] != b), False)
                         if self.paint.on else (("*" if p is not None and (i >= len(p.data) or p.data[i] != b) else "")
                                                + f"{b:02X}") for i, b in enumerate(fr.data))
        err = self.paint(f" ({fr.errs} bad)", "31") if fr.errs else ""
        text = self.paint(f"   {fr.text}", "32") if fr.text else ""
        print(f"{fr.t:9.3f} {fr.mark or '':>3} {'TX ' if fr.tx else ''}{fr.kind:<20} {cells}{err}{text}", flush=True)


def summary(board: dict[str, Row]) -> None:
    print(f"\n{'kind':<22} {'frames':>7} {'Hz':>6} {'len':>4}  changing bytes (Modbus: registers)")
    for kind in sorted(board):
        r = board[kind]
        print(f"{kind:<22} {r.n:>7} {r.hz():>6.1f} {len(r.fr.data):>4}  {r.changing() or '-'}"
              + (f"   [{r.fr.text}]" if r.fr.text and not kind.startswith("MB") else ""))


# ── scan ────────────────────────────────────────────────────────────────────
# What too high a rate makes of the line: one long low bit read as a run of 0s, then 1s. Real data
# has 00 and FF too, so only more than half of these counts against a rate.
STRETCH = frozenset((0x00, 0x80, 0xC0, 0xE0, 0xF0, 0xF8, 0xFC, 0xFE, 0xFF))


def listen(port: Port, seconds: float) -> list[tuple[float, bytes, list[int]]]:
    chunks, t0 = [], time.monotonic()
    while (now := time.monotonic()) - t0 < seconds:
        if select.select([port.fd], [], [], 0.01)[0]:
            data, errs = port.read()
            if data:
                chunks.append((now - t0, data, errs))
    return chunks


@dataclass
class Score:
    baud: int
    fmt: str
    nbytes: int = 0
    rate: float = 0.0
    err: float = 0.0          # fraction of bytes with a framing / parity error
    frames: int = 0
    lengths: str = ""
    evidence: float = 0.0     # fraction of bytes inside frames whose checksum checks out
    why: str = ""
    value: float = -1.0


def score(chunks, baud: int, fmt: str, seconds: float) -> Score:
    s = Score(baud, fmt)
    s.nbytes = sum(len(d) for _, d, _ in chunks)
    if not s.nbytes:
        s.why = "silent"
        return s
    s.rate = s.nbytes / seconds
    s.err = sum(len(e) for _, _, e in chunks) / s.nbytes
    framer = Framer(default_gap(baud, fmt), proto="raw")
    frames = [f for t, d, e in chunks for f in framer.feed(t, d, e)] + framer.flush()
    s.frames = len(frames)
    lens = Counter(len(f.data) for f in frames)
    s.lengths = " ".join(f"{n}x{c}" for n, c in lens.most_common(3))
    allb = b"".join(d for _, d, _ in chunks)
    found = []
    mb = sum(e - st for f in frames for st, e in modbus_split(f.data)) / s.nbytes
    found.append((mb, f"Modbus RTU, CRC good on {mb:.0%} of the bytes"))
    bms = sum(len(f.data) for f in frames if jbd(f.data) or daly(f.data)) / s.nbytes
    found.append((bms, "JBD / Daly BMS frames"))
    by_len = defaultdict(list)
    for f in frames:
        by_len[len(f.data)].append(f.data)
    covered, desc = 0, ""
    for n, ds in sorted(by_len.items(), key=lambda kv: -len(kv[1]) * kv[0]):
        if n >= 4:
            hit = find_checksum(list(dict.fromkeys(ds))[:60])
            if hit:
                covered += n * len(ds)
                desc = desc or f"{n}-byte frames end in a {hit}"
    found.append((covered / s.nbytes, desc))
    s.evidence, s.why = max(found)
    ascii_ = sum(32 <= b < 127 or b in (9, 10, 13) for b in allb) / s.nbytes
    if s.evidence < 0.5 and ascii_ > 0.9:
        s.evidence, s.why = ascii_ * 0.8, f"text: {allb[:40]!r}"
    elif s.evidence < 0.5:
        s.why = f"{s.err:.0%} bytes with errors" if s.err > 0.05 else ""
    stretched = sum(b in STRETCH for b in allb) / s.nbytes
    top3 = sum(c for _, c in lens.most_common(3)) / len(frames)
    short = sum(len(f.data) <= 2 for f in frames) / len(frames)  # too low a rate folds a frame into a byte
    s.value = 3 * s.evidence + 0.5 * top3 - 2 * s.err - 2 * max(0.0, stretched - 0.5) - short
    return s


def cmd_scan(a) -> int:
    path = find_port(a.port)
    port = Port(path)
    bauds = [int(x) for x in a.bauds.split(",")] if a.bauds else list(SCAN_BAUDS)
    print(f"{path}: listening {a.dwell:g} s at each of {len(bauds)} rates, {a.format}. Ctrl-C stops.\n")
    print(f"{'baud':>8} {'bytes/s':>8} {'errors':>7} {'frames':>7}  {'lengths (len x count)':<22} what it looks like")
    results = []
    try:
        for baud in bauds:
            got = port.configure(baud, a.format)
            if got is None:
                print(f"{baud:>8}  the adapter refuses this rate")
                continue
            note = f" (adapter runs {got})" if abs(got - baud) > 0.02 * baud else ""
            s = score(listen(port, a.dwell), baud, a.format, a.dwell)
            results.append(s)
            print(f"{baud:>8} {s.rate:>8.0f} {s.err:>7.0%} {s.frames:>7}  {s.lengths:<22} {s.why}{note}", flush=True)
    except KeyboardInterrupt:
        print()
    heard = [s for s in results if s.nbytes]
    if not heard:
        print("\nNothing at any rate. Either the bus only talks when asked (try: python3 RE.py probe),")
        print("or the wiring: A, B and GND on the right terminals, the UGV on.")
        return 1
    reports_errors = any(s.err for s in heard)
    best = max(heard, key=lambda s: s.value)
    print()
    if best.evidence < 0.5:
        guesses = sorted(heard, key=lambda s: -s.value)[:3]
        print("No rate gave frames with a checksum or a protocol I know. Best guesses by structure: "
              + ", ".join(str(s.baud) for s in guesses) + ".")
        print("Sniff each: at the right one, frames of a kind keep the same length and the same first bytes,"
              "\nand only a few bytes move. If every rate looks random: swap A and B.")
        print(f"  python3 RE.py sniff -b {best.baud} --view scroll")
        return 0
    print(f"best: {best.baud} baud, {best.why}")
    fmt = a.format
    if reports_errors and best.err > 0.02:
        print(f"{best.err:.0%} of the bytes come with errors at {a.format}: trying the other parities")
        tries = []
        for f in ("8E1", "8O1", "8N2", "8N1"):
            if f != a.format and port.configure(best.baud, f) is not None:
                s = score(listen(port, a.dwell), best.baud, f, a.dwell)
                print(f"  {f}: {s.err:.0%} errors")
                tries.append(s)
        good = min(tries + [best], key=lambda s: s.err)
        fmt = good.fmt
        print(f"framing: {fmt}")
    elif not reports_errors:
        print("(this adapter's driver reports no framing / parity errors, so parity cannot be told from here;"
              "\n 8N1 still reads 8E1 / 8O1 traffic correctly for sniffing. It matters for probe.)")
    print(f"\nnext:  python3 RE.py sniff -b {best.baud}" + (f" -f {fmt}" if fmt != "8N1" else "") + " --log idle.log")
    return 0


# ── sniff ───────────────────────────────────────────────────────────────────
def cmd_sniff(a) -> int:
    if not a.baud:
        sys.exit("which baud? find it with: python3 RE.py scan, then sniff -b <baud>")
    path = find_port(a.port)
    port = Port(path)
    if port.configure(a.baud, a.format) is None:
        sys.exit(f"{path}: the adapter refuses {a.baud} baud")
    gap = a.gap / 1000 if a.gap else default_gap(a.baud, a.format)
    framer = Framer(gap, bytes.fromhex(a.sync) if a.sync else None, a.proto)
    namer, board, marker, keys = Namer(a.key), {}, Marker(), Keys()
    paint = Paint(not a.no_color and sys.stdout.isatty())
    table_view = a.view == "table" or (a.view is None and sys.stdout.isatty())
    view = Table(board, paint) if table_view else Scroll(paint, a.changes)
    log = Log(a.log, port=path, baud=a.baud, format=a.format, gap_ms=f"{gap * 1000:g}") if a.log else None
    if not table_view:
        print(f"{path}: {a.baud} {a.format}, a frame ends after {gap * 1000:.1f} ms of silence."
              f" Keys: 0-9 level, r reverse, space event, q quit.", flush=True)
    t0 = time.monotonic()
    total = errs = 0
    flash = ""
    try:
        while True:
            fds = [port.fd] + ([keys.fd] if keys.fd is not None else [])
            r = select.select(fds, [], [], 0.02)[0]
            now = time.monotonic() - t0
            frames = []
            if port.fd in r:
                data, e = port.read()
                if data:
                    if log:
                        log.chunk(now, data, e)
                    frames = framer.feed(now, data, e)
            frames += framer.poll(now)
            for fr in frames:
                namer(fr)
                fr.mark = marker.label
                total, errs = total + 1, errs + fr.errs
                if fr.kind in board:
                    board[fr.kind].update(fr)
                else:
                    board[fr.kind] = Row(fr)
                if not table_view:
                    view.add(fr)
            if keys.fd is not None and keys.fd in r:
                for ch in keys.read():
                    if ch in "qQ":
                        raise KeyboardInterrupt
                    got = marker.key(ch)
                    if got:
                        flash = f"{got[0]} {got[1]} at {now:.1f} s"
                        if log:
                            log.note(now, *got)
                        if not table_view:
                            print(f"{now:9.3f} ---- {marker.show()} ----" if got[0] == "mark" else f"{now:9.3f} ---- event {got[1]} ----", flush=True)
            if table_view:
                gen = namer.kinds.gen
                if gen != getattr(view, "gen", 0):  # a prefix byte turned out to be data: drop the rows keyed on it
                    view.gen = gen
                    for k in [k for k, row in board.items() if k.startswith("L") and namer.kinds.key(row.fr.data, False) != k]:
                        del board[k]
                head = [paint(f"{path}  {a.baud} {a.format}  gap {gap * 1000:.1f} ms  |  {total} frames, {len(board)} kinds,"
                              f" {errs} bytes with errors  |  {now:.0f} s" + (f"  |  log {a.log}" if log else ""), "1"),
                        f"{marker.show()}   keys: 0-9 level  r reverse  space event  q quit    {paint(flash, '33')}"]
                view.draw(now, head)
            if a.seconds and now >= a.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        keys.close()
        if table_view:
            view.close()
        if log:
            log.close()
    summary(board)
    if a.log:
        print(f"\nlog: {a.log}.  next:  python3 RE.py analyze {a.log} --volts <pack voltage>")
    return 0


# ── analyze ─────────────────────────────────────────────────────────────────
TYPES = {"u8": "B", "i8": "b", "u16le": "<H", "u16be": ">H", "i16le": "<h", "i16be": ">h",
         "u32le": "<I", "u32be": ">I", "i32le": "<i", "i32be": ">i", "f32le": "<f", "f32be": ">f"}
SCAN_TYPES = ("u8", "i8", "u16le", "u16be", "i16le", "i16be")


def load(path: str, a) -> tuple[dict, list[Frame], list[float]]:
    head, entries = read_log(path)
    baud, fmt = int(head.get("baud", 9600)), head.get("format", "8N1")
    gap = a.gap / 1000 if a.gap else float(head["gap_ms"]) / 1000 if "gap_ms" in head else default_gap(baud, fmt)
    framer = Framer(gap, bytes.fromhex(a.sync) if a.sync else None, a.proto)
    frames, marks, events = [], [], []
    for t, what, payload, errs in entries:
        if what in ("rx", "tx"):
            frames += framer.feed(t, payload, errs, tx=what == "tx")
        elif what == "mark":
            marks.append((t, payload))
        else:
            events.append(t)
    frames += framer.flush()
    namer = Namer(a.key)
    for fr in frames:  # first pass: learn which prefix bytes are data, so every frame gets its final kind
        if not (len(fr.data) >= 4 and mb_len(fr.data, 0, len(fr.data)) == len(fr.data)):
            namer.kinds.key(fr.data)
    mts = [t for t, _ in marks]
    for fr in frames:
        namer(fr, learn=False)
        i = bisect.bisect_right(mts, fr.t) - 1
        fr.mark = marks[i][1] if i >= 0 else None
        fr.since = fr.t - marks[i][0] if i >= 0 else 0.0
    return head, frames, events


def field_values(frs: list[Frame], off: int, typ: str) -> list[float]:
    st = struct.Struct(TYPES[typ])
    return [st.unpack_from(fr.data, off)[0] for fr in frs if len(fr.data) >= off + st.size]


def candidate_fields(frs: list[Frame], unsigned: bool = False):
    f0 = frs[0]
    if f0.reg0 is not None:  # Modbus registers are big-endian 16-bit
        for off in range(f0.doff, len(f0.data) - 2, 2):
            yield from ((off, t) for t in (("u16be",) if unsigned else ("u16be", "i16be")))
        return
    for off in range(len(f0.data)):
        for t in SCAN_TYPES:
            if not (unsigned and t[0] == "i") and off + struct.calcsize(TYPES[t]) <= len(f0.data):
                yield off, t


def field_id(frs: list[Frame], off: int, typ: str, scale: float = 1) -> str:
    f0 = frs[0]
    reg = f"  (register 0x{f0.reg0 + (off - f0.doff) // 2:04X})" if f0.reg0 is not None else ""
    return f"{f0.kind}:{off}:{typ}" + (f"*{scale:g}" if scale != 1 else "") + reg


def best_per_bytes(rows: list[tuple], top: int) -> list[tuple]:
    """Rows (score first, then kind, off, typ, ...) sorted best first; a field overlapping a better
    one of the same kind (the low byte of a 16-bit hit, say) is left out."""
    taken, out = defaultdict(set), []
    for row in rows:
        _, kind, off, typ = row[:4]
        span = set(range(off, off + struct.calcsize(TYPES[typ])))
        if span & taken[kind]:
            continue
        taken[kind] |= span
        out.append(row)
        if len(out) == top:
            break
    return out


def ranks(xs: list[float]) -> list[float]:
    order = sorted(range(len(xs)), key=xs.__getitem__)
    r, i = [0.0] * len(xs), 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and xs[order[j + 1]] == xs[order[i]]:
            j += 1
        for k in range(i, j + 1):
            r[order[k]] = (i + j) / 2
        i = j + 1
    return r


def pearson(x: list[float], y: list[float]) -> float:
    n = len(x)
    mx, my = sum(x) / n, sum(y) / n
    sxy = sum((a - mx) * (b - my) for a, b in zip(x, y))
    sxx = sum((a - mx) ** 2 for a in x)
    syy = sum((b - my) ** 2 for b in y)
    return sxy / (sxx * syy) ** 0.5 if sxx and syy else 0.0


def cmd_analyze(a) -> int:
    head, frames, events = load(a.log, a)
    rx = [f for f in frames if not f.tx]
    if not rx:
        sys.exit(f"{a.log}: no frames")
    groups: dict[str, list[Frame]] = defaultdict(list)
    for fr in rx:
        groups[fr.kind].append(fr)
    dur = rx[-1].t - rx[0].t
    print(f"{a.log}: {head.get('port', '?')} {head.get('baud', '?')} {head.get('format', '')}, {dur:.1f} s,"
          f" {len(rx)} frames, {sum(f.errs for f in rx)} bytes with errors, {len(events)} event marks")
    board = {}
    for fr in rx:
        if fr.kind in board:
            board[fr.kind].update(fr)
        else:
            board[fr.kind] = Row(fr)
    summary(board)
    usable = {k: v for k, v in groups.items() if len(v) >= 3 and not k.endswith(("-req", "-ok", "-exc"))}

    if a.volts:
        hits = []
        for kind, frs in usable.items():
            for off, typ in candidate_fields(frs, unsigned=True):
                vals = field_values(frs, off, typ)
                med = statistics.median(vals)
                for sc in (1, 0.1, 0.01, 0.001):
                    if med and abs(med * sc - a.volts) <= a.tol * a.volts:
                        hits.append((abs(med * sc - a.volts) / a.volts, kind, off, typ, sc, med * sc,
                                     (max(vals) - min(vals)) * sc, frs))
        hits.sort(key=lambda h: h[0])
        print(f"\nfields that read {a.volts:g} V within {a.tol:.0%} (best first):")
        for d, kind, off, typ, sc, v, spread, frs in best_per_bytes(hits, a.top):
            print(f"  {field_id(frs, off, typ, sc):<52} = {v:8.2f} V   (moves {spread:.2f} V in the log)")
        if not hits:
            print("  none. Is that the pack voltage (not one cell)? Try --tol 0.1, or a log with more message kinds.")
        else:
            print("  The real one moves with load and charge: plug the charger in, or drive, and watch it.")

    if a.soc is not None:
        hits = []
        for kind, frs in usable.items():
            for off, typ in candidate_fields(frs, unsigned=True):
                vals = field_values(frs, off, typ)
                med = statistics.median(vals)
                for sc in (1, 0.1):
                    if abs(med * sc - a.soc) <= 3:
                        hits.append((abs(med * sc - a.soc) + (max(vals) - min(vals)) * sc, kind, off, typ, sc, med * sc, frs))
        hits.sort(key=lambda h: h[0])
        print(f"\nfields that read {a.soc:g} % (+-3; several will match by chance, a u8 especially):")
        for _, kind, off, typ, sc, v, frs in best_per_bytes(hits, a.top):
            print(f"  {field_id(frs, off, typ, sc):<52} = {v:6.1f} %")

    levels = sorted({int(f.mark) for f in rx if f.mark is not None})
    if len(levels) >= 2:
        hits = []
        for kind, frs in usable.items():
            lab = [f for f in frs if f.mark is not None and f.since >= a.settle]  # not while speeding up
            if len(lab) < 10 or len({f.mark for f in lab}) < 2:
                continue
            sub = lab[::max(1, len(lab) // 3000)]
            lv = [int(f.mark) for f in sub]
            rl = ranks(lv)
            for off, typ in candidate_fields(frs):
                vals = field_values(sub, off, typ)
                if max(vals) == min(vals):
                    continue
                rho = pearson(ranks(vals), rl)
                if abs(rho) < 0.3:
                    continue
                per = defaultdict(list)
                for v, l in zip(vals, lv):
                    per[l].append(v)
                med = {l: statistics.median(vs) for l, vs in per.items()}
                top = max(abs(m) for m in med.values()) or 1
                still = 0 in med and abs(med[0]) <= 0.05 * top
                hits.append((abs(rho) + 0.05 * still, kind, off, typ, rho, med, still, frs))
        hits.sort(key=lambda h: -h[0])
        print(f"\nfields that follow your speed levels {levels} (Spearman rho: +-1 = moves with every step;"
              "\n z = reads ~0 standing still). A signed type that goes negative in reverse is the speed:")
        for _, kind, off, typ, rho, med, still, frs in best_per_bytes(hits, a.top):
            steps = "  ".join(f"{l:+d}: {med[l]:g}" if l else f"0: {med[l]:g}" for l in sorted(med))
            print(f"  {rho:+.2f} {'z' if still else ' '} {field_id(frs, off, typ):<46} {steps}")
        if not hits:
            print("  none follow them. Wheels really turning? Every level held a few seconds?")
    elif not (a.volts or a.soc is not None or a.field):
        print("\nNo speed levels in this log (keys 0-9 while sniffing). Next: --volts <V> for the battery,"
              "\nor sniff --log speed.log on stands, pressing 0 1 2 3 as you speed up.")

    if a.field:
        show_fields(a, groups, rx)
    return 0


def parse_field(spec: str) -> tuple[str, int, str, float]:
    try:
        body, _, sc = spec.partition("*")
        kind, off, typ = body.split(":")
        if typ not in TYPES:
            raise ValueError
        return kind, int(off), typ, float(sc) if sc else 1.0
    except ValueError:
        sys.exit(f"--field {spec!r}: want KIND:OFFSET:TYPE[*SCALE], e.g. L14-AA5501:6:i16le*0.1; types: {', '.join(TYPES)}")


def show_fields(a, groups: dict[str, list[Frame]], rx: list[Frame]) -> None:
    series = []
    for spec in a.field:
        kind, off, typ, sc = parse_field(spec)
        frs = [f for f in groups.get(kind, []) if len(f.data) >= off + struct.calcsize(TYPES[typ])]
        if not frs:
            print(f"\n{spec}: no frames of kind {kind} that long (kinds: {', '.join(sorted(groups))})")
            continue
        st = struct.Struct(TYPES[typ])
        series.append((spec, [(f.t, st.unpack_from(f.data, off)[0] * sc, f.mark) for f in frs]))
    for spec, pts in series:
        t0, t1 = pts[0][0], pts[-1][0]
        every = max(0.2, (t1 - t0) / 40)
        print(f"\n{spec}: {len(pts)} values, {min(p[1] for p in pts):g} .. {max(p[1] for p in pts):g}")
        print(f"  {'time s':>8} {'level':>5} {'min':>10} {'mean':>10} {'max':>10}")
        i = 0
        while i < len(pts):
            j, end = i, pts[i][0] + every
            while j < len(pts) and pts[j][0] < end:
                j += 1
            vs = [p[1] for p in pts[i:j]]
            print(f"  {pts[i][0]:8.1f} {pts[j - 1][2] or '':>5} {min(vs):10.4g} {sum(vs) / len(vs):10.4g} {max(vs):10.4g}")
            i = j
    if a.csv and series:
        with open(a.csv, "w") as f:
            f.write("t,field,value,level\n")
            for spec, pts in series:
                f.writelines(f"{t:.4f},{spec},{v:g},{m or ''}\n" for t, v, m in pts)
        print(f"\nwrote {a.csv}")
    if a.plot is not None and series:
        plot(a, series, rx)


def plot(a, series, rx: list[Frame]) -> None:
    try:
        import matplotlib
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) or a.plot:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("--plot needs matplotlib (pip install matplotlib); --csv writes the values instead")
        return
    marked = [(f.t, int(f.mark)) for f in rx if f.mark is not None]
    n = len(series) + bool(marked)
    fig, axes = plt.subplots(n, 1, sharex=True, figsize=(11, 2.6 * n), squeeze=False)
    for ax, (spec, pts) in zip(axes[:, 0], series):
        ax.plot([p[0] for p in pts], [p[1] for p in pts], ".-", ms=2, lw=0.8)
        ax.set_ylabel(spec.split(":", 1)[1], fontsize=8)
        ax.set_title(spec, fontsize=9, loc="left")
        ax.grid(alpha=0.3)
    if marked:
        ax = axes[-1, 0]
        ax.step([m[0] for m in marked], [m[1] for m in marked], where="post", color="tab:orange")
        ax.set_ylabel("level (keys)")
        ax.grid(alpha=0.3)
    axes[-1, 0].set_xlabel("s")
    fig.tight_layout()
    if a.plot or matplotlib.get_backend().lower() == "agg":
        out = a.plot or os.path.splitext(a.log)[0] + ".png"
        fig.savefig(out, dpi=110)
        print(f"plot: {out}")
    else:
        plt.show()


# ── probe ───────────────────────────────────────────────────────────────────
def transact(port: Port, req: bytes, timeout: float, log: Log | None = None, t0: float = 0.0) -> bytes:
    """Send req, return the answer: what arrives until the line goes quiet (or timeout)."""
    while select.select([port.fd], [], [], 0)[0] and port.read()[0]:
        pass  # stale bytes
    port.write(req)
    sent = time.monotonic()
    if log:
        log.chunk(sent - t0, req, tx=True)
    gap = default_gap(port.baud, port.fmt)
    buf, errs, t_first, t_last = bytearray(), [], 0.0, 0.0
    while True:
        now = time.monotonic()
        if (buf and now - t_last > gap) or (not buf and now - sent > timeout) or now - sent > timeout + 1:
            break
        if select.select([port.fd], [], [], 0.002)[0]:
            data, e = port.read()
            if data:
                t_first = t_first or now
                errs += [len(buf) + i for i in e]
                buf += data
                t_last = now
    if buf[:len(req)] == req:  # adapters that hear themselves
        del buf[:len(req)]
        errs = [i - len(req) for i in errs if i >= len(req)]
    if log and buf:
        log.chunk(t_first - t0, bytes(buf), errs)
    return bytes(buf)


def read_regs(port: Port, slave: int, fc: int, start: int, count: int, timeout: float,
              log: Log | None = None, t0: float = 0.0) -> list[int] | str | None:
    """Register values; 'exception N' if the device refused; None if nothing valid came back."""
    rsp = transact(port, mb_request(slave, fc, start, count), timeout, log, t0)
    for s, e in modbus_split(rsp):
        f = rsp[s:e]
        if f[0] != slave:
            continue
        if f[1] == fc | 0x80:
            return f"exception {f[2]}"
        if f[1] == fc and f[2] == 2 * count and e - s == 5 + 2 * count:
            return list(struct.unpack_from(f">{count}H", f, 3))
    return None


def cmd_probe(a) -> int:
    path = find_port(a.port)
    port = Port(path)
    bauds = [a.baud] if a.baud else list(PROBE_BAUDS)
    formats = [a.format] if a.format_given else ["8N1", "8E1"]
    port.configure(bauds[0], formats[0])
    print(f"{path}: listening {a.listen:g} s first: a bus that already talks is sniffed, not probed")
    heard = sum(len(d) for _, d, _ in listen(port, a.listen))
    if heard and not a.force:
        print(f"{heard} bytes in {a.listen:g} s: something on the bus is talking (a master polling, or a")
        print("device broadcasting). Sending now would collide with it. Find the rate with scan, then sniff.")
        print("(--force sends anyway.)")
        return 1
    if a.dump is not None:
        if not a.baud:
            sys.exit("--dump needs the rate: -b <baud> (and -f 8E1 if that is what discovery found)")
        port.configure(a.baud, a.format)
        return watch(port, a) if a.watch else dump(port, a)
    ids = parse_ids(a.ids)
    print(f"asking (read-only) Modbus IDs {a.ids} for register 0 (FC3), then JBD and Daly BMS,"
          f" at {', '.join(map(str, bauds))} baud, {' and '.join(formats)}. Ctrl-C stops.")
    found = []
    try:
        for baud in bauds:
            for fmt in formats:
                if port.configure(baud, fmt) is None:
                    continue
                print(f"  {baud:>6} {fmt}: ", end="", flush=True)
                junk, hits = 0, []
                for sid in ids:
                    got = read_regs(port, sid, 3, 0, 1, a.timeout)
                    if got is not None:
                        hits.append(f"Modbus ID {sid} ({got if isinstance(got, str) else f'reg 0 = {got[0]}'})")
                        found.append((baud, fmt, f"Modbus ID {sid}", f"probe -b {baud} -f {fmt} --dump {sid}"))
                for name, req in BMS_QUERIES:
                    rsp = transact(port, req, a.timeout)
                    text = jbd(rsp) or daly(rsp) or next((jbd(rsp[i:]) for i in range(len(rsp)) if rsp[i] == 0xDD and jbd(rsp[i:])), None)
                    if text:
                        hits.append(text)
                        found.append((baud, fmt, text, f"sniff -b {baud} -f {fmt}"))
                    elif rsp:
                        junk += len(rsp)
                print("; ".join(hits) if hits else (f"{junk} bytes back that make no sense" if junk else "nothing"), flush=True)
    except KeyboardInterrupt:
        print()
    if not found:
        print("\nNo answer. The bus may use a protocol of its own that only talks when its master asks:")
        print("sniff it while the UGV's own controller / display is connected and running.")
        return 1
    print("\nfound:")
    for baud, fmt, what, nxt in found:
        print(f"  {baud} {fmt}  {what}    next: python3 RE.py {nxt}")
    return 0


def parse_ids(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        lo, _, hi = part.partition("-")
        out += range(int(lo), int(hi or lo) + 1)
    return out


def plan_reads(port: Port, a) -> tuple[list[tuple[int, int]], dict[int, int | None]]:
    """Read start..start+count in blocks; a block the device refuses is read a register at a time."""
    plan, regs = [], {}
    for b0 in range(a.start, a.start + a.count, a.block):
        n = min(a.block, a.start + a.count - b0)
        got = read_regs(port, a.dump, a.fc, b0, n, a.timeout)
        if isinstance(got, list):
            plan.append((b0, n))
            regs.update(zip(range(b0, b0 + n), got))
            continue
        for r in range(b0, b0 + n):
            one = read_regs(port, a.dump, a.fc, r, 1, a.timeout)
            regs[r] = one[0] if isinstance(one, list) else None
            if isinstance(one, list):
                plan.append((r, 1))
    return plan, regs


def dump(port: Port, a) -> int:
    print(f"Modbus ID {a.dump}, FC{a.fc}, registers 0x{a.start:04X}..0x{a.start + a.count - 1:04X}:")
    _, regs = plan_reads(port, a)
    print(f"  {'reg':>6} {'dec':>6} {'u16':>6} {'i16':>6}  hex")
    for r, v in sorted(regs.items()):
        if v is None:
            print(f"  0x{r:04X} {r:6d}      -- (refused)")
            continue
        i16 = v - 65536 if v > 32767 else v
        volt = ""
        if a.volts:
            volt = next((f"   ~{v * sc:.2f} V?" for sc in (0.1, 0.01, 1, 0.001) if abs(v * sc - a.volts) <= a.tol * a.volts), "")
        print(f"  0x{r:04X} {r:6d} {v:6d} {i16:6d}  {v:04X}{volt}")
    print(f"\nwatch them change:  python3 RE.py probe -b {a.baud} -f {a.format} --dump {a.dump}"
          f" --start {a.start} --count {a.count} --watch --log regs.log")
    return 0


def watch(port: Port, a) -> int:
    print("reading the register map once ...")
    plan, _ = plan_reads(port, a)
    if not plan:
        sys.exit(f"Modbus ID {a.dump} answers none of these registers (FC{a.fc}); try --fc 4 or another --start")
    namer, board, marker, keys = Namer(), {}, Marker(), Keys()
    paint = Paint(not a.no_color and sys.stdout.isatty())
    view = Table(board, paint)
    log = Log(a.log, port=port.path, baud=a.baud, format=a.format, probe=f"id{a.dump}-fc{a.fc}") if a.log else None
    t0 = time.monotonic()
    cycles, flash = 0, ""
    try:
        while True:
            t_cycle = time.monotonic()
            for b0, n in plan:
                req = mb_request(a.dump, a.fc, b0, n)
                namer(Frame(time.monotonic() - t0, req, tx=True))
                rsp = transact(port, req, a.timeout, log, t0)
                for s, e in modbus_split(rsp):
                    fr = namer(Frame(time.monotonic() - t0, rsp[s:e]))
                    fr.mark = marker.label
                    if fr.kind in board:
                        board[fr.kind].update(fr)
                    else:
                        board[fr.kind] = Row(fr)
                if keys.fd is not None and select.select([keys.fd], [], [], 0)[0]:
                    for ch in keys.read():
                        if ch in "qQ":
                            raise KeyboardInterrupt
                        got = marker.key(ch)
                        if got:
                            now = time.monotonic() - t0
                            flash = f"{got[0]} {got[1]} at {now:.1f} s"
                            if log:
                                log.note(now, *got)
            cycles += 1
            now = time.monotonic() - t0
            head = [paint(f"{port.path}  {a.baud} {a.format}  Modbus ID {a.dump} FC{a.fc}  |  cycle {cycles},"
                          f" {time.monotonic() - t_cycle:.2f} s each" + (f"  |  log {a.log}" if log else ""), "1"),
                    f"{marker.show()}   keys: 0-9 level  r reverse  space event  q quit    {paint(flash, '33')}"]
            view.draw(now, head, force=True)
            if a.interval:
                time.sleep(max(0.0, a.interval - (time.monotonic() - t_cycle)))
    except KeyboardInterrupt:
        pass
    finally:
        keys.close()
        view.close()
        if log:
            log.close()
    summary(board)
    if a.log:
        print(f"\nlog: {a.log}.  next:  python3 RE.py analyze {a.log}")
    return 0


# ── live: the display bus, decoded ──────────────────────────────────────────
# Found 2026-12-07: the UGV's controller writes text fields to its display, 115200 8N1:
#   CF 10 50 00 <field> <ASCII text> ...   one field every 100 ms, 11 fields round-robin
#   CF 93 01 00 <id> <value> ...           two more (0x0B, 0x0C), meaning unknown
# plus a constant 20 Hz frame (shown as "other"). The tail of each frame (checksum?) is not
# known yet: the text ends at the first byte that is not printable.
DISPLAY_NAMES = {0x02: "speed", 0x07: "battery %", 0x04: "gear", 0x06: "mileage km", 0x01: "lock", 0x0F: "radar"}
TEXT_HEAD, FLAG_HEAD = bytes.fromhex("CF105000"), bytes.fromhex("CF930100")
NUMBER = re.compile(r"\s*(-?\d+(?:\.\d+)?)")


def uninvert(raw: bytes) -> bytes:
    """The bytes as sent, from what a receiver with A and B swapped made of them. It reads the
    driven line inverted but an undriven bus as idle (high), so it frames on the wrong edges:
    rebuild the bits it saw (characters back to back), flip them, and frame them again."""
    bits = []
    for b in raw:
        bits += [0, *((b >> i) & 1 for i in range(8)), 1]
    bits = [1 - x for x in bits] + [1] * 11
    out, n = bytearray(), len(bits)
    j = next((k for k, x in enumerate(bits) if x == 0), n)
    while j + 9 < n:
        out.append(sum(bits[j + 1 + k] << k for k in range(8)))
        j += 10  # stop bit sampled at j + 9; the next character starts at a falling edge after it
        while j < n and not (bits[j] == 0 and bits[j - 1] == 1):
            j += 1
    return bytes(out)


def display_items(burst: bytes, tries=(False, True)) -> tuple[list[tuple[str, str]], bool | None]:
    """-> [("text 07", "79"), ("flag 0B", "03"), ...] and whether the burst had to be un-inverted."""
    for inverted in tries:
        data = uninvert(burst) if inverted else burst
        items = []
        for head, kind in ((TEXT_HEAD, "text"), (FLAG_HEAD, "flag")):
            i = data.find(head)
            while 0 <= i and i + 4 < len(data):
                f, j = data[i + 4], i + 5
                if kind == "text":
                    while j < len(data) and 0x20 <= data[j] < 0x7F and j - i < 37:
                        j += 1
                    items.append((f"text {f:02X}", data[i + 5:j].decode()))
                elif j < len(data):
                    items.append((f"flag {f:02X}", f"{data[j]:02X}"))
                i = data.find(head, i + 4)
        if items:
            return items, inverted
    return [], None


class Live:
    """The latest value of every display field, and what it did over the run."""

    def __init__(self, invert: str, csv_path: str | None, say=None):
        self.tries = {"auto": (False, True), "yes": (True,), "no": (False,)}[invert]
        self.fields: dict[str, dict] = {}
        self.modes = Counter()
        self.other, self.other_t = None, 0.0
        self.first: dict[str, str] = {}
        self.speeds: list[float] = []
        self.recent: deque = deque()
        self.say = say
        self.csv_f = open(csv_path, "w", newline="", buffering=1) if csv_path else None
        self.csv = csv.writer(self.csv_f) if self.csv_f else None
        if self.csv:
            self.csv.writerow(("t", "field", "name", "value"))

    @staticmethod
    def name(key: str) -> str:
        code = int(key[5:], 16)
        return DISPLAY_NAMES.get(code, f"field 0x{code:02X}") if key[0] == "t" else f"flag 0x{code:02X}"

    @staticmethod
    def order(key: str) -> tuple:
        code, names = int(key[5:], 16), list(DISPLAY_NAMES)
        return (0, names.index(code)) if key[0] == "t" and code in names else (1 if key[0] == "t" else 2, code)

    @property
    def inverted(self) -> bool | None:
        return None if not self.modes else self.modes["inverted"] > self.modes["direct"]

    def burst(self, t: float, data: bytes) -> None:
        items, inv = display_items(data, self.tries)
        if not items:
            self.other = uninvert(data) if self.inverted else data
            self.other_t = t
            return
        self.modes["inverted" if inv else "direct"] += 1
        for key, val in items:
            f = self.fields.get(key)
            if f is None or f["value"] != val:
                if f is None:
                    f = self.fields[key] = {"n": 0}
                    self.first[key] = val
                f["value"], f["changed"] = val, t
                if self.say:
                    self.say(f"{t:9.2f}  {self.name(key):<12} {val}")
            f["seen"] = t
            f["n"] += 1
            self.recent.append(t)
            if key == "text 02" and (m := NUMBER.match(val)):
                self.speeds.append(float(m.group(1)))
            if self.csv:
                self.csv.writerow((f"{t:.3f}", key, self.name(key), val))

    def rate(self, now: float) -> float:
        while self.recent and now - self.recent[0] > 2:
            self.recent.popleft()
        return len(self.recent) / 2

    def lines(self, now: float, paint: Paint) -> list[str]:
        out = []
        for key in sorted(self.fields, key=self.order):
            f = self.fields[key]
            val = paint(f"{f['value']:<12}", "1;33" if now - f["changed"] < 1 else "1")
            extra = f"min {min(self.speeds):g}  max {max(self.speeds):g}" if key == "text 02" and self.speeds else ""
            age = now - f["seen"]
            stale = paint(f"  not updated for {age:.0f} s", "31") if age > 3 else ""
            out.append(f"  {self.name(key):<14} {val} {extra:<24}{stale}")
        if self.other is not None:
            out.append(paint(f"  {'other frame':<14} {self.other.hex(' ').upper()}", "2"))
        return out

    def summary(self, seconds: float) -> None:
        if self.csv_f:
            self.csv_f.close()
        how = {None: "", True: ", A/B swapped: decoded in software", False: ", wired straight"}[self.inverted]
        print(f"\n{sum(f['n'] for f in self.fields.values())} display fields in {seconds:.0f} s{how}")
        for key in sorted(self.fields, key=self.order):
            v0, v1 = self.first[key], self.fields[key]["value"]
            span = f"   (min {min(self.speeds):g}, max {max(self.speeds):g})" if key == "text 02" and self.speeds else ""
            print(f"  {self.name(key):<14} {v1}" + (f"   (was {v0} at the start)" if v0 != v1 else "") + span)
        if not self.fields:
            print("  none: is the UGV on? (python3 RE.py sniff -b 115200 shows the raw bus)")


def cmd_live(a) -> int:
    paint = Paint(not a.no_color and sys.stdout.isatty())
    if a.replay:
        head, entries = read_log(a.replay)
        baud, fmt = int(head.get("baud", a.baud)), head.get("format", a.format)
        framer, live = Framer(default_gap(baud, fmt), proto="raw"), Live(a.invert, a.csv, print)
        for t, what, payload, errs in entries:
            if what == "rx":
                for fr in framer.feed(t, payload, errs):
                    live.burst(fr.t, fr.data)
        for fr in framer.flush():
            live.burst(fr.t, fr.data)
        live.summary(entries[-1][0] if entries else 0)
        return 0
    path = find_port(a.port)
    port = Port(path)
    if port.configure(a.baud, a.format) is None:
        sys.exit(f"{path}: the adapter refuses {a.baud} baud")
    framer, keys = Framer(default_gap(a.baud, a.format), proto="raw"), Keys()
    tty_out = sys.stdout.isatty()
    live = Live(a.invert, a.csv, None if tty_out else lambda s: print(s, flush=True))
    log = Log(a.log, port=path, baud=a.baud, format=a.format, source="live") if a.log else None
    files = "  ".join(f"{k} {os.path.relpath(v)}" for k, v in (("log", a.log), ("csv", a.csv)) if v)
    if tty_out:
        sys.stdout.write("\x1b[?25l\x1b[2J")
    else:
        print(f"{path} {a.baud} {a.format}: printing each field when it changes. {files}", flush=True)
    t0 = time.monotonic()
    t_bytes, t_draw, events, flash = 0.0, -1.0, 0, ""
    try:
        while True:
            fds = [port.fd] + ([keys.fd] if keys.fd is not None else [])
            r = select.select(fds, [], [], 0.02)[0]
            now = time.monotonic() - t0
            frames = []
            if port.fd in r:
                data, e = port.read()
                if data:
                    t_bytes = now
                    if log:
                        log.chunk(now, data, e)
                    frames = framer.feed(now, data, e)
            for fr in frames + framer.poll(now):
                live.burst(fr.t, fr.data)
            if keys.fd is not None and keys.fd in r:
                for ch in keys.read():
                    if ch in "qQ":
                        raise KeyboardInterrupt
                    if ch == " ":
                        events += 1
                        flash = f"event {events} at {now:.1f} s"
                        if log:
                            log.note(now, "event", str(events))
            if tty_out and now - t_draw >= 0.1:
                t_draw = now
                how = {None: "waiting for display frames", True: "A/B swapped: decoded in software",
                       False: "wired straight"}[live.inverted]
                silent = now - t_bytes
                bus = paint(f"bus silent for {silent:.0f} s: UGV on? wires?", "1;31") if silent > 2 else f"{live.rate(now):.1f} fields/s"
                lines = [paint(f"UGV display bus  {path}  {a.baud} {a.format}  |  {how}  |  {now:.0f} s", "1"),
                         f"{bus}   {files}   space: event mark  q: quit   {paint(flash, '33')}", ""]
                lines += live.lines(now, paint)
                sys.stdout.write("\x1b[H" + "".join(ln + "\x1b[K\n" for ln in lines) + "\x1b[J")
                sys.stdout.flush()
            if a.seconds and now >= a.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        keys.close()
        if tty_out:
            sys.stdout.write("\x1b[?25h")
        if log:
            log.close()
    live.summary(time.monotonic() - t0)
    if files:
        print(files)
    return 0


# ── ports ───────────────────────────────────────────────────────────────────
def cmd_ports(_a) -> int:
    usb, acm = sorted(glob.glob("/dev/ttyUSB*")), sorted(glob.glob("/dev/ttyACM*"))
    byid = {os.path.realpath(p): p for p in glob.glob("/dev/serial/by-id/*")}
    for dev in usb + acm:
        i = usb_info(dev)
        what = "" if dev in usb else "   (USB-CDC: a Teensy / the V6X, not an RS485 adapter)"
        print(f"{dev:<14} {i['chip']:<8} {i['id']}  driver {i['driver']:<12} {i['maker']} {i['product']}{what}")
        if dev in byid:
            print(f"{'':14} {byid[dev]}")
    if not usb:
        print("no /dev/ttyUSB*: no adapter seen. Replug it, then:  sudo dmesg | tail -20   and   lsusb")
        print("A CH340 that appears in dmesg and is then 'disconnected': brltty took it")
        print("  (sudo systemctl mask brltty-udev.service && sudo pkill brltty).")
    return 0


# ── main ────────────────────────────────────────────────────────────────────
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__.split("\n", 2)[2],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p, baud=True):
        p.add_argument("-p", "--port", help="default: the only /dev/ttyUSB*")
        if baud:
            p.add_argument("-b", "--baud", type=int)
            p.add_argument("-f", "--format", default=None, choices=sorted(FORMATS), help="framing, default 8N1")
        p.add_argument("--no-color", action="store_true")

    def framing(p):
        p.add_argument("--gap", type=float, help="ms of silence that ends a frame (default 5 characters, >= 5 ms)")
        p.add_argument("--sync", help="hex bytes that start every frame, e.g. 55AA: cut there too")
        p.add_argument("--proto", default="auto", choices=("auto", "modbus", "raw"),
                       help="auto: a lump that is mostly Modbus RTU is cut into its frames")
        p.add_argument("--key", type=int, default=3, help="leading bytes that name a frame's kind (default 3)")

    sub.add_parser("ports", help="list serial adapters")

    p = sub.add_parser("scan", help="find the baud rate")
    common(p, baud=False)
    p.add_argument("-f", "--format", default="8N1", choices=sorted(FORMATS))
    p.add_argument("--bauds", help="comma-separated, default: 1200 .. 1000000")
    p.add_argument("--dwell", type=float, default=2.5, help="seconds at each rate (default 2.5)")

    p = sub.add_parser("sniff", help="watch the bus live, log it")
    common(p)
    framing(p)
    p.add_argument("--log", help="write everything here, for analyze")
    p.add_argument("--view", choices=("table", "scroll"), help="default: table in a terminal")
    p.add_argument("--changes", action="store_true", help="scroll: only frames that differ from the last of their kind")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0: until q / Ctrl-C)")

    p = sub.add_parser("analyze", help="find battery / speed fields in a log")
    p.add_argument("log")
    framing(p)
    p.add_argument("--volts", type=float, help="pack voltage you measured: find the fields that hold it")
    p.add_argument("--soc", type=float, help="state of charge in %% (from the BMS app / display)")
    p.add_argument("--tol", type=float, default=0.05, help="voltage match, fraction (default 0.05)")
    p.add_argument("--field", action="append", help="KIND:OFFSET:TYPE[*SCALE], repeatable: show over time")
    p.add_argument("--csv", help="with --field: write the values here")
    p.add_argument("--plot", nargs="?", const="", help="with --field: plot (to FILE.png if given)")
    p.add_argument("--settle", type=float, default=1.0,
                   help="seconds after each level key left out of the speed ranking (default 1)")
    p.add_argument("--top", type=int, default=12)

    p = sub.add_parser("probe", help="ask a silent bus (read-only Modbus / BMS queries)")
    common(p)
    p.add_argument("--ids", default="1-16", help="Modbus IDs to ask (default 1-16)")
    p.add_argument("--timeout", type=float, default=0.25, help="seconds to wait for an answer")
    p.add_argument("--listen", type=float, default=2.0, help="seconds to check the bus is quiet first")
    p.add_argument("--force", action="store_true", help="send even if the bus is talking")
    p.add_argument("--dump", type=int, metavar="ID", help="read this Modbus device's registers")
    p.add_argument("--fc", type=int, default=3, choices=(3, 4), help="3 holding / 4 input registers")
    p.add_argument("--start", type=lambda s: int(s, 0), default=0)
    p.add_argument("--count", type=lambda s: int(s, 0), default=64)
    p.add_argument("--block", type=int, default=16, help="registers per request")
    p.add_argument("--watch", action="store_true", help="with --dump: read again and again, live table")
    p.add_argument("--interval", type=float, default=0.0, help="--watch: seconds per cycle (0: as fast as it answers)")
    p.add_argument("--log", help="--watch: log for analyze (keys 0-9 mark levels here too)")
    p.add_argument("--volts", type=float, help="--dump: flag registers that read this voltage")
    p.add_argument("--tol", type=float, default=0.05)

    p = sub.add_parser("live", help="the UGV's speed, battery, gear, mileage, decoded live (115200 8N1)")
    common(p)
    p.add_argument("--invert", default="auto", choices=("auto", "yes", "no"),
                   help="A/B swapped? auto tries the bytes as they come, then inverted")
    p.add_argument("--log", help="the raw bus, for sniff / analyze / --replay")
    p.add_argument("--csv", help="every decoded field: t, field, name, value")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0: until q / Ctrl-C)")
    p.add_argument("--replay", metavar="LOG", help="decode this log instead of the bus")

    a = ap.parse_args()
    if a.cmd == "live":
        a.baud = a.baud or 115200
    if hasattr(a, "format") and a.cmd in ("sniff", "probe", "live"):
        a.format_given = a.format is not None
        a.format = a.format or "8N1"
    try:
        return {"ports": cmd_ports, "scan": cmd_scan, "sniff": cmd_sniff, "analyze": cmd_analyze, "probe": cmd_probe,
                "live": cmd_live}[a.cmd](a)
    except BrokenPipeError:  # piped into head / less and that quit
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        return 0


if __name__ == "__main__":
    sys.exit(main())
