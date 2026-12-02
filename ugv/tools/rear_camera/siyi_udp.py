#!/usr/bin/env python3
"""Tilt the SIYI A2 mini over Ethernet with SIYI's gimbal SDK (UDP 37260). No Teensy.

    python3 ugv/tools/rear_camera/siyi_udp.py --info          firmware, hardware id, attitude
    python3 ugv/tools/rear_camera/siyi_udp.py --tilt 50 3     pitch speed +50 for 3 s, then stop
    python3 ugv/tools/rear_camera/siyi_udp.py --center
    python3 ugv/tools/rear_camera/siyi_udp.py --reset-gimbal  restart only the gimbal (watch its start-up)

The same frames as github.com/mzahana/siyi_sdk (checked byte for byte against
its siyi_message.py): 0x07 gimbal speed (int8 yaw, int8 pitch, -100..100, send
0,0 to stop), 0x08 centre, 0x01 firmware, 0x02 hardware id, 0x0D attitude.
The A2 mini has no yaw: only pitch moves.

On this camera (camera fw 0.1.5, gimbal 0.2.1) the attitude reply stays at
yaw 0.2 / pitch 0.0 / roll 1.3 whatever the head does: judge tilt by eye.
--reset-gimbal (0x80, gimbal only) gets no reply but does restart the gimbal:
its motor calibration then moves the head by itself. If the head then goes
limp, that calibration failed ("foc_cal") and nothing can tilt it.
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time

DEFAULT_HOST = "192.168.144.25"
PORT = 37260


def crc16(data: bytes) -> int:
    """CRC-16/XMODEM (poly 0x1021, init 0): SIYI's, and the SDK's crc16_python."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def frame(cmd: int, payload: bytes = b"", seq: int = 0) -> bytes:
    head = b"\x55\x66\x01" + struct.pack("<HH", len(payload), seq) + bytes([cmd]) + payload
    return head + struct.pack("<H", crc16(head))


# SIYI's own sample frames: if these fail, nothing here can be trusted.
assert frame(0x01).hex() == "556601000000000164c4"
assert frame(0x0D).hex() == "556601000000000de805"


def parse(pkt: bytes) -> tuple[int, bytes] | None:
    if len(pkt) < 10 or pkt[:2] != b"\x55\x66":
        return None
    n = struct.unpack("<H", pkt[3:5])[0]
    return pkt[7], pkt[8:8 + n]


class SiyiUdp:
    """Fire-and-forget gimbal commands; replies are drained, never waited for,
    so a GUI loop calling this never blocks on a lossy link."""

    def __init__(self, host: str = DEFAULT_HOST) -> None:
        self.addr = (host, PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.error = ""

    def _send(self, cmd: int, payload: bytes = b"") -> bool:
        try:
            self.sock.sendto(frame(cmd, payload), self.addr)
            self._drain()
            self.error = ""
            return True
        except OSError as e:           # no route / network down: report, do not crash
            self.error = str(e)
            return False

    def _drain(self) -> None:
        try:
            while True:
                self.sock.recvfrom(512)
        except (BlockingIOError, OSError):
            pass

    def speed(self, pitch: int, yaw: int = 0) -> bool:
        """-100..100. Keeps turning until speed(0) (send it again while held)."""
        clamp = lambda v: max(-100, min(100, int(v)))
        return self._send(0x07, struct.pack("<bb", clamp(yaw), clamp(pitch)))

    def center(self) -> bool:
        return self._send(0x08, b"\x01")

    def ask(self, cmd: int, timeout: float = 1.0) -> bytes | None:
        """Blocking request/reply, for the command line only."""
        self._drain()
        self._send(cmd)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                r = parse(self.sock.recvfrom(512)[0])
            except (BlockingIOError, OSError):
                time.sleep(0.02)
                continue
            if r and r[0] == cmd:
                return r[1]
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=DEFAULT_HOST)
    do = ap.add_mutually_exclusive_group(required=True)
    do.add_argument("--info", action="store_true")
    do.add_argument("--tilt", nargs=2, type=float, metavar=("SPEED", "SECONDS"), help="pitch speed -100..100 for N s")
    do.add_argument("--center", action="store_true")
    do.add_argument("--reset-gimbal", action="store_true", help="restart the gimbal board only (0x80 0 1)")
    args = ap.parse_args()
    g = SiyiUdp(args.host)
    if args.info:
        fw, hw, att = g.ask(0x01), g.ask(0x02), g.ask(0x0D)
        v = lambda x: f"{(x >> 16) & 0xFF}.{(x >> 8) & 0xFF}.{x & 0xFF}"
        print(f"firmware: camera {v(struct.unpack('<I', fw[:4])[0])}  gimbal {v(struct.unpack('<I', fw[4:8])[0])}"
              if fw and len(fw) >= 8 else "firmware: no reply")
        model = {"6B": "ZR10", "73": "A8 mini", "75": "A2 mini", "78": "ZR30", "7A": "ZT30"}
        print(f"hardware: {hw.decode(errors='replace').strip(chr(0))} ({model.get(hw[:2].decode(errors='replace'), '?')})"
              if hw else "hardware: no reply")
        if att and len(att) >= 6:
            y, p, r = (x / 10 for x in struct.unpack("<hhh", att[:6]))
            print(f"attitude: yaw {y:+.1f} pitch {p:+.1f} roll {r:+.1f}")
        else:
            print("attitude: no reply")
        return 0 if fw else 1
    if args.center:
        return 0 if g.center() else 1
    if args.reset_gimbal:
        ok = g._send(0x80, bytes([0, 1]))
        print("gimbal restart sent: watch the head for ~10 s (its calibration moves it), then push it gently")
        return 0 if ok else 1
    speed, secs = args.tilt
    end = time.monotonic() + secs
    while time.monotonic() < end:
        g.speed(int(speed))
        time.sleep(0.1)
    for _ in range(3):
        g.speed(0)
        time.sleep(0.05)
    return 0


if __name__ == "__main__":
    sys.exit(main())
