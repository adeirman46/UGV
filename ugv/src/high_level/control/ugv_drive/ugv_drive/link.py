"""One USB serial connection to the drive Teensy (RE_UGV_UART/combined firmware). No ROS.

    link = TeensyLink("auto")          # /dev/serial/by-id/*UGV-DRIVE*
    link.start()
    link.send("H 1")
    link.status, link.status_age()     # the last "ST ..." line, parsed

Reopens the port when the cable is pulled or the Teensy is re-flashed, and puts
the firmware back into machine-readable status (P 2) every time it does.
"""

from __future__ import annotations

import glob
import threading
import time
from collections import deque
from typing import Callable, Deque, Optional

from ugv_drive.protocol import TeensyStatus, parse_status

PORT_GLOB = "/dev/serial/by-id/*UGV-DRIVE*"


def find_port(port: str) -> Optional[str]:
    if port and port != "auto":
        return port
    found = sorted(glob.glob(PORT_GLOB))
    return found[0] if found else None


def unnamed_teensy_hint() -> str:
    """'' or why the drive Teensy is not found although a Teensy is on USB: one with the default name
    (Teensyduino_USB_Serial) runs a build without usb_names.c (2026-12-10: auto_teensy.cpp flashed alone)."""
    others = sorted(glob.glob("/dev/serial/by-id/*Teensyduino_USB_Serial*"))
    if not others:
        return ""
    return (f"a Teensy with the default USB name is on {others[0]}: flash combined/usb_names.c together with the "
            "firmware (both in RE_UGV_UART/src/), so it is UGV-DRIVE")


class TeensyLink:
    def __init__(self, port: str = "auto", on_line: Optional[Callable[[str], None]] = None,
                 log: Optional[Callable[[str], None]] = None, on_connect: Optional[Callable[[], None]] = None):
        self.port_arg = port
        self.port: Optional[str] = None
        self.on_line = on_line
        self.on_connect = on_connect
        self.log = log or (lambda s: None)
        self.status: Optional[TeensyStatus] = None
        self.status_t = 0.0
        self.banner = ""
        self.hint = ""             # why no drive Teensy, when a Teensy is there under another name
        self.replies: Deque[str] = deque(maxlen=50)
        self._ser = None
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

    # ── lifetime ────────────────────────────────────────────────────────────

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="teensy_link", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self._close()

    @property
    def connected(self) -> bool:
        return self._ser is not None

    def status_age(self) -> float:
        return time.monotonic() - self.status_t if self.status_t else float("inf")

    # ── io ──────────────────────────────────────────────────────────────────

    def send(self, line: str) -> bool:
        with self._lock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write((line.strip() + "\n").encode())
                return True
            except Exception as exc:  # noqa: BLE001 — any serial error means: reopen
                self.log(f"write failed on {self.port}: {exc}")
                self._close_locked()
                return False

    def _open(self) -> bool:
        import serial  # pyserial; imported here so the pure modules stay importable without it
        port = find_port(self.port_arg)
        if port is None:
            return False
        try:
            ser = serial.Serial(port, 115200, timeout=0.05)
        except Exception as exc:  # noqa: BLE001
            self.log(f"cannot open {port}: {exc}")
            return False
        with self._lock:
            self._ser, self.port = ser, port
        self.log(f"Teensy on {port}")
        self.send("P 2")
        self.send("?")
        if self.on_connect:
            self.on_connect()
        return True

    def _close_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001
                pass
        self._ser = None

    def _close(self) -> None:
        with self._lock:
            self._close_locked()

    def _loop(self) -> None:
        buf = b""
        next_try = 0.0
        while self._running:
            if self._ser is None:
                if time.monotonic() >= next_try:
                    if not self._open():
                        next_try = time.monotonic() + 1.0
                        hint = unnamed_teensy_hint() if self.port_arg in ("", "auto") else ""
                        if hint and hint != self.hint:
                            self.log(f"no UGV-DRIVE Teensy; {hint}")
                        self.hint = hint
                time.sleep(0.05)
                continue
            try:
                chunk = self._ser.read(512)
            except Exception as exc:  # noqa: BLE001
                self.log(f"read failed on {self.port}: {exc}")
                self._close()
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                st = parse_status(line)
                if st is not None:
                    self.status, self.status_t = st, time.monotonic()
                    continue
                if line.startswith("UGV-AUTONOMOUS"):
                    self.banner = line
                self.replies.append(line)
                if self.on_line:
                    self.on_line(line)
            if len(buf) > 4096:
                buf = b""
