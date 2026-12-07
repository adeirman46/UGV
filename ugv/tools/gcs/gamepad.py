"""USB joystick / RC transmitter (e.g. RadioMaster TX16S) through the Linux joystick API.

Android sees the TX16S as a gamepad with named axes. On Linux the same HID axes come
out of /dev/input/jsN, and the JSIOCGAXMAP ioctl says which ABS_* code each axis is,
so the Android axis -> RC channel mapping can be reproduced exactly. The device is
re-detected every 2 s, so it can be plugged in after the app starts.
"""
from __future__ import annotations

import array
import errno
import fcntl
import glob
import os
import re
import struct

from PySide6.QtCore import QObject, QSocketNotifier, QTimer, Signal

# linux/input-event-codes.h
ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05
ABS_THROTTLE, ABS_RUDDER, ABS_WHEEL, ABS_GAS, ABS_BRAKE = 0x06, 0x07, 0x08, 0x09, 0x0A
ABS_HAT0X, ABS_HAT0Y = 0x10, 0x11

BTN_A, BTN_B, BTN_C, BTN_X, BTN_Y, BTN_Z = 0x130, 0x131, 0x132, 0x133, 0x134, 0x135
BTN_TL, BTN_TR, BTN_TL2, BTN_TR2 = 0x136, 0x137, 0x138, 0x139
BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT = 0x220, 0x221, 0x222, 0x223


def _ioc_read(nr: int, size: int) -> int:
    return (2 << 30) | (size << 16) | (ord("j") << 8) | nr


JSIOCGAXES = _ioc_read(0x11, 1)
JSIOCGBUTTONS = _ioc_read(0x12, 1)
JSIOCGNAME_128 = _ioc_read(0x13, 128)
JSIOCGAXMAP = _ioc_read(0x32, 0x40)          # __u8[ABS_CNT]
JSIOCGBTNMAP = _ioc_read(0x34, 0x200 * 2)    # __u16[KEY_MAX - BTN_MISC + 1]

JS_EVENT = struct.Struct("=IhBB")            # time, value, type, number
JS_EVENT_BUTTON, JS_EVENT_AXIS, JS_EVENT_INIT = 0x01, 0x02, 0x80

PREFERRED_NAMES = ("radiomaster", "tx16s", "edgetx", "opentx")


def _natural_key(path: str):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", path)]


class LinuxJoystick(QObject):
    connected = Signal(str, str)        # path, device name
    disconnected = Signal(str)          # path
    axes_changed = Signal(dict)         # {ABS code: -1.0..1.0} for every axis, after each batch of moves
    button_changed = Signal(int, bool)  # BTN code, pressed

    def __init__(self, device: str | None = None, parent=None):
        super().__init__(parent)
        self._wanted = device
        self._fd: int | None = None
        self._path = ""
        self._notifier: QSocketNotifier | None = None
        self._axis_codes: list[int] = []
        self._button_codes: list[int] = []
        self._axes: dict[int, float] = {}
        self._warned: set[str] = set()
        self._scan = QTimer(self)
        self._scan.setInterval(2000)
        self._scan.timeout.connect(self._try_open)

    def start(self) -> None:
        self._try_open()
        self._scan.start()

    def stop(self) -> None:
        self._scan.stop()
        self._close(emit=False)

    # ---------- device discovery ----------

    def _try_open(self) -> None:
        if self._fd is not None:
            return
        paths = [self._wanted] if self._wanted else sorted(glob.glob("/dev/input/js*"), key=_natural_key)
        opened = []
        for path in paths:
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError as e:
                if path not in self._warned and e.errno in (errno.EACCES, errno.EPERM):
                    print(f"[gamepad] no permission to read {path} "
                          "(add yourself to the 'input' group, then log out and back in)", flush=True)
                    self._warned.add(path)
                continue
            opened.append((fd, path, self._name(fd)))
        if not opened:
            return
        preferred = [o for o in opened if any(n in o[2].lower() for n in PREFERRED_NAMES)]
        chosen = (preferred or opened)[0]
        for fd, _path, _name in opened:
            if fd != chosen[0]:
                os.close(fd)
        self._open(*chosen)

    @staticmethod
    def _name(fd: int) -> str:
        buf = array.array("B", bytes(128))
        try:
            fcntl.ioctl(fd, JSIOCGNAME_128, buf, True)
        except OSError:
            return "Unknown joystick"
        return bytes(buf).split(b"\0", 1)[0].decode(errors="replace")

    def _open(self, fd: int, path: str, name: str) -> None:
        try:
            count = array.array("B", [0])
            fcntl.ioctl(fd, JSIOCGAXES, count, True)
            n_axes = count[0]
            fcntl.ioctl(fd, JSIOCGBUTTONS, count, True)
            n_buttons = count[0]
            axmap = array.array("B", bytes(0x40))
            fcntl.ioctl(fd, JSIOCGAXMAP, axmap, True)
            btnmap = array.array("H", bytes(0x400))
            fcntl.ioctl(fd, JSIOCGBTNMAP, btnmap, True)
        except OSError as e:
            print(f"[gamepad] cannot query {path}: {e}", flush=True)
            os.close(fd)
            return
        self._axis_codes = list(axmap[:n_axes])
        self._button_codes = list(btnmap[:n_buttons])
        self._axes = {code: 0.0 for code in self._axis_codes}
        self._fd, self._path = fd, path
        self._notifier = QSocketNotifier(fd, QSocketNotifier.Type.Read, self)
        self._notifier.activated.connect(self._read)
        print(f"[gamepad] {path}: {name} ({n_axes} axes, {n_buttons} buttons)", flush=True)
        self.connected.emit(path, name)

    def _close(self, emit: bool = True) -> None:
        if self._fd is None:
            return
        if self._notifier is not None:
            self._notifier.setEnabled(False)
            self._notifier.deleteLater()
            self._notifier = None
        try:
            os.close(self._fd)
        except OSError:
            pass
        self._fd = None
        print(f"[gamepad] {self._path} disconnected", flush=True)
        if emit:
            self.disconnected.emit(self._path)

    # ---------- events ----------

    def _read(self, *_args) -> None:
        moved = False
        while self._fd is not None:
            try:
                data = os.read(self._fd, JS_EVENT.size * 64)
            except BlockingIOError:
                break
            except OSError:          # unplugged (ENODEV)
                self._close()
                return
            if not data:
                self._close()
                return
            for offset in range(0, len(data) - len(data) % JS_EVENT.size, JS_EVENT.size):
                _time, value, etype, number = JS_EVENT.unpack_from(data, offset)
                is_init = bool(etype & JS_EVENT_INIT)
                etype &= ~JS_EVENT_INIT
                if etype == JS_EVENT_AXIS and number < len(self._axis_codes):
                    self._axes[self._axis_codes[number]] = max(-1.0, min(1.0, value / 32767.0))
                    moved = moved or not is_init
                elif etype == JS_EVENT_BUTTON and number < len(self._button_codes) and not is_init:
                    self.button_changed.emit(self._button_codes[number], value != 0)
        if moved:
            self.axes_changed.emit(dict(self._axes))
