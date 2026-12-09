"""The V6X's PX4 parameters this vehicle needs, checked and set on every connection: no QGroundControl.

    setup = Px4Setup(link, log=print)          # link: an FcuLink
    for msg in link.poll(0.02):
        setup.feed(msg)
    setup.tick()                               # every loop

What, and why (PX4 v1.14+ names). On this V6X, 8 Dec 2026, the first two were 0:
    SYS_HAS_GPS    1  there is a GPS. 0 tells PX4 the vehicle has none, and it ignores the receiver.
    EKF2_GPS_CTRL  7  EKF2 fuses the GPS position, height and velocity. 0 = none of them: no fused position,
                      no GNSS velocity (/ugv/fcu/velocity is NaN), no heading from driving.
    GPS_SAT_INFO   1  the receiver's per-satellite signal (GPS_STATUS), so "no fix yet" can be told
                      apart from "it hears no satellites at all" (antenna, interference).

Only what differs is written. A reboot follows (the V6X alone, ~10 s without IMU or GPS; the tracks do not
go through it) only when a parameter that needs one changed, the board is disarmed, and not twice in a run.
A parameter this firmware does not have is skipped and said once.
"""

from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional

from pymavlink import mavutil

mavlink = mavutil.mavlink


@dataclass(frozen=True)
class Want:
    name: str
    value: float
    reboot: bool                 # takes effect only after a reboot
    why: str
    integer: bool = True


WANTED: List[Want] = [
    Want("SYS_HAS_GPS", 1, True, "there is a GPS (0: PX4 ignores the receiver)"),
    Want("EKF2_GPS_CTRL", 7, False, "EKF2 fuses GPS position, height and velocity (0: none)"),
    Want("GPS_SAT_INFO", 1, True, "per-satellite signal, to tell 'no fix yet' from 'no signal'"),
]

READ_TRIES, SET_TRIES, RETRY_S = 5, 4, 1.0


def encode(value: float, integer: bool) -> tuple:
    """PX4 sends and takes integers byte-for-byte in PARAM_VALUE's float (MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE)."""
    if integer:
        return struct.unpack("<f", struct.pack("<i", int(value)))[0], mavlink.MAV_PARAM_TYPE_INT32
    return float(value), mavlink.MAV_PARAM_TYPE_REAL32


def decode(param_value: float, param_type: int) -> float:
    if param_type == mavlink.MAV_PARAM_TYPE_REAL32:
        return param_value
    return struct.unpack("<i", struct.pack("<f", param_value))[0]


class Px4Setup:
    def __init__(self, link, log: Callable[[str], None] = print, wanted: Optional[List[Want]] = None,
                 enabled: bool = True, clock: Callable[[], float] = time.monotonic) -> None:
        self.link, self._log, self.enabled, self.clock = link, log, enabled, clock
        self.wanted = {w.name: w for w in (WANTED if wanted is None else wanted)}
        self.state = "waiting"           # waiting -> reading -> setting -> done
        self.values: Dict[str, Optional[float]] = {}
        self.changed: List[str] = []
        self.missing: List[str] = []
        self.rebooted = False
        self.summary = "not checked yet"
        self._conn_id = None
        self._tries: Dict[str, int] = {}
        self._next = 0.0
        self._said_missing: set = set()

    # ── the loop ────────────────────────────────────────────────────────────
    def tick(self) -> None:
        if not self.enabled:
            return
        link = self.link
        # A new connection (first start, a replugged cable, the board's own reboot): check again.
        if link.conn is not None and id(link.conn) != self._conn_id and link.target_system:
            self._conn_id = id(link.conn)
            if "PX4" not in (link.autopilot or "PX4"):
                self.state, self.summary = "done", f"not PX4 ({link.autopilot}): parameters left alone"
                return
            self.state, self.values, self._tries, self._next = "reading", {}, {}, 0.0
            self.changed, self.missing = [], []
        now = self.clock()
        if self.state not in ("reading", "setting") or now < self._next:
            return
        self._next = now + RETRY_S
        if self.state == "reading":
            todo = [n for n in self.wanted if n not in self.values]
            for name in todo:
                if self._tries.get(name, 0) >= READ_TRIES:
                    self.values[name] = None                  # not on this firmware
                    continue
                self._tries[name] = self._tries.get(name, 0) + 1
                self._send(lambda mav, n=name: mav.param_request_read_send(
                    link.target_system, link.target_component, n.encode(), -1))
            if all(n in self.values for n in self.wanted):
                self._start_setting()
        if self.state == "setting":
            todo = [w for w in self.wanted.values() if self.values.get(w.name) is not None
                    and self.values[w.name] != w.value]
            for w in todo:
                if self._tries.get(w.name, 0) >= SET_TRIES:
                    self.values[w.name] = None
                    self._log(f"V6X: {w.name} would not take {w.value:g}: left as it is")
                    continue
                self._tries[w.name] = self._tries.get(w.name, 0) + 1
                value, ptype = encode(w.value, w.integer)
                self._send(lambda mav, w=w, value=value, ptype=ptype: mav.param_set_send(
                    link.target_system, link.target_component, w.name.encode(), value, ptype))
            if not todo:
                self._finish()

    def feed(self, msg) -> None:
        if not self.enabled or msg.get_type() != "PARAM_VALUE":
            return
        name = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else msg.param_id
        if name not in self.wanted or self.state not in ("reading", "setting"):
            return
        value = decode(msg.param_value, msg.param_type)
        if self.state == "setting" and name in self.values and self.values[name] != value \
                and value == self.wanted[name].value:
            self.changed.append(name)
        self.values[name] = value

    # ── steps ───────────────────────────────────────────────────────────────
    def _start_setting(self) -> None:
        self.missing = [n for n, v in self.values.items() if v is None]
        for n in self.missing:
            if n not in self._said_missing:
                self._said_missing.add(n)
                self._log(f"V6X: no parameter {n} on this firmware: skipped")
        wrong = [w for w in self.wanted.values() if self.values.get(w.name) is not None
                 and self.values[w.name] != w.value]
        for w in wrong:
            self._log(f"V6X: {w.name} is {self.values[w.name]:g}, setting {w.value:g}: {w.why}")
        self.state, self._tries, self._next = "setting", {}, 0.0

    def _finish(self) -> None:
        self.state = "done"
        ok = [n for n, v in self.values.items() if v is not None and v == self.wanted[n].value]
        if not self.changed:
            self.summary = f"parameters as needed ({', '.join(ok) or 'none checked'})"
            self._log(f"V6X: {self.summary}")
            return
        self.summary = "set " + ", ".join(f"{n}={self.wanted[n].value:g}" for n in self.changed)
        self._log(f"V6X: {self.summary} (PX4 keeps them)")
        need = [n for n in self.changed if self.wanted[n].reboot]
        if not need:
            return
        if self.link.armed:
            self._log(f"V6X: {', '.join(need)} take effect after a reboot; it is ARMED, so not now")
        elif self.rebooted:
            self._log(f"V6X: {', '.join(need)} still changed after a reboot: not rebooting again")
        else:
            self.rebooted = True
            self.summary += "; rebooted"
            self._log(f"V6X: rebooting it so {', '.join(need)} take effect (~10 s without IMU / GPS)")
            self._send(lambda mav: mav.command_long_send(
                self.link.target_system, self.link.target_component,
                mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0))

    def _send(self, fn) -> None:
        self.link.send(fn)
