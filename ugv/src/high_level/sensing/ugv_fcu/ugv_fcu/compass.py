"""Which magnetometer PX4 takes its heading from, and making that the GPS module's (the CUAV NEO 3's).

2026-12-14: PX4 said 157 deg with the vehicle pointing 108 deg down a road (the operator's own compass, the OSM
road 98-108 deg), and turning the NEO 3 by hand did not move PX4's heading at all: PX4 was using the V6X's
INTERNAL magnetometer, low in a steel vehicle beside the motors and the drive cables, not the NEO 3's up on its
mast. PX4 marks an internal magnetometer with CAL_MAGn_ROT = -1 (it follows the board's rotation); an external
one has its own rotation (>= 0). With prefer_external, every internal one gets CAL_MAGn_PRIO 0 (not used) and the
external one 100, and the V6X reboots once so the estimator starts on it (never while armed).

quick_cal(yaw): PX4's fixed-heading calibration (MAV_CMD_FIXED_MAG_CAL_YAW): the vehicle points at a KNOWN true
heading, PX4 takes its GPS position, the world magnetic model there, and sets each magnetometer's offsets so it
reads that heading. For a vehicle too big to turn through every orientation (QGC's usual calibration).
on_cal(state, text) says how it went (fcu_node: /ugv/fcu/mag_cal, for the console and the mission's check,
2026-12-17): "refused" (no V6X, armed, the V6X said no), "sent", "accepted", then the V6X's own word: "done" or
"failed" (e.g. "GPS required for mag quick cal").
"""

from __future__ import annotations

import time
from typing import Callable, Dict, List, Optional

from ugv_fcu.px4_setup import decode, encode

N_MAGS = 4
MAV_CMD_FIXED_MAG_CAL_YAW = 42006
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
MAV_RESULT = {1: "temporarily rejected (armed or busy)", 2: "denied", 3: "not supported", 4: "failed",
              5: "in progress", 6: "cancelled"}
CAL_ANSWER_S = 30.0          # the V6X's words count as the calibration's answer this long after it was sent
BUS = {1: "I2C", 2: "SPI", 3: "CAN", 4: "SIM", 5: "serial", 6: "MAVLink"}
NAMES = [f"CAL_MAG{i}_{k}" for i in range(N_MAGS) for k in ("ID", "PRIO", "ROT")] + ["EKF2_MAG_TYPE"]


def device(dev_id: int) -> str:
    """PX4's device ID -> "I2C bus 1 0x0e" (bus type 3 bits, bus 5 bits, address 8 bits, device type 8 bits)."""
    dev_id = int(dev_id)
    return f"{BUS.get(dev_id & 0x7, '?')} bus {(dev_id >> 3) & 0x1F} 0x{(dev_id >> 8) & 0xFF:02x}"


def mags(values: Dict[str, Optional[float]]) -> List[dict]:
    """The magnetometers PX4 knows (ID != 0): index, device, priority, internal or external."""
    out = []
    for i in range(N_MAGS):
        dev_id = values.get(f"CAL_MAG{i}_ID")
        if not dev_id:
            continue
        rot = values.get(f"CAL_MAG{i}_ROT")
        out.append({"i": i, "id": int(dev_id), "device": device(dev_id),
                    "prio": None if values.get(f"CAL_MAG{i}_PRIO") is None else int(values[f"CAL_MAG{i}_PRIO"]),
                    "external": rot is not None and int(rot) >= 0, "rot": None if rot is None else int(rot)})
    return out


def describe(values: Dict[str, Optional[float]]) -> str:
    ms = mags(values)
    if not ms:
        return "no magnetometer known to PX4"
    used = [m for m in ms if (m["prio"] or 0) > 0]
    top = max(used, key=lambda m: m["prio"]) if used else None
    parts = [f"#{m['i']} {'external' if m['external'] else 'internal'} ({m['device']}) prio {m['prio']}" for m in ms]
    return "; ".join(parts) + (f" -> heading from #{top['i']} ({'external' if top['external'] else 'internal'})"
                               if top else " -> none enabled")


def plan(values: Dict[str, Optional[float]]) -> Dict[str, int]:
    """Parameter changes so only the external magnetometer(s) are used: {} when no internal one is in use (the
    V6X's own was already off on 2026-12-08: CAL_MAG0 internal prio 0, the NEO 3 over CAN prio 75) or when there
    is no external one to use instead."""
    ms = mags(values)
    ext = [m for m in ms if m["external"]]
    if not ext or not any(not m["external"] and (m["prio"] or 0) > 0 for m in ms):
        return {}
    out = {f"CAL_MAG{m['i']}_PRIO": 0 for m in ms if not m["external"] and (m["prio"] or 0) > 0}
    out.update({f"CAL_MAG{m['i']}_PRIO": 75 for m in ext if not m["prio"]})
    return out


class Compasses:
    def __init__(self, link, log: Callable[[str], None] = print, prefer_external: bool = True,
                 clock: Callable[[], float] = time.monotonic,
                 on_cal: Optional[Callable[[str, str], None]] = None) -> None:
        self.link, self._log, self.prefer_external, self.clock = link, log, prefer_external, clock
        self._on_cal = on_cal or (lambda state, text: None)
        self._cal_t = -1e9           # when the last fixed-heading calibration went out
        self.values: Dict[str, Optional[float]] = {}
        self.state = "waiting"           # waiting -> reading -> (setting) -> done
        self.summary = "not read yet"
        self._conn_id = None
        self._next = 0.0
        self._tries = 0
        self._changes: Dict[str, int] = {}
        self._rebooted = False

    def tick(self) -> None:
        link = self.link
        if link.conn is not None and id(link.conn) != self._conn_id and link.target_system:
            self._conn_id, self.values, self.state, self._tries, self._next = id(link.conn), {}, "reading", 0, 0.0
        now = self.clock()
        if self.state not in ("reading", "setting") or now < self._next:
            return
        self._next = now + 2.0
        self._tries += 1
        if self.state == "reading":
            todo = [n for n in NAMES if n not in self.values]
            if self._tries > 5:                     # what did not come is not on this firmware
                for n in todo:
                    self.values[n] = None
                todo = []
            for n in todo:
                self.link.send(lambda mav, n=n: mav.param_request_read_send(
                    link.target_system, link.target_component, n.encode(), -1))
            if not todo:
                self._read_done()
        elif self.state == "setting":
            todo = {n: v for n, v in self._changes.items() if self.values.get(n) != v}
            if not todo or self._tries > 8:
                self._set_done(todo)
                return
            for n, v in todo.items():
                value, ptype = encode(v, True)
                self.link.send(lambda mav, n=n, value=value, ptype=ptype: mav.param_set_send(
                    link.target_system, link.target_component, n.encode(), value, ptype))

    def feed(self, msg) -> None:
        t = msg.get_type()
        if t == "PARAM_VALUE":
            name = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else msg.param_id
            if name in NAMES:
                self.values[name] = decode(msg.param_value, msg.param_type)
        elif t == "COMMAND_ACK" and msg.command == MAV_CMD_FIXED_MAG_CAL_YAW:
            ok = msg.result == 0
            self._log(f"compass calibration (fixed heading): {'ACCEPTED' if ok else f'refused, result {msg.result}'}")
            if ok:
                self._on_cal("accepted", "the V6X calibrates the compass")
            else:
                self._on_cal("refused", f"the V6X refused it: {MAV_RESULT.get(msg.result, f'result {msg.result}')}")
        elif t == "STATUSTEXT":
            text = msg.text.rstrip("\x00") if isinstance(msg.text, str) else str(msg.text)
            low = text.lower()
            if any(k in low for k in ("mag", "compass", "calibrat", "heading", "yaw", "interference")):
                self._log(f"V6X says: {text}")
                if self.clock() - self._cal_t < CAL_ANSWER_S and ("mag" in low or "calibrat" in low):
                    if any(k in low for k in ("fail", "required", "not valid", "reject", "denied")):
                        self._on_cal("failed", text)
                    elif any(k in low for k in ("done", "finished", "complete")):
                        self._on_cal("done", text)

    def _read_done(self) -> None:
        self.summary = describe(self.values)
        self._log(f"compasses: {self.summary}")
        ms = mags(self.values)
        if ms and not any(m["external"] for m in ms):
            self._log("compasses: PX4 has NO external magnetometer: the NEO 3's compass is not connected to the V6X "
                      "(its I2C wires on GPS1, or for the CAN version UAVCAN_ENABLE). The heading comes from the "
                      "V6X's own, inside the vehicle")
        self._changes = plan(self.values) if self.prefer_external else {}
        if self._changes:
            if self.link.armed:
                self._log("compasses: would use the NEO 3's only, but the V6X is ARMED: not now")
                self.state = "done"
                return
            self._log(f"compasses: using the external (NEO 3) only: {self._changes}")
            self.state, self._tries, self._next = "setting", 0, 0.0
        else:
            self.state = "done"

    def _set_done(self, failed: Dict[str, int]) -> None:
        self.state = "done"
        if failed:
            self._log(f"compasses: would not take {failed}")
            return
        self.summary = describe(self.values) + " (changed)"
        if not self._rebooted and not self.link.armed:
            self._rebooted = True
            self._log("compasses: rebooting the V6X so the estimator starts on the NEO 3's compass (~10 s)")
            self.link.send(lambda mav: mav.command_long_send(
                self.link.target_system, self.link.target_component,
                MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0))

    def quick_cal(self, true_heading_deg: float) -> bool:
        """PX4's fixed-heading magnetometer calibration at the vehicle's TRUE heading (deg from north)."""
        if self.link.conn is None or not self.link.target_system:
            self._log("compass calibration: no V6X")
            self._on_cal("refused", "no V6X: ugv_fcu has no link to it")
            return False
        if self.link.armed:
            self._log("compass calibration: the V6X is ARMED: not now")
            self._on_cal("refused", "the V6X is ARMED: disarm it first")
            return False
        self._log(f"compass calibration: offsets set so the heading reads {true_heading_deg:.1f} deg here "
                  f"(was: {self.summary})")
        sent = self.link.send(lambda mav: mav.command_long_send(
            self.link.target_system, self.link.target_component, MAV_CMD_FIXED_MAG_CAL_YAW, 0,
            float(true_heading_deg), 0, 0, 0, 0, 0, 0))
        if sent is False:
            self._on_cal("refused", "could not send it to the V6X")
            return False
        self._cal_t = self.clock()
        self._on_cal("sent", f"sent to the V6X: {true_heading_deg % 360.0:.1f} deg")
        return True
