"""The drive Teensy's USB protocol. Pure: no ROS, no serial port.

scripts/low_level_control/RE_UGV_UART/combined/autonomous_safe.cpp is the other end
(in RE_UGV_UART's src/ when the vehicle runs autonomy). One command per line:

    H 1 | H 0                          take / give back the drive
    D <g> <thr> <steer> <speed> <rot>  the whole drive, 25 Hz, while the DGX drives
    S                                  stop: disarm, drive back to the remote
    L <pct> | T <pct>                  speed limit | rotate travel
    P 2                                machine-readable status, 10 Hz:

    ST st=ARMED host=1 why=- ready=- rx=1 gear=D thr=5 spd=0 steer=20000 rot=20000 lim=10 rlim=30
       hlim=10 hsteer=50 hrlim=30 ... rgear=N rthr=0 rsteer=0 rspd=0 rrot=0

RE_UGV_UART/ethernet_combined/front/auto_rf_teensy*.cpp (fw=auto_rf) is
auto_teensy.cpp (C T P G M X ?) plus the RF remote, through a second Teensy at the
rear over Ethernet: "H 0" hands it the drive (the console's Remote button), "H 1"
takes it back; host=0 while the remote drives, its sticks in rgear rthr ...

thr / spd in the status are OUTPUT % of full speed (after the limit); in "D"
they are STICK % (before it). That is the firmware's own split, kept here.
rgear rthr rsteer rspd rrot are the remote's own sticks, % of travel (-100..100,
0 = centre), whoever drives; rgear=- while its radio is down.
While the DGX drives the firmware scales its sticks by hlim (speed), hsteer and
hrlim (travel): the SAFE build caps them below the remote's.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Optional

GEARS = ("R", "N", "D")


@dataclass(frozen=True)
class NativeCmd:
    """What the remote's sticks would say. Stick %, as the firmware's D command takes it."""

    gear: str = "N"   # R | N | D
    thr: int = 0      # 0..100, throttle stick above stop (D and R alike)
    steer: int = 0    # -100..100, + = right (the remote's aileron stick)
    speed: int = 0    # 0..100, rotation-speed stick (pivot, gear N)
    rotate: int = 0   # -100..100, + = rotate right (the remote's rudder stick)

    def line(self) -> str:
        c = lambda v, lo, hi: max(lo, min(hi, int(round(v))))  # noqa: E731
        g = self.gear if self.gear in GEARS else "N"
        return f"D {g} {c(self.thr, 0, 100)} {c(self.steer, -100, 100)} {c(self.speed, 0, 100)} {c(self.rotate, -100, 100)}"

    def is_stop(self) -> bool:
        return self.thr == 0 and self.speed == 0

    @staticmethod
    def from_sticks(d) -> Optional["NativeCmd"]:
        """The console's remote, {"gear": "D", "thr": 40, "steer": -20, "speed": 0, "rotate": 0} in stick %,
        exactly what the radio gives sbus_to_uart -> a command, clamped to what "D" takes. None if it is not that."""
        try:
            gear = str(d.get("gear", "N")).upper()
            thr, steer, speed, rotate = (float(d.get(k, 0.0)) for k in ("thr", "steer", "speed", "rotate"))
        except (AttributeError, TypeError, ValueError):
            return None
        if gear not in GEARS or not all(math.isfinite(v) for v in (thr, steer, speed, rotate)):
            return None
        c = lambda v, lo, hi: max(lo, min(hi, int(round(v))))  # noqa: E731
        return NativeCmd(gear, c(thr, 0, 100), c(steer, -100, 100), c(speed, 0, 100), c(rotate, -100, 100))


STOP_N = NativeCmd()


@dataclass
class TeensyStatus:
    st: str = "?"            # LOST KILL DISARMED ARMING ARMED GEARCUT STOPPED
    host: bool = False       # the DGX drives this frame
    why: str = "never_engaged"  # why the DGX does not (or last stopped)
    ready: str = "?"         # "-" = the remote would let the DGX drive right now, else why not
    rx: bool = False         # radio link up
    gear: str = "-"          # what goes to the UGV: R N D, or - (radio-lost frame)
    thr: int = 0             # output % of full speed
    spd: int = 0
    steer: int = 20000
    rot: int = 20000
    lim: int = 0             # speed limit %, everyone ("L")
    rlim: int = 0            # rotate travel %, everyone ("T")
    hlim: int = 0            # speed limit % while the DGX drives: min(L, the firmware's HOST cap)
    hsteer: int = 0          # steering travel % while the DGX drives
    hrlim: int = 0           # rotate travel % while the DGX drives
    rgear: str = "-"         # the remote's own sticks, whoever drives: its gear switch (- = radio down)
    rthr: int = 0            # and its sticks, % of travel, -100..100, 0 = centre / stop
    rsteer: int = 0
    rspd: int = 0
    rrot: int = 0
    extra: Dict[str, str] = field(default_factory=dict)

    @property
    def armed(self) -> bool:
        return self.st in ("ARMED", "GEARCUT")

    @property
    def moving_output(self) -> bool:
        return self.thr > 0 or self.spd > 0

    @property
    def remote(self) -> Optional[dict]:
        """The remote's sticks as the operator holds them; None with its radio down (or a firmware without them)."""
        if self.rgear not in GEARS:
            return None
        return {"gear": self.rgear, "thr": self.rthr, "steer": self.rsteer, "speed": self.rspd, "rotate": self.rrot}


_INT_KEYS = ("thr", "spd", "steer", "rot", "lim", "rlim", "hlim", "hsteer", "hrlim", "rthr", "rsteer", "rspd", "rrot")


def parse_status(line: str) -> Optional[TeensyStatus]:
    """'ST st=ARMED host=1 ...' -> TeensyStatus. None for any other line."""
    line = line.strip()
    if not line.startswith("ST "):
        return None
    kv = {}
    for tok in line[3:].split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            kv[k] = v
    if "st" not in kv or "host" not in kv:
        return None
    s = TeensyStatus()
    s.st = kv.pop("st")
    try:
        s.host = kv.pop("host") == "1"
        s.rx = kv.pop("rx", "0") == "1"
        for k in _INT_KEYS:
            if k in kv:
                setattr(s, k, int(kv.pop(k)))
    except ValueError:
        return None
    s.why = kv.pop("why", s.why)
    s.ready = kv.pop("ready", s.ready)
    s.gear = kv.pop("gear", s.gear)
    s.rgear = kv.pop("rgear", s.rgear)
    s.extra = kv
    return s


# What the firmware's reasons mean, for an operator.
WHY_TEXT = {
    "-": "",
    "never_engaged": "the DGX has not taken the drive",
    "released": "the DGX gave the drive back",
    "stop": "stopped (S / e-stop)",
    "rc_lost": "the remote's radio link is down",
    "rc_gear": "the remote's gear switch is not at N",
    "rc_stick": "a stick on the remote is not at rest",
    "rc_mode_switch": "the remote's mode switch is not at AUTO",
    "rc_kill": "the remote's kill switch is on",
    "host_silent": "the DGX went quiet for 0.5 s",
    "estop": "stopped: e-stop (X)",
}


def why_text(code: str) -> str:
    return WHY_TEXT.get(code, code)


def has_rf_remote(st: Optional[TeensyStatus]) -> bool:
    """The drive Teensy runs auto_rf_teensy*.cpp: the RF remote (the rear Teensy, over Ethernet) can drive while
    the DGX is on."""
    return st is not None and st.extra.get("fw") == "auto_rf"


def hand_line(mode: str, st: Optional[TeensyStatus]) -> Optional[str]:
    """auto_rf_teensy*.cpp: the line that puts the drive where the mode wants it, or None when it is there already
    (or the firmware has no RF remote, or no status). RC: the remote ("H 0"); MANUAL, AUTO, HOLD: the DGX ("H 1")."""
    if not has_rf_remote(st):
        return None
    if mode == "RC":
        return "H 0" if st.host else None
    return None if st.host else "H 1"
