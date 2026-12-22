"""Which console drives: D (the driver) or S (a subscriber), one driver at a time (2026-12-17).

Two or more consoles (phones, tablets) on one vehicle clashed: both sent their sticks, or one kept changing what
the other did. Now every console starts as a subscriber: it watches the cameras, the map and the readouts and sends
nothing that moves the vehicle. One asks to be the driver on /ugv/drive/driver (std_msgs/String, JSON
{"op": "claim", "id": <the console's id>, "name": <its device>}). It is granted only while nobody else is the
driver: none yet, or the last one let go ("op": "release": the operator chose S) or went silent for timeout_s (its
link dropped, the app closed). The driver says it is still there every second ("op": "beat"); a beat counts as a
claim, so a driver whose link came back keeps the drive if nobody took it meanwhile.

The drive node takes the console's sticks only from the driver (their "src"), and MANUAL only while there is one;
the mission node takes mission commands only from it. The state (/ugv/drive/state "driver") says who it is.
"""

from __future__ import annotations

from typing import Optional, Tuple


class DriverLock:
    def __init__(self, timeout_s: float = 5.0) -> None:
        self.timeout = float(timeout_s)
        self.id = ""
        self.name = ""
        self.t = -1e9          # its last claim or beat
        self.since = -1e9      # when it became the driver

    def holder(self, now: float) -> str:
        """The driver's id, "" if there is none (never one, released, or silent for timeout_s)."""
        return self.id if self.id and now - self.t <= self.timeout else ""

    def request(self, op: str, cid: str, name: str, now: float) -> Tuple[bool, str]:
        """claim / beat / release from a console: (granted, what happened: "" when nothing changed)."""
        cid, name = str(cid or "")[:64], str(name or "")[:40]
        cur = self.holder(now)
        if op == "release":
            if cid and cid == cur:
                self.id, self.t = "", -1e9
                return True, f"{self.name or cid} let go: no driver now"
            return False, ""
        if op not in ("claim", "beat"):
            return False, f"unknown op '{op}' (claim | beat | release)"
        if not cid:
            return False, "a claim without the console's id"
        if cur and cur != cid:
            return False, f"{name or cid} asked to drive: refused, {self.name or cur} is the driver"
        new = cur != cid
        self.id, self.t = cid, now
        if name:
            self.name = name
        if new:
            self.since = now
            return True, f"{self.name or cid} is the driver"
        return True, ""

    def status(self, now: float) -> Optional[dict]:
        cur = self.holder(now)
        if not cur:
            return None
        return {"id": cur, "name": self.name, "age_s": round(now - self.t, 1), "since_s": round(now - self.since)}
