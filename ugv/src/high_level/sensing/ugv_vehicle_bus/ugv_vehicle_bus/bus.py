"""The UGV's own display bus (RS485), decoded by RE.py, as one status dict.

The UGV's controller writes what its dashboard shows to an RS485 bus: speed, gear, battery %, mileage, the
lock / error text, the radar state (found 2026-12-07; scripts/high_level_control/RE_Speed_and_Battery). RE.py
owns the decoding — the port at any baud, the framer, the A/B-swapped un-inverting, the field table — and this
module imports it rather than keeping a second copy, as RE_UGV_UART/speed_to_teensy.py does.

ONE PROGRAM PER ADAPTER: two readers on one serial port split its bytes between them and both lose readings.
While this runs, stream.sh / RE.py live / speed_to_teensy.py must not.

No ROS here: the node (scripts/vehicle_bus_node.py) and the tests share it.
"""

from __future__ import annotations

import importlib
import os
import re
import select
import sys
import threading
import time
from pathlib import Path

RE_SUBDIR = Path("scripts") / "high_level_control" / "RE_Speed_and_Battery"
BAUD, FORMAT = 115200, "8N1"

# RE.Live's field keys -> what they are (RE.DISPLAY_NAMES has the same table, for its own screen)
SPEED, GEAR, BATTERY, MILEAGE, LOCK, RADAR = "text 02", "text 04", "text 07", "text 06", "text 01", "text 0F"
NUMBER = re.compile(r"\s*(-?\d+(?:\.\d+)?)\s*$")


def find_re_dir(given: str = "") -> Path:
    """RE_Speed_and_Battery/: given, or under $UGV_REPO, or found walking up from this file (the source tree,
    also through colcon's symlink install), or the container's /workspace."""
    tries = [Path(given)] if given else []
    if os.environ.get("UGV_REPO"):
        tries.append(Path(os.environ["UGV_REPO"]) / RE_SUBDIR)
    here = Path(os.path.realpath(__file__))
    tries += [p / RE_SUBDIR for p in here.parents]
    tries.append(Path("/workspace") / RE_SUBDIR)
    for d in tries:
        if (d / "RE.py").is_file():
            return d
    raise FileNotFoundError(f"RE.py not found (looked in {', '.join(str(t) for t in tries[:3])}, ...)")


def load_re(re_dir: str = ""):
    """RE.py, imported as the module `RE`."""
    d = str(find_re_dir(re_dir))
    if d not in sys.path:
        sys.path.insert(0, d)
    return importlib.import_module("RE")


def number(text: str | None) -> float | None:
    m = NUMBER.match(text) if text is not None else None
    return float(m.group(1)) if m else None


def status(fields: dict, now: float, stale_s: float = 3.0, bus: str = "ok", port: str = "",
           inverted: bool | None = None, slow_stale_s: float = 10.0) -> dict:
    """RE.Live.fields ({key: {"value", "seen", ...}}, times on the same clock as `now`) -> the status message.

    The speed not refreshed for `stale_s` reads as None: the dashboard rewrites it about once a second, so an
    older one is not the vehicle's now. Gear, battery, mileage, lock and radar change slowly and come through
    less reliably (the logs of 7 Dec: gear every 2 s on average, gaps of 4 s and more), so they get
    `slow_stale_s` (at least stale_s) before they read as None."""
    slow_s = max(stale_s, slow_stale_s)

    def fresh(key: str, limit: float) -> str | None:
        f = fields.get(key)
        return f["value"] if f and now - f.get("seen", -1e9) <= limit else None

    seen = [f.get("seen", -1e9) for f in fields.values()]
    gear = (fresh(GEAR, slow_s) or "").strip().upper() or None
    lock = (fresh(LOCK, slow_s) or "").strip() or None
    battery = number(fresh(BATTERY, slow_s))
    return {
        "bus": bus,                                   # ok | starting | silent | no data | no adapter | replay
        "port": port,
        "inverted": inverted,                         # A/B swapped (decoded in software)
        "speed_kmh": number(fresh(SPEED, stale_s)),            # the dashboard's speed, whole km/h
        "gear": gear,                                 # the dashboard's: F (forward), N, B (back), L
        "battery_pct": None if battery is None else int(round(battery)),
        "mileage_km": number(fresh(MILEAGE, slow_s)),
        "lock": lock,                                 # UNLOCK, LOCK, or an error code (ERROR05 ...)
        "error": lock if lock and lock.upper().startswith("ERR") else None,
        "radar": (fresh(RADAR, slow_s) or "").strip() or None,
        "age_s": round(now - max(seen), 1) if seen else None,
    }


class BusReader(threading.Thread):
    """Reads the adapter (or replays an RE.py log) into RE.Live, on its own thread; snapshot() for the rest.

    The adapter may be missing at start or unplugged later: RE.Port answers both with sys.exit (it is a command
    line tool), so SystemExit is caught here and the port tried again every `retry_s`."""

    def __init__(self, RE, port: str = "", invert: str = "auto", replay: str = "", replay_rate: float = 1.0,
                 replay_loop: bool = True, log_dir: str = "", retry_s: float = 2.0, on_event=None):
        super().__init__(name="vehicle_bus", daemon=True)
        self.RE, self.port_arg, self.invert = RE, port, invert
        self.replay, self.replay_rate, self.replay_loop = replay, max(replay_rate, 0.01), replay_loop
        self.log_dir, self.retry_s = log_dir, retry_s
        self.on_event = on_event or (lambda text: None)
        self.lock = threading.Lock()
        self.live = RE.Live(invert, None)
        self.t0 = time.monotonic()
        self.path = ""
        self.state = "replay" if replay else "no adapter"
        self.t_bytes = -1e9
        self.t_open = -1e9
        self.stopped = threading.Event()
        self.log_paths: tuple[str, str] | None = None

    def now(self) -> float:
        return time.monotonic() - self.t0

    def snapshot(self, stale_s: float = 3.0, slow_stale_s: float = 10.0) -> dict:
        with self.lock:
            now = self.now()
            fields = {k: dict(v) for k, v in self.live.fields.items()}
            state = self.state
            if state == "ok" and now - self.t_open < 3.0 and not fields:
                state = "starting"  # just opened: no frame can have arrived yet, nothing is wrong
            elif state == "ok" and now - self.t_bytes > 2.0:
                state = "silent"
            elif state == "ok" and not any(now - f["seen"] <= stale_s for f in fields.values()):
                state = "no data"   # bytes, but no dashboard frames in them: baud, wiring?
            return status(fields, now, stale_s, state, self.path, self.live.inverted, slow_stale_s)

    def stop(self) -> None:
        self.stopped.set()

    def run(self) -> None:
        if self.replay:
            self._replay()
            return
        said = None
        while not self.stopped.is_set():
            try:
                self._read_port()
            except SystemExit as e:   # RE.Port: no adapter, permission, unplugged
                with self.lock:
                    self.state = "no adapter"
                why = str(e.code).strip()
                if why != said:       # once per reason, not every retry
                    self.on_event(f"RS485: {why}; trying again every {self.retry_s:g} s")
                    said = why
            self.stopped.wait(self.retry_s)

    def _feed(self, framer, t: float, data: bytes, errs, t_live: float | None = None) -> None:
        """Bytes into the framer at time `t` (its clock decides where frames end); the frames into RE.Live stamped
        `t_live` (default `t`), the clock snapshot() judges freshness on."""
        frames = framer.feed(t, data, errs) if data else []
        with self.lock:
            for fr in frames + framer.poll(t):
                self.live.burst(fr.t if t_live is None else t_live, fr.data)

    def _read_port(self) -> None:
        RE = self.RE
        path = RE.find_port(self.port_arg or None)
        port = RE.Port(path)
        log = None
        try:
            if port.configure(BAUD, FORMAT) is None:
                raise SystemExit(f"{path}: the adapter refuses {BAUD} baud")
            framer = RE.Framer(RE.default_gap(BAUD, FORMAT), proto="raw")
            if self.log_dir:
                os.makedirs(self.log_dir, exist_ok=True)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                base = os.path.join(self.log_dir, f"live_{stamp}")
                log = RE.Log(base + ".log", port=path, baud=BAUD, format=FORMAT, source="vehicle_bus_node")
                with self.lock:
                    self.live = RE.Live(self.invert, base + ".csv")
                self.log_paths = (base + ".log", base + ".csv")
            with self.lock:
                self.path, self.state, self.t_open = path, "ok", self.now()
            self.on_event(f"RS485: reading {path} ({BAUD} {FORMAT})")
            checked = self.now()
            while not self.stopped.is_set():
                readable = select.select([port.fd], [], [], 0.05)[0]
                t = self.now()
                data, errs = port.read() if readable else (b"", [])
                if data:
                    self.t_bytes = t
                    if log:
                        log.chunk(t, data, errs)
                elif readable or t - checked > 1.0:
                    # A USB adapter pulled out reads as end-of-file (readable, empty), not EIO: without this the
                    # loop spins on it and the bus stays "silent" even after it is back as the next ttyUSB.
                    checked = t
                    if not os.path.exists(path):
                        raise SystemExit(f"{path}: the adapter went away (unplugged?)")
                self._feed(framer, t, data, errs)
        finally:
            if log:
                log.close()
            try:
                os.close(port.fd)
            except OSError:
                pass

    def _replay(self) -> None:
        """An RE.py log (stream.sh / speed_to_teensy.py write them) played back in its own time."""
        RE = self.RE
        head, entries = RE.read_log(self.replay)
        rx = [(t, d, e) for t, what, d, e in entries if what == "rx"]
        if not rx:
            self.on_event(f"RS485 replay: no bus data in {self.replay}")
            return
        baud, fmt = int(head.get("baud", BAUD)), head.get("format", FORMAT)
        with self.lock:
            self.path = self.replay
        self.on_event(f"RS485 replay: {os.path.basename(self.replay)}, {rx[-1][0]:.0f} s, x{self.replay_rate:g}")
        while not self.stopped.is_set():
            framer = RE.Framer(RE.default_gap(baud, fmt), proto="raw")
            start, t_first = self.now(), rx[0][0]
            for t_log, data, errs in rx:
                due = start + (t_log - t_first) / self.replay_rate
                if self.stopped.wait(max(0.0, due - self.now())):
                    return
                self.t_bytes = self.now()
                # The framer runs on the log's own clock, so frames split where they did on the bus (at any
                # replay rate): swapped A/B wiring is un-inverted frame by frame and needs those boundaries.
                self._feed(framer, t_log, data, errs, t_live=self.t_bytes)
            with self.lock:
                for fr in framer.flush():
                    self.live.burst(self.now(), fr.data)
            if not self.replay_loop:
                return
