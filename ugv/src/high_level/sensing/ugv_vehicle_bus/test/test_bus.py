"""ugv_vehicle_bus without a UGV: the status mapping, and the reader replaying logs the bus really wrote.

    python3 ugv/src/high_level/sensing/ugv_vehicle_bus/test/test_bus.py      (or pytest; or colcon test)
"""

import csv
import sys
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ugv_vehicle_bus.bus import BusReader, find_re_dir, load_re, number, status  # noqa: E402

RE = load_re()
LOGS = find_re_dir() / "logs"


def f(value, seen):
    return {"value": value, "seen": seen, "n": 1}


def test_numbers():
    assert number("11") == 11.0 and number(" 0") == 0.0 and number("-3.5") == -3.5
    assert number("") is None and number(None) is None and number("--") is None and number("12 km/h") is None


def test_status_fresh_and_stale():
    fields = {"text 02": f("11", 9.5), "text 04": f("f", 9.8), "text 07": f("70", 9.9), "text 06": f("35", 5.0),
              "text 01": f("UNLOCK", 9.7), "text 0F": f("Radar OFF", 9.6)}
    st = status(fields, now=10.0, stale_s=3.0, bus="ok", port="/dev/ttyUSB0", inverted=True)
    assert st["speed_kmh"] == 11.0 and st["gear"] == "F" and st["battery_pct"] == 70
    assert st["mileage_km"] == 35.0            # 5 s old: a slow field, still current
    later = status(fields, now=16.0, stale_s=3.0, slow_stale_s=10.0)
    assert later["speed_kmh"] is None          # 6.5 s old: not the vehicle's speed now
    assert later["gear"] == "F" and later["mileage_km"] is None   # 6.2 s: kept; 11 s: gone
    assert st["lock"] == "UNLOCK" and st["error"] is None and st["radar"] == "Radar OFF"
    assert st["age_s"] == 0.1 and st["bus"] == "ok" and st["inverted"] is True


def test_status_error_and_empty():
    st = status({"text 01": f("ERROR05", 1.0), "text 07": f("0", 1.0)}, now=1.0)
    assert st["error"] == "ERROR05" and st["lock"] == "ERROR05" and st["battery_pct"] == 0
    empty = status({}, now=5.0, bus="no adapter")
    assert empty["bus"] == "no adapter" and empty["speed_kmh"] is None and empty["age_s"] is None


def csv_values(path):
    out = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            out.setdefault(r["field"], Counter())[r["value"]] += 1
    return out


def replay(log, rate):
    reader = BusReader(RE, replay=str(log), replay_rate=rate, replay_loop=False)
    reader.run()                                   # synchronously: returns at the end of the log
    return reader


def test_replay_decodes_what_re_py_logged():
    """The reader plays a drive (speed up to 20 km/h, F and N) and gets the values RE.py live wrote to its .csv
    while recording it: the same decoder, fed through this package's reader."""
    log = LOGS / "live_20261207_174954.log"
    want = csv_values(log.with_suffix(".csv"))
    t = time.monotonic()
    reader = replay(log, rate=400.0)
    assert time.monotonic() - t < 30
    got = reader.live.fields
    assert set(want) <= set(got), f"fields missing: {set(want) - set(got)}"
    speeds = {f"{s:g}" for s in reader.live.speeds}
    assert speeds == set(want["text 02"]), (sorted(speeds), sorted(want["text 02"]))
    assert max(reader.live.speeds) == 20
    for key in ("text 04", "text 07", "text 06", "text 01"):   # gear, battery, mileage, lock: the last value
        assert got[key]["value"] in want[key], (key, got[key]["value"], want[key])
    st = reader.snapshot(stale_s=1e9)
    assert st["gear"] in ("F", "N") and 60 <= st["battery_pct"] <= 80 and st["lock"] == "UNLOCK"


def test_replay_reverse_gear():
    reader = replay(LOGS / "live_20261207_195851.log", rate=400.0)
    gears = {v for v in csv_values(LOGS / "live_20261207_195851.csv")["text 04"]}
    assert gears == {"F", "B", "N"} and reader.live.fields["text 04"]["value"] in gears


def test_no_adapter_is_retried_not_fatal():
    events = []
    reader = BusReader(RE, port="/dev/ttyUSB_none", retry_s=0.05, on_event=events.append)
    reader.start()
    time.sleep(0.3)
    st = reader.snapshot()
    reader.stop()
    reader.join(1.0)
    assert st["bus"] == "no adapter" and not reader.is_alive()
    assert events and "no such port" in events[0]


def test_unplugged_adapter_is_opened_again():
    """Pulled out, a USB adapter reads as end-of-file, not an error: the reader sees its device file gone, says so,
    and opens the port again once it is back. A pty behind a symlink stands in for it."""
    import os
    import tempfile
    master, slave = os.openpty()
    link = Path(tempfile.mkdtemp()) / "ttyFAKE"
    link.symlink_to(os.ttyname(slave))
    events = []
    reader = BusReader(RE, port=str(link), retry_s=0.05, on_event=events.append)
    reader.start()
    try:
        time.sleep(0.3)
        assert reader.snapshot()["bus"] == "starting", reader.snapshot()["bus"]
        link.unlink()                                   # pulled out
        time.sleep(1.5)
        assert reader.snapshot()["bus"] == "no adapter"
        assert any("went away" in e for e in events), events
        link.symlink_to(os.ttyname(slave))              # back in
        time.sleep(0.5)
        assert reader.snapshot()["bus"] == "starting", reader.snapshot()["bus"]
        assert sum("RS485: reading" in e for e in events) == 2, events
    finally:
        reader.stop()
        reader.join(2.0)
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
            print(f"ok  {name}")
    print(f"{n} passed")
