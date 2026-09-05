#!/usr/bin/env python3
"""What the readers hand to the viewers, and what the viewers ask for, must agree.

    python3 test_stream_contract.py

Needs no ROS, no board and no display: the callbacks are plain functions over
message-shaped objects, so the contract can be checked on any machine.

EVERY CHECK HERE EXISTS BECAUSE IT WAS ACTUALLY BROKEN:

  * DiagnosticStatus.level is declared `byte` in the .msg, and rclpy hands a
    `byte` field over as PYTHON BYTES. `st.level >= 2` therefore raised
    TypeError on every diagnostics message — inside a subscription callback,
    where it propagated out of spin_once into an `except Exception: pass` and
    ended the reader thread. Every window showed "NO DATA" for a live topic,
    with nothing printed anywhere to say why.

  * the GNSS monitor read `acc` and `stamp_ms`. The reader writes `accuracy`
    and `utc`. Neither key existed, so the "has this changed?" test was never
    true and the monitor printed nothing at all, forever, against a working
    receiver.

Both are silent. Neither produces an error. That is what this file is for.
"""

import os
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402

FAILED = []


def check(name, got, want):
    ok = got == want
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<44} {got!r:>18}  vs {want!r:>18}")
    if not ok:
        FAILED.append(name)


def stamp(sec=42, nsec=0):
    return types.SimpleNamespace(sec=sec, nanosec=nsec)


def kv(**pairs):
    return [types.SimpleNamespace(key=k, value=v) for k, v in pairs.items()]


def test_level_accepts_bytes():
    print("\n  DiagnosticStatus.level is a byte field, not an int")
    check("bytes 0x02", stream._level(b"\x02"), 2)
    check("bytes 0x00", stream._level(b"\x00"), 0)
    check("empty bytes", stream._level(b""), 0)
    check("plain int", stream._level(2), 2)


def test_diag_callback_survives_a_byte_level():
    print("\n  the diagnostics callback must not raise on a real message")
    r = stream.BoardReader("contract_test")
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp()),
        status=[types.SimpleNamespace(
            name="ugv_mcu: link",
            level=b"\x00",                    # as rclpy delivers it
            values=kv(imu_hz="25.0", gnss_hz="5.0", gnss_quality="1",
                      filter="running", firmware="sensor_hub"))])
    try:
        r._on_diag(msg)
        raised = None
    except Exception as exc:                  # noqa: BLE001 — that is the test
        raised = f"{type(exc).__name__}: {exc}"
    check("no exception", raised, None)
    check("filter decoded", r.sta.get("filter"), "running")
    check("estop decoded", r.sta.get("estop"), "0")

    msg.status[0].level = b"\x02"             # ERROR
    r._on_diag(msg)
    check("estop at level ERROR", r.sta.get("estop"), "1")


def test_monitors_read_keys_the_reader_writes():
    print("\n  the keys the monitors read must be keys the reader writes")
    r = stream.BoardReader("contract_test2")

    imu = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp()),
        orientation=types.SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0),
        linear_acceleration=types.SimpleNamespace(x=-0.096, y=7.887, z=-5.842),
        angular_velocity=types.SimpleNamespace(x=0.0, y=0.0, z=0.01))
    r._on_imu(imu)

    fix = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp()),
        status=types.SimpleNamespace(status=0),
        latitude=-6.9147832, longitude=107.6098201, altitude=768.4,
        position_covariance=[1.15 ** 2] + [0.0] * 8)
    r._on_fix(fix)

    # Feed diagnostics too, so r.sta is populated: the monitors legitimately
    # read status keys, and without this the check below cannot tell a status
    # key from a typo.
    r._on_diag(types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp()),
        status=[types.SimpleNamespace(
            name="ugv_mcu: link", level=b"\x00",
            values=kv(imu_hz="25.0", gnss_hz="5.0", gnss_quality="1",
                      filter="running", firmware="sensor_hub"))]))

    for key in ("ax", "ay", "az", "gx", "gy", "gz", "qw", "qx", "qy", "qz",
                "stamp_ms"):
        check(f"imu[{key}]", key in r.imu, True)
    for key in ("lat", "lon", "alt", "accuracy", "quality", "sats", "utc"):
        check(f"gns[{key}]", key in r.gns, True)

    # And the monitors must not name anything else.
    here = os.path.dirname(os.path.abspath(__file__))
    for mon, allowed in (("imu_monitor.py", set(r.imu) | {"stamp_ms"}),
                         ("gnss_monitor.py", set(r.gns))):
        path = os.path.join(here, "..", "monitor", mon)
        src = open(path).read()
        import re
        used = set(re.findall(r'(?:stream\.num\(\w+,\s*|\.get\()"([a-z_]+)"', src))
        # Status keys come from a different dict; only sensor keys are checked.
        used -= set(r.sta) | {"filter"}
        check(f"{mon} names only real keys", sorted(used - allowed), [])


def main():
    print(__doc__.split("\n")[0])
    test_level_accepts_bytes()
    test_diag_callback_survives_a_byte_level()
    test_monitors_read_keys_the_reader_writes()
    print()
    if FAILED:
        print(f"  {len(FAILED)} FAILED: {', '.join(FAILED)}")
        return 1
    print("  the reader and the viewers agree")
    return 0


if __name__ == "__main__":
    sys.exit(main())
