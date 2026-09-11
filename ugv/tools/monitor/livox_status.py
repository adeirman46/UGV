#!/usr/bin/env python3
"""What the Livox is actually saying about itself.

    python3 livox_status.py [--timeout 10] [--json]

The sensor broadcasts a status push once a second on UDP 56201. It carries the
serial, the firmware, the core temperature, the work state, and the HMS
(Health Monitoring System) fault list. Nothing in the ROS driver surfaces any of
it, so a sensor that is refusing to scan looks exactly like a network problem —
and every network check passes, because the network is fine.

That is not hypothetical. This vehicle's unit sat in

    CurWorkState = 4  (kLivoxLidarError)
    HMS 0x02100003    scan module is abnormal, the system is trying to recover

for an afternoon while the driver reported "successfully change work mode" and
rviz showed an empty grid.

Run it with the driver STOPPED — the driver binds 56201 for itself.
"""

import argparse
import json
import socket
import struct
import sys

PORT = 56201

#: state -> (name, scanning). "scanning" is the question the callers ask, and
#: it is NOT the same as "healthy": WakeUp is the low-power state this project
#: puts the sensor into when nothing is using it. Treating that as a fault sent
#: ensure_lidar off to reboot the firmware of a perfectly well sensor that only
#: needed its motor started.
WORK_STATE = {
    0x01: ("Normal", True),
    0x02: ("WakeUp (standby)", False),
    0x03: ("Sleep", False),
    0x04: ("ERROR", False),
    0x05: ("PowerOnSelfTest", False),
    0x06: ("MotorStarting", False),
    0x07: ("MotorStopping", False),
    0x08: ("Upgrade", False),
}

# Livox publishes the table; these are the entries that matter on a MID-360.
# https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/hms_code_mid360.html
HMS = {
    0x0102: "Environment temperature is too high",
    0x0103: "Environment temperature is too low",
    0x0105: "Internal temperature is abnormal",
    0x0110: "Supply voltage is abnormal",
    0x0210: "Scan module is abnormal, the system is trying to recover",
    0x0211: "Scan module is abnormal, cannot recover",
    0x0216: "Scan module fault (undocumented id, same 0x02xx family)",
    0x0401: "Communication is abnormal",
    0x0407: "PPS time synchronization abnormal",
    0x0501: "Window is dirty, please clean it",
}
LEVEL = {0: "info", 1: "notice", 2: "warning", 3: "error", 4: "fatal"}

KEY_SN, KEY_PRODUCT, KEY_STATE = 0x8000, 0x8001, 0x8006
KEY_TEMP, KEY_POWERUPS, KEY_HMS = 0x8007, 0x8008, 0x8011
KEY_DIAG = 0x800E


def parse(payload):
    """The Livox command frame: 24-byte header, then key/length/value."""
    if len(payload) < 26 or payload[0] != 0xAA:
        return None
    data = payload[24:]
    if len(data) < 4:
        return None
    count, = struct.unpack_from("<H", data, 0)
    out, off = {}, 4
    for _ in range(count):
        if off + 4 > len(data):
            break
        key, length = struct.unpack_from("<HH", data, off)
        off += 4
        out[key] = data[off:off + length]
        off += length
    return out


def describe(kv):
    def text(key):
        return kv.get(key, b"").split(b"\x00")[0].decode("ascii", "replace")

    state = kv.get(KEY_STATE, b"\x00")[0]
    name, scanning = WORK_STATE.get(state, (f"unknown({state})", False))
    standby = state == 0x02

    faults = []
    raw = kv.get(KEY_HMS, b"")
    for i in range(0, len(raw) - 3, 4):
        code, = struct.unpack_from("<I", raw, i)
        if not code:
            continue
        # Bytes[3:2] abnormal id, byte[0] abnormal level.
        abnormal_id = (code >> 16) & 0xFFFF
        level = code & 0xFF
        faults.append({
            "code": f"0x{code:08X}",
            "id": f"0x{abnormal_id:04X}",
            "level": LEVEL.get(level, str(level)),
            "meaning": HMS.get(abnormal_id, "not in the published table"),
        })

    temp = None
    if KEY_TEMP in kv and len(kv[KEY_TEMP]) >= 4:
        temp = struct.unpack_from("<i", kv[KEY_TEMP], 0)[0] / 100.0

    return {
        "serial": text(KEY_SN),
        "product": text(KEY_PRODUCT),
        "work_state": name,
        "scanning": scanning,
        "standby": standby,
        "core_temp_c": temp,
        "power_ups": struct.unpack_from("<I", kv[KEY_POWERUPS], 0)[0]
                     if len(kv.get(KEY_POWERUPS, b"")) >= 4 else None,
        "diag_status": kv.get(KEY_DIAG, b"").hex(),
        "faults": faults,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--timeout", type=float, default=10.0)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("", PORT))
    except OSError as exc:
        print(f"  cannot listen on UDP {PORT}: {exc}", file=sys.stderr)
        print("  the Livox driver binds this port — stop it first:",
              file=sys.stderr)
        print("      pkill -f livox_ros_driver2_node", file=sys.stderr)
        return 2
    sock.settimeout(args.timeout)

    try:
        payload, _addr = sock.recvfrom(4096)
    except socket.timeout:
        print(f"  nothing on UDP {PORT} in {args.timeout:.0f} s — the sensor is "
              f"not reachable, or not powered", file=sys.stderr)
        return 1
    finally:
        sock.close()

    kv = parse(payload)
    if kv is None:
        print("  received a packet that is not a Livox status push",
              file=sys.stderr)
        return 1
    info = describe(kv)

    if args.json:
        print(json.dumps(info, indent=2))
        # 0 scanning, 2 standby (fine, just idle), 1 a real fault.
        return 0 if info["scanning"] else (2 if info["standby"] else 1)

    G, R, Y, D, OFF = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"
    print(f"  serial       {info['serial']}")
    print(f"  firmware     {info['product']}")
    if info["core_temp_c"] is not None:
        print(f"  core temp    {info['core_temp_c']:.1f} °C")
    if info["power_ups"] is not None:
        print(f"  power cycles {info['power_ups']}")
    colour = G if info["scanning"] else (Y if info["standby"] else R)
    print(f"  work state   {colour}{info['work_state']}{OFF}")

    if info["standby"]:
        print(f"  {Y}the scan motor is stopped — this is standby, not a fault{OFF}")
        print(f"  start it:  ./scripts/run/module/lidar.sh --spin")
    if not info["faults"]:
        print(f"  {G}no HMS faults{OFF}")
    else:
        print("  HMS faults:")
        for f in info["faults"]:
            c = R if f["level"] in ("error", "fatal") else Y
            print(f"    {c}{f['code']}{OFF}  {f['level']:<8} {f['meaning']}")

    if not info["scanning"] and not info["standby"]:
        print()
        print(f"  {R}The sensor is refusing to scan.{OFF} No amount of network "
              f"configuration changes that —")
        print("  every check will pass and no points will arrive. Livox's own "
              "advice for a")
        print("  A POWER CYCLE MAY NOT CLEAR IT. This unit held a scan-module "
              "error through four,")
        print("  and a firmware reboot cleared it on the first try:")
        print()
        print("      ./scripts/run/module/lidar.sh --reboot")
        print()
        print("  If it survives that too, the unit needs service.")
    return 0 if info["scanning"] else (2 if info["standby"] else 1)


if __name__ == "__main__":
    sys.exit(main())
