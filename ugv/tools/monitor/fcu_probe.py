#!/usr/bin/env python3
"""Is the flight controller talking, and what is it saying? No ROS needed.

    python3 ugv/tools/monitor/fcu_probe.py                         # the url in ugv_fcu's fcu.yaml (Ethernet)
    python3 ugv/tools/monitor/fcu_probe.py --url usb               # the first flight controller on USB
    python3 ugv/tools/monitor/fcu_probe.py --url /dev/ttyACM0
    python3 ugv/tools/monitor/fcu_probe.py --url udpin:0.0.0.0:14550 --seconds 20
    python3 ugv/tools/monitor/fcu_probe.py --relay udpout:127.0.0.1:14550   # keep QGC alive
    sudo python3 ugv/tools/monitor/fcu_probe.py --find             # who sends MAVLink on the wire, at any address

--find is for a V6X on Ethernet that says nothing: it reads every wired port raw (root), so it sees the V6X's
packets even when this machine has no address on its network, and says the address and the port it uses.

Needs only pymavlink (`pip install pymavlink`). Uses the same link and the same
conversions as ugv_fcu/fcu_node.py, so what it prints is exactly what ROS gets:
attitude in ENU (yaw 90 = facing north), acceleration in FLU (+9.8 on z at rest).

Prints once a second, then a verdict. Exit status 0 only if heartbeat, IMU and
GNSS all arrived — so it doubles as a bring-up check in a script.
"""

from __future__ import annotations

import argparse
import glob
import ipaddress
import math
import os
import re
import socket
import struct
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_FCU = os.path.join(_HERE, "..", "..", "src", "high_level", "sensing", "ugv_fcu")
sys.path.insert(0, _FCU)
# ugv_fcu (and pymavlink) are imported in main(), after --find: that one needs neither.

DEFAULT_URL = "eth:10.41.10.2:14540"


def config_url() -> str:
    """The url in ugv_fcu's config/fcu.yaml: what the stack uses."""
    try:
        with open(os.path.join(_FCU, "config", "fcu.yaml")) as f:
            m = re.search(r"^\s*url:\s*(\S+)", f.read(), re.M)
        return m.group(1) if m else DEFAULT_URL
    except OSError:
        return DEFAULT_URL


def find_fcu() -> str:
    """The by-id path of anything that looks like a flight controller."""
    for pattern in ("*PX4*", "*ArduPilot*", "*CUAV*", "*Pixhawk*", "*FMU*"):
        hits = sorted(glob.glob(f"/dev/serial/by-id/{pattern}"))
        if hits:
            return hits[0]
    acm = sorted(glob.glob("/dev/ttyACM*"))
    return acm[0] if acm else ""


def _mavlink_header(p: bytes):
    """(sysid, compid, msgid) if the UDP payload p is exactly one MAVLink packet, else None."""
    if len(p) >= 12 and p[0] == 0xFD:                       # MAVLink 2
        if len(p) == 12 + p[1] + (13 if p[2] & 0x01 else 0):
            return p[5], p[6], p[7] | p[8] << 8 | p[9] << 16
    elif len(p) >= 8 and p[0] == 0xFE and len(p) == 8 + p[1]:  # MAVLink 1
        return p[3], p[4], p[5]
    return None


def find_on_the_wire(seconds: float, url: str) -> int:
    """Every MAVLink sender on this machine's ports (not lo), whatever its address: raw sockets, root."""
    try:
        sock = socket.socket(socket.AF_PACKET, socket.SOCK_DGRAM, socket.htons(0x0800))   # IPv4, no Ethernet header
    except PermissionError:
        print("--find reads the ports raw: run it as root (fcu.sh --find does)")
        return 2
    sock.settimeout(0.2)
    print(f"listening on every port for MAVLink, {seconds:.0f} s ...")
    seen = {}
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            ip, (ifname, _, pkttype, _, mac) = sock.recvfrom(65535)
        except socket.timeout:
            continue
        if ifname == "lo" or pkttype == socket.PACKET_OUTGOING or len(ip) < 28 or ip[0] >> 4 != 4 or ip[9] != 17:
            continue
        ihl = (ip[0] & 0x0F) * 4
        sport, dport = struct.unpack("!HH", ip[ihl:ihl + 4])
        head = _mavlink_header(ip[ihl + 8:])
        if head is None:
            continue
        key = (socket.inet_ntoa(ip[12:16]), sport, socket.inet_ntoa(ip[16:20]), dport, ifname)
        e = seen.setdefault(key, {"n": 0, "who": set(), "autopilot": False, "mac": mac.hex(":")})
        e["n"] += 1
        e["who"].add(head[:2])
        e["autopilot"] |= head[1] == 1 and head[2] == 0          # a heartbeat from component 1
    if not seen:
        print("no MAVLink on any port. The V6X's power and its Ethernet cable to the switch (its port's LED);")
        print("  the switch; then MAVLink on its Ethernet port at all (PX4: MAV_2_CONFIG 1000).")
        return 1
    want = tuple(url[4:].split(":")[:2]) if url.startswith("eth:") else ()
    for (src, sport, dst, dport, ifname), e in sorted(seen.items(), key=lambda kv: -kv[1]["n"]):
        who = ", ".join(f"sys {s} comp {c}" for s, c in sorted(e["who"]))
        tag = "  <- an autopilot (heartbeat from component 1)" if e["autopilot"] else ""
        print(f"  {src}:{sport} -> {dst}:{dport} on {ifname} (mac {e['mac']}): {e['n']} packets, {who}{tag}")
        if not e["autopilot"]:
            continue
        net = ipaddress.IPv4Network(f"{src}/24", strict=False)
        here = _local_address_for(src)
        if here is None:
            print(f"      this machine has NO address on {net}: ./scripts/run/module/fcu.sh --setup-net {src}")
        else:
            print(f"      this machine is {here} on {net}: fine")
        if want != (src, str(sport)):
            print(f"      ugv_fcu looks for {url}: say eth:{src}:{sport} (fcu.yaml's url, or fcu.sh --url)")
    return 0


def _local_address_for(ip: str):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, 9))
        src = s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()
    return src if ipaddress.IPv4Address(src) in ipaddress.IPv4Network(f"{ip}/24", strict=False) else None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="",
                    help="eth:<ip>:<port>, a serial device, 'usb', or a pymavlink URL (default: fcu.yaml's url)")
    ap.add_argument("--relay", default="", help="also relay to a GCS, e.g. udpout:127.0.0.1:14550")
    ap.add_argument("--seconds", type=float, default=10.0, help="how long to listen")
    ap.add_argument("--imu-hz", type=float, default=100.0)
    ap.add_argument("--gps-hz", type=float, default=10.0)
    ap.add_argument("--find", action="store_true", help="who sends MAVLink on the wire (root)")
    args = ap.parse_args()

    if args.find:
        return find_on_the_wire(args.seconds, args.url or config_url())

    from ugv_fcu import conversions as cv
    from ugv_fcu.link import FcuLink

    url = args.url or config_url()
    if url == "usb":
        url = find_fcu()
        if not url:
            print("no flight controller on USB: nothing under /dev/serial/by-id, no /dev/ttyACM*")
            print("  lsusb | grep -i -E 'px4|cuav|ardupilot'   — is it enumerated at all?")
            return 2

    link = FcuLink(url, gcs_url=args.relay,
                   streams_hz={"HIGHRES_IMU": args.imu_hz, "ATTITUDE_QUATERNION": args.imu_hz,
                               "GPS_RAW_INT": args.gps_hz, "GLOBAL_POSITION_INT": args.gps_hz,
                               "SYS_STATUS": 2.0},
                   log=lambda s: print(f"[link] {s}"))
    if not link.open() and "in use" in link.last_error:
        print("the stack's ugv_fcu has the V6X (one program at a time on its port). What it sees:")
        print("  docker exec -u ugv <the stack's container> ... ros2 topic echo /diagnostics, or stop the stack first")
        return 3
    print(f"listening on {url} for {args.seconds:.0f} s ...")

    att = acc = gyr = None
    fix: cv.GnssFix | None = None
    seen_hb = seen_imu = seen_gps = False
    t_end = time.monotonic() + args.seconds
    next_print = time.monotonic() + 1.0
    try:
        while time.monotonic() < t_end:
            for m in link.poll(0.05):
                t = m.get_type()
                if t == "HEARTBEAT" and link.target_system:
                    seen_hb = True
                elif t == "ATTITUDE_QUATERNION":
                    att = cv.attitude_ned_frd_to_enu_flu((m.q1, m.q2, m.q3, m.q4))
                elif t == "HIGHRES_IMU":
                    acc, gyr = cv.imu_from_highres(m.xacc, m.yacc, m.zacc, m.xgyro, m.ygyro, m.zgyro)
                    seen_imu = True
                elif t in ("SCALED_IMU", "RAW_IMU") and acc is None:
                    acc, gyr = cv.imu_from_scaled(m.xacc, m.yacc, m.zacc, m.xgyro, m.ygyro, m.zgyro)
                    seen_imu = True
                elif t == "GPS_RAW_INT":
                    fix = cv.gnss_from_gps_raw(
                        m.fix_type, m.lat, m.lon, m.alt, m.eph, m.epv, m.satellites_visible,
                        alt_ellipsoid_mm=getattr(m, "alt_ellipsoid", 0),
                        h_acc_mm=getattr(m, "h_acc", 0), v_acc_mm=getattr(m, "v_acc", 0))
                    seen_gps = True

            if time.monotonic() >= next_print:
                next_print += 1.0
                r = link.rates()
                line = [f"hb {'yes' if link.connected else 'NO '}",
                        f"imu {r.get('HIGHRES_IMU', r.get('SCALED_IMU', 0.0)):5.1f} Hz",
                        f"att {r.get('ATTITUDE_QUATERNION', 0.0):5.1f} Hz",
                        f"gps {r.get('GPS_RAW_INT', 0.0):4.1f} Hz"]
                if att is not None:
                    roll, pitch, yaw = (math.degrees(a) for a in cv.euler_from_quat(att))
                    line.append(f"rpy_enu {roll:6.1f} {pitch:6.1f} {yaw:6.1f}")
                if acc is not None:
                    line.append(f"acc_flu {acc[0]:5.2f} {acc[1]:5.2f} {acc[2]:5.2f}")
                if fix is not None:
                    sig = f"{fix.sigma_h:.1f}m" if fix.sigma_h is not None else "?"
                    line.append(f"{cv.fix_type_name(fix.fix_type)} {fix.satellites}sat "
                                f"{fix.latitude:.7f},{fix.longitude:.7f} ±{sig}")
                print(" | ".join(line), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        rates = link.rates()
        why = link.problem()
        link.shutdown()

    print()
    print(f"autopilot     {link.autopilot or '?'} ({link.vehicle_type or '?'}), mode {link.mode or '?'}, "
          f"{'ARMED' if link.armed else 'disarmed'}")
    top = sorted(rates.items(), key=lambda kv: -kv[1])[:12]
    print("streams       " + ", ".join(f"{k} {v:.0f}" for k, v in top))
    verdict = {"heartbeat": seen_hb, "IMU": seen_imu, "GNSS message": seen_gps}
    for k, v in verdict.items():
        print(f"{k:13s} {'ok' if v else 'MISSING'}")
    if not seen_hb:
        print(f"              why: {why or 'no heartbeat'}")
        if url.startswith("eth:") and find_fcu():
            print(f"              a flight controller is on USB too: --url usb")
    if fix is not None and fix.status == cv.STATUS_NO_FIX:
        print("              GNSS answers but has no fix — indoors that is the sky, not a fault")
    if acc is not None and abs(acc[2] - cv.GRAVITY) > 1.5:
        print(f"              acc_z = {acc[2]:.2f}, not ~9.8: the vehicle is moving, tilted, or "
              "the board orientation parameter is wrong")
    return 0 if all(verdict.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
