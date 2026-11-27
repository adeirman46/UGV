#!/usr/bin/env python3
"""Is the flight controller talking, and what is it saying? No ROS needed.

    python3 ugv/tools/monitor/fcu_probe.py                         # USB, auto-detect
    python3 ugv/tools/monitor/fcu_probe.py --url /dev/ttyACM0
    python3 ugv/tools/monitor/fcu_probe.py --url udpin:0.0.0.0:14550 --seconds 20
    python3 ugv/tools/monitor/fcu_probe.py --relay udpout:127.0.0.1:14550   # keep QGC alive

Needs only pymavlink (`pip install pymavlink`). Uses the same link and the same
conversions as ugv_fcu/fcu_node.py, so what it prints is exactly what ROS gets:
attitude in ENU (yaw 90 = facing north), acceleration in FLU (+9.8 on z at rest).

Prints once a second, then a verdict. Exit status 0 only if heartbeat, IMU and
GNSS all arrived — so it doubles as a bring-up check in a script.
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "sensing", "ugv_fcu"))

from ugv_fcu import conversions as cv  # noqa: E402
from ugv_fcu.link import FcuLink  # noqa: E402


def find_fcu() -> str:
    """The by-id path of anything that looks like a flight controller."""
    for pattern in ("*PX4*", "*ArduPilot*", "*CUAV*", "*Pixhawk*", "*FMU*"):
        hits = sorted(glob.glob(f"/dev/serial/by-id/{pattern}"))
        if hits:
            return hits[0]
    acm = sorted(glob.glob("/dev/ttyACM*"))
    return acm[0] if acm else ""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="", help="serial device or pymavlink URL (default: auto-detect USB)")
    ap.add_argument("--relay", default="", help="also relay to a GCS, e.g. udpout:127.0.0.1:14550")
    ap.add_argument("--seconds", type=float, default=10.0, help="how long to listen")
    ap.add_argument("--imu-hz", type=float, default=100.0)
    ap.add_argument("--gps-hz", type=float, default=10.0)
    args = ap.parse_args()

    url = args.url or find_fcu()
    if not url:
        print("no flight controller found: nothing under /dev/serial/by-id, no /dev/ttyACM*")
        print("  lsusb | grep -i -E 'px4|cuav|ardupilot'   — is it enumerated at all?")
        return 2

    link = FcuLink(url, gcs_url=args.relay,
                   streams_hz={"HIGHRES_IMU": args.imu_hz, "ATTITUDE_QUATERNION": args.imu_hz,
                               "GPS_RAW_INT": args.gps_hz, "GLOBAL_POSITION_INT": args.gps_hz,
                               "SYS_STATUS": 2.0},
                   log=lambda s: print(f"[link] {s}"))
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
        link.shutdown()

    print()
    print(f"autopilot     {link.autopilot or '?'} ({link.vehicle_type or '?'}), mode {link.mode or '?'}, "
          f"{'ARMED' if link.armed else 'disarmed'}")
    top = sorted(rates.items(), key=lambda kv: -kv[1])[:12]
    print("streams       " + ", ".join(f"{k} {v:.0f}" for k, v in top))
    verdict = {"heartbeat": seen_hb, "IMU": seen_imu, "GNSS message": seen_gps}
    for k, v in verdict.items():
        print(f"{k:13s} {'ok' if v else 'MISSING'}")
    if fix is not None and fix.status == cv.STATUS_NO_FIX:
        print("              GNSS answers but has no fix — indoors that is the sky, not a fault")
    if acc is not None and abs(acc[2] - cv.GRAVITY) > 1.5:
        print(f"              acc_z = {acc[2]:.2f}, not ~9.8: the vehicle is moving, tilted, or "
              "the board orientation parameter is wrong")
    return 0 if all(verdict.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
