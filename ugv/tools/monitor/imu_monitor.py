#!/usr/bin/env python3
"""The IMU's numbers, one line per sample, in the terminal.

    ./scripts/run/module/imu.sh --no-gui

The same columns the bring-up firmware used to print, taken from the ROS 2 topic
instead — so the vehicle keeps its flight firmware and nothing has to be
reflashed to look at a sensor.

    [   44018] a  -0.096   7.887  -5.842  |a| 9.81  g   0.00   0.00   0.00   q  0.374 ...

`|a|` is the one to watch. At rest it must read 9.81; anything else is a
scale-factor error, invisible in every other reading, that silently scales every
acceleration the filter integrates.
"""

import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402

GOOD, WARN, BAD, DIM, OFF = "\033[32m", "\033[33m", "\033[31m", "\033[2m", "\033[0m"


def main():
    reader = stream.BoardReader("ugv_imu_monitor")
    reader.start()
    print(f"{DIM}  waiting for /ugv/imu/data …{OFF}")

    last = None
    quiet = False
    started = time.monotonic()
    header_every = 20
    n = 0
    try:
        while True:
            time.sleep(0.05)
            imu, _gns, fus, sta = reader.snapshot()

            # Say it ONCE, on the transition. Repeating it every 50 ms fills a
            # terminal, and fills a log file with megabytes of the same line.
            # Not before the grace period: at t=0 nothing has arrived yet, and
            # announcing NO DATA for a sensor that is simply still connecting
            # teaches people to ignore the message that matters.
            if reader.silent_for() > 3.0 and time.monotonic() - started > 3.0:
                if not quiet:
                    print(f"{BAD}  NO DATA{OFF} — nothing on /ugv/imu/data. "
                          f"Is the board connected?")
                    quiet = True
                continue
            if quiet:
                print(f"{GOOD}  data again{OFF}")
                quiet = False
                n = 0                 # reprint the header

            stamp = imu.get("stamp_ms")
            if stamp is None or stamp == last:
                continue          # only print when a NEW sample arrives
            last = stamp

            ax = stream.num(imu, "ax", 0.0)
            ay = stream.num(imu, "ay", 0.0)
            az = stream.num(imu, "az", 0.0)
            g = math.sqrt(ax * ax + ay * ay + az * az)
            gx = math.degrees(stream.num(imu, "gx", 0.0))
            gy = math.degrees(stream.num(imu, "gy", 0.0))
            gz = math.degrees(stream.num(imu, "gz", 0.0))

            if n % header_every == 0:
                print(f"{DIM}  {'stamp':>10}  {'accel x':>8}{'y':>8}{'z':>8}"
                      f"  {'|a|':>6}  {'gyro x':>8}{'y':>8}{'z':>8}"
                      f"   {'quaternion':>26}   filter{OFF}")
            n += 1

            gcol = GOOD if 9.4 < g < 10.2 else BAD
            filt = sta.get("filter", "—") or "—"
            fcol = GOOD if filt == "running" else WARN

            qw = stream.num(imu, "qw")
            quat = ("  ".join(f"{stream.num(imu, k, 0.0):+.3f}"
                              for k in ("qw", "qx", "qy", "qz"))
                    if qw is not None else "        (none)        ")

            print(f"  {int(stamp):>10}  {ax:8.3f}{ay:8.3f}{az:8.3f}"
                  f"  {gcol}{g:6.2f}{OFF}  {gx:8.2f}{gy:8.2f}{gz:8.2f}"
                  f"   {quat}   {fcol}{filt}{OFF}")
    except KeyboardInterrupt:
        return 130
    finally:
        reader.stop()


if __name__ == "__main__":
    sys.exit(main())
