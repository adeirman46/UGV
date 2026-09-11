#!/usr/bin/env python3
"""The receiver's fixes, one line per update, in the terminal.

    ./scripts/run/module/gps.sh --no-gui

    05:13:22.00   -6.9147832   107.6098201    768.4m    33  GPS       1.15 m

INDOORS YOU WILL SEE sats=0 AND q=0. That is not a fault — it is the antenna
having no sky view. The receiver is answering; only the sky is missing.

`acc` is the receiver's own estimate of its horizontal error. It is the number
to believe over `sats`: a fix with many satellites low on the horizon can be far
worse than one with fewer overhead.
"""

import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402

GOOD, WARN, BAD, DIM, OFF = "\033[32m", "\033[33m", "\033[31m", "\033[2m", "\033[0m"

QUALITY = {0: "none", 1: "GPS", 2: "DGPS", 4: "RTK FIX", 5: "RTK flt"}


def main():
    reader = stream.BoardReader("ugv_gnss_monitor")
    reader.start()
    print(f"{DIM}  waiting for /ugv/gnss/fix …{OFF}")

    last = None
    quiet = False
    started = time.monotonic()
    n = 0
    try:
        while True:
            time.sleep(0.1)
            _imu, gns, _fus, sta = reader.snapshot()

            # Say it ONCE, on the transition; see imu_monitor.py.
            # See imu_monitor.py: not before the grace period.
            if reader.silent_for() > 5.0 and time.monotonic() - started > 5.0:
                if not quiet:
                    print(f"{BAD}  NO DATA{OFF} — nothing on /ugv/gnss/fix.")
                    quiet = True
                continue
            if quiet:
                print(f"{GOOD}  data again{OFF}")
                quiet = False
                n = 0

            # The fix carries a UTC string, not a millisecond stamp. Print on
            # a new one; fall back to the position itself when the receiver has
            # no time yet, which is exactly the cold-start case.
            stamp = gns.get("utc") or ""
            key = (stamp, gns.get("lat"), gns.get("lon"), sta.get("gnss_quality"))
            if key == last:
                continue
            last = key

            lat = stream.num(gns, "lat")
            lon = stream.num(gns, "lon")
            alt = stream.num(gns, "alt", 0.0)
            sats = int(stream.num(gns, "sats", 0) or 0)
            qual = int(stream.num(gns, "quality", 0) or 0)
            acc = stream.num(gns, "accuracy")

            if n % 20 == 0:
                print(f"{DIM}  {'utc':>20}  {'latitude':>13} {'longitude':>13}"
                      f" {'alt':>9}  {'sats':>4}  {'quality':<8} {'acc':>8}{OFF}")
            n += 1

            # No sky view: say so plainly rather than printing zeros as if they
            # were a position.
            if lat is None or (lat == 0.0 and lon == 0.0):
                print(f"  {stamp or '—':>20}  {WARN}no fix yet{OFF} — "
                      f"sats {sats}, needs sky view (outdoors, ~30 s cold start)")
                continue

            qcol = GOOD if qual in (4, 5) else (WARN if qual else BAD)
            scol = GOOD if sats >= 8 else (WARN if sats >= 4 else BAD)
            acc_s = f"{acc:.2f} m" if acc is not None else "—"

            print(f"  {stamp or '—':>20}  {lat:13.7f} {lon:13.7f} {alt:8.1f}m"
                  f"  {scol}{sats:>4}{OFF}  {qcol}{QUALITY.get(qual, str(qual)):<8}{OFF}"
                  f" {acc_s:>8}")
    except KeyboardInterrupt:
        return 130
    finally:
        reader.stop()


if __name__ == "__main__":
    sys.exit(main())
