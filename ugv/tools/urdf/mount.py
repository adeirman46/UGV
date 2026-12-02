#!/usr/bin/env python3
"""Where the sensors are, from the URDF — for scripts that need the numbers.

    python3 ugv/tools/urdf/mount.py report         every sensor, the vehicle's extent, what follows
    python3 ugv/tools/urdf/mount.py tf livox_frame "x y z qx qy qz qw" of base_link -> that frame
    python3 ugv/tools/urdf/mount.py lio-bridge     two such lines: odom -> camera_init, body -> base_link
    python3 ugv/tools/urdf/mount.py blind          FAST-LIO2's preprocess.blind for this mount

fastlio2.sh builds FAST-LIO2's TF bridge from `lio-bridge`, so the upside-down
LiDAR on the rear hoop is described once, in ugv.urdf.xacro. Needs xacro (the
container has it).
"""

from __future__ import annotations

import argparse
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "mapping", "ugv_terrain"))

from ugv_terrain.urdf_geometry import VehicleGeometry, describe, quaternion  # noqa: E402


def _line(T) -> str:
    q = quaternion(T[:3, :3])
    return " ".join(f"{v:.6f}" for v in (*T[:3, 3], *q))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("report", "tf", "lio-bridge", "blind"))
    ap.add_argument("frame", nargs="?", default="livox_frame")
    ap.add_argument("--urdf", default=None, help="a .xacro or .urdf (default: ugv_description's)")
    args = ap.parse_args()
    g = VehicleGeometry.from_xacro(args.urdf)
    if args.what == "report":
        print(describe(g))
    elif args.what == "tf":
        print(_line(g.T(args.frame)))
    elif args.what == "lio-bridge":
        for xyz, q in g.lio_bridge():
            print(" ".join(f"{v:.6f}" for v in (*xyz, *q)))
    else:
        print(f"{g.lidar_blind():.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
