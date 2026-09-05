#!/usr/bin/env python3
"""The same number, written down in more than one place, must agree.

    python3 test_geometry_consistency.py

Some numbers about this vehicle appear in several files because the things that
use them cannot share a header: the URDF is XML, Nav2's config is YAML, the
firmware's is C++. That duplication is unavoidable. What is avoidable is the
copies drifting apart.

EVERY CHECK HERE EXISTS BECAUSE THE VALUE WAS ACTUALLY WRONG AT SOME POINT:

  * the camera height was 0.699 m in the segmentation config and 0.949 m in the
    URDF, after the placeholder dimensions were replaced with measured ones.
    Nothing noticed. Every visual obstacle would have landed 25 cm nearer than
    it was.

  * the track gauge was 0.600 m in the odometry module and 1.333 m in reality.
    Yaw rate is (v_R - v_L) / gauge, so the vehicle would have believed it was
    turning 2.2x faster than it was.

  * Nav2's robot_radius was 0.55 m for a vehicle whose circumscribed radius is
    1.46 m. It would have planned through gaps it cannot fit.

None of these produces an error at runtime. They produce a vehicle that is
confidently wrong, which is the failure this file is for.
"""

import re
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[4]
URDF = ROOT / "src/high_level/description/ugv_description/urdf/ugv.urdf.xacro"
NAV2 = ROOT / "src/high_level/navigation/ugv_navigation/config/nav2.yaml"
SEG = ROOT / "src/high_level/perception/ugv_segmentation/config/segmentation.yaml"
CAN = ROOT / "src/high_level/control/ugv_can_driver/config/can.yaml"
ODOM = ROOT / "src/low_level/modules/ugv_track_odometry/include/ugv_track_odometry/track_odometry.hpp"

failures = []


def check(name, a, b, tol, why):
    ok = abs(a - b) <= tol
    print(f"  {'PASS' if ok else 'FAIL'}  {name:<34} {a:>8.3f}  vs {b:>8.3f}")
    if not ok:
        failures.append(f"{name}: {a} != {b} — {why}")


def urdf_prop(text, name):
    m = re.search(rf'name="{name}"\s+value="([\d.]+)"', text)
    if m is None:
        raise SystemExit(f"  URDF has no property {name!r}")
    return float(m.group(1))


def urdf_joint_z(text, child):
    """The z of the joint whose child is `child`.

    Comments are skipped between the child line and the origin. They were not
    before, and the whole check died with an AttributeError the first time
    somebody explained a number in the file the number lives in — which is
    exactly where an explanation belongs.
    """
    m = re.search(
        rf'child link="{child}"/>\s*(?:<!--.*?-->\s*)*<origin xyz="[^"]*?\s([-\d.]+)"',
        text, re.S)
    if m is None:
        raise SystemExit(f"  URDF has no joint with child {child!r}, "
                         f"or its <origin> is not where this expects it")
    return float(m.group(1))


def main():
    urdf = URDF.read_text()
    nav2 = yaml.safe_load(NAV2.read_text())
    seg = yaml.safe_load(SEG.read_text())
    can = yaml.safe_load(CAN.read_text())
    odom = ODOM.read_text()

    sprocket = urdf_prop(urdf, "sprocket_diameter")
    gauge = urdf_prop(urdf, "track_gauge")
    hull_l = urdf_prop(urdf, "hull_length")
    hull_w = urdf_prop(urdf, "hull_width")
    base_z = sprocket / 2.0            # base_link above the ground

    print(f"\n  URDF: hull {hull_l} x {hull_w} m, gauge {gauge} m, "
          f"base_link {base_z:.3f} m up\n")

    # ── The camera, which the ground projection uses directly ───────────────
    cam_z = urdf_joint_z(urdf, "front_camera_optical_frame")
    gp = seg["ground_projection_node"]["ros__parameters"]
    check("camera height above ground", base_z + cam_z, gp["camera_height_m"],
          0.005, "the projection puts obstacles at the wrong distance")

    m = re.search(
        r'child link="front_camera_optical_frame"/>\s*(?:<!--.*?-->\s*)*'
        r'<origin[^>]*rpy="0 ([\d.]+) 0"', urdf, re.S)
    if m is None:
        raise SystemExit("  URDF: front_camera_optical_frame has no rpy=\"0 <pitch> 0\"")
    check("camera pitch, degrees", float(m.group(1)) * 57.29578,
          abs(gp["camera_pitch_deg"]), 0.3,
          "the projection puts obstacles at the wrong distance")

    # ── The gauge, which sets yaw rate ──────────────────────────────────────
    check("track gauge, CAN driver", gauge,
          can["can_telemetry_node"]["ros__parameters"]["track_gauge_m"], 0.005,
          "wheel odometry reports the wrong turn rate")
    m = re.search(r'double track_gauge_m = ([\d.]+);', odom)
    check("track gauge, odometry module", gauge, float(m.group(1)), 0.005,
          "the on-board estimate reports the wrong turn rate")

    # ── The footprint, which decides what it fits through ───────────────────
    for scope in ("local_costmap", "global_costmap"):
        fp = eval(nav2[scope][scope]["ros__parameters"]["footprint"])
        length = max(p[0] for p in fp) - min(p[0] for p in fp)
        width = max(p[1] for p in fp) - min(p[1] for p in fp)
        ok = length >= hull_l and width >= hull_w
        print(f"  {'PASS' if ok else 'FAIL'}  {scope + ' footprint':<34} "
              f"{length:>8.3f} x {width:.3f}")
        if not ok:
            failures.append(f"{scope} footprint {length}x{width} is smaller than "
                            f"the hull {hull_l}x{hull_w} — it will plan through "
                            f"gaps it cannot fit")

    # ── The sprocket, which turns rpm into metres ───────────────────────────
    check("sprocket diameter, CAN driver", sprocket,
          can["can_telemetry_node"]["ros__parameters"]["sprocket_pitch_diameter_m"],
          0.001, "every distance is scaled wrong")
    m = re.search(r'double sprocket_pitch_diameter_m = ([\d.]+);', odom)
    check("sprocket diameter, odometry", sprocket, float(m.group(1)), 0.001,
          "every distance is scaled wrong")

    print()
    if failures:
        print(f"  {len(failures)} MISMATCH(ES):")
        for f in failures:
            print(f"    - {f}")
        return 1
    print("  all geometry agrees")
    return 0


if __name__ == "__main__":
    sys.exit(main())
