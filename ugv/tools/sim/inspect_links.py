#!/usr/bin/env python3
"""What does each link actually have — collision, visual, inertia?

A link with a visual and no collision is drawn and passed through. A link with
collision and no inertial is, to gz, massless: it takes part in contacts and
then behaves unpredictably. Both look fine in a URDF and neither says anything
at run time, so this prints the three counts side by side.

    xacro sensors.gazebo.xacro use_meshes:=true > /tmp/u.urdf
    inspect_links.py /tmp/u.urdf
"""
import re
import sys


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/u.urdf"
    s = open(path).read()
    print("  %-30s %9s %7s %9s" % ("link", "collision", "visual", "inertial"))
    for m in re.finditer(r'<link name="([^"]+)">(.*?)</link>', s, re.S):
        name, body = m.group(1), m.group(2)
        print("  %-30s %9d %7d %9d" % (
            name,
            body.count("<collision"),
            body.count("<visual"),
            body.count("<inertial")))


if __name__ == "__main__":
    main()
