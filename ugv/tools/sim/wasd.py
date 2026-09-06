#!/usr/bin/env python3
"""Drive with WASD.

    W / S     forward, back
    A / D     turn left, right
    SPACE     stop now
    Q / E     slower, faster
    Ctrl-C    quit, having published a zero first

Publishes geometry_msgs/Twist on /cmd_vel CONTINUOUSLY at 10 Hz, zeros
included, exactly as the tablet console does — because the firmware brakes and
latches after UGV_CMD_TIMEOUT_MS of silence, and to it silence means the
operator is gone rather than "hold still". The simulator does not enforce that,
but a teleop that behaves differently against the simulator than against the
vehicle teaches the wrong habit.

Keys are read raw, one at a time, with no Enter — the terminal is put in
cbreak mode and restored on the way out, including when the way out is an
exception.
"""
import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

HELP = """
  W / S   forward / back        SPACE  stop
  A / D   left / right          Q / E  slower / faster
  Ctrl-C  quit
"""


class Wasd(Node):
    def __init__(self):
        super().__init__("wasd")
        self.declare_parameter("max_speed", 1.5)      # m/s at full stick
        self.declare_parameter("max_turn", 1.0)       # rad/s
        self.declare_parameter("topic", "/cmd_vel")

        self.vmax = float(self.get_parameter("max_speed").value)
        self.wmax = float(self.get_parameter("max_turn").value)
        self.scale = 0.5
        self.v = 0.0
        self.w = 0.0

        self.pub = self.create_publisher(
            Twist, self.get_parameter("topic").value, 10)
        self.create_timer(0.1, self.tick)             # 10 Hz, always

    def key(self, c):
        if c in ("w", "W"):
            self.v = self.vmax * self.scale
        elif c in ("s", "S"):
            self.v = -self.vmax * self.scale
        elif c in ("a", "A"):
            self.w = self.wmax * self.scale
        elif c in ("d", "D"):
            self.w = -self.wmax * self.scale
        elif c == " ":
            self.v = self.w = 0.0
        elif c in ("e", "E"):
            self.scale = min(1.0, self.scale + 0.1)
        elif c in ("q", "Q"):
            self.scale = max(0.1, self.scale - 0.1)

    def tick(self):
        # Decay towards zero, so a key press is a nudge rather than a latch.
        # Holding a key repeats it faster than this decays, which gives
        # continuous motion while held and a stop when released — without the
        # key-up events a raw terminal does not deliver.
        self.v *= 0.82
        self.w *= 0.82
        if abs(self.v) < 0.02:
            self.v = 0.0
        if abs(self.w) < 0.02:
            self.w = 0.0

        m = Twist()
        m.linear.x = self.v
        m.angular.z = self.w
        self.pub.publish(m)

        sys.stdout.write(
            f"\r  v {self.v:+5.2f} m/s   w {self.w:+5.2f} rad/s   "
            f"scale {self.scale:.1f}   ")
        sys.stdout.flush()


def main():
    rclpy.init()
    node = Wasd()
    print(HELP)

    fd = sys.stdin.fileno()
    isatty = os.isatty(fd)
    old = termios.tcgetattr(fd) if isatty else None
    try:
        if isatty:
            tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if isatty and select.select([sys.stdin], [], [], 0)[0]:
                node.key(sys.stdin.read(1))
    except KeyboardInterrupt:
        pass
    finally:
        if isatty:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        # Leave it stopped, explicitly. Relying on the watchdog to notice would
        # also work, and would latch the e-stop on every exit.
        try:
            node.pub.publish(Twist())
        except Exception:                              # noqa: BLE001
            pass
        print()


if __name__ == "__main__":
    main()
