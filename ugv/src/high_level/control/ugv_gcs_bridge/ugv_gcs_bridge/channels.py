"""The Android GCS's RC channels -> what the Teensy and the V6X are told. Pure: no ROS, no sockets.

Ported from the Raspberry Pi's listener.py, which this DGX replaces. The
arithmetic is THE SAME, deliberately — floor division, gear rules and all —
because the Teensy firmware and the operators' hands were tuned against it.
test/test_channels.py runs a verbatim copy of the Pi's code against this one
over every edge it has. What changed is around it, in gcs_bridge_node.py:
silence from the GCS now STOPS the vehicle instead of repeating the last
throttle forever.

Wire formats (unchanged):

  GCS -> DGX, UDP 4210   "V|ch1,ch2,...,ch12"   PWM 1000..2000, virtual sticks
                         "R|ch1,..."            the physical RC, logged only
  DGX -> Teensy, UDP     "G:D|T:40|S:-12|P:90.0|Ti:90.0|F:0|C:0"
  DGX -> V6X, MAVLink    MANUAL_CONTROL x = z = throttle*10, y = r = steering*10

Channel map (1-based, as the GCS numbers them):
  ch1 steering (drive)   ch2 throttle   ch4 pivot steering (turn in place)
  ch5 tilt   ch6 pan   ch7 gear (<1250 R, >1750 D, else N)   ch8 fire   ch9 camera
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import List, Optional, Tuple

NEUTRAL = 1500


@dataclass(frozen=True)
class DriveCommand:
    gear: str = "N"           # P = pivot (turn in place), R, N, D
    throttle: int = 0         # -100..100, AFTER the gear rules (R is negative)
    steering: int = 0         # -100..100; + is whatever ch1 > 1500 means on the GCS
    pan_deg: float = 90.0
    tilt_deg: float = 90.0
    fire: bool = False
    camera: int = 0

    def teensy_packet(self) -> bytes:
        return (f"G:{self.gear}|T:{self.throttle}|S:{self.steering}|P:{self.pan_deg:.1f}"
                f"|Ti:{self.tilt_deg:.1f}|F:{int(self.fire)}|C:{self.camera}").encode("utf-8")

    def manual_control(self) -> Tuple[int, int, int, int]:
        """(x, y, z, r) for MAVLink MANUAL_CONTROL, exactly as listener.py sent them."""
        t = max(-1000, min(1000, int(self.throttle * 10)))
        s = max(-1000, min(1000, int(self.steering * 10)))
        return t, s, t, s

    def stopped(self) -> "DriveCommand":
        """Same turret pose, no motion, no firing. What silence and e-stop mean.

        The turret HOLDS where it is rather than snapping to centre: a camera
        that swings on every dropped packet is its own hazard. The trigger does
        not hold."""
        return replace(self, gear="N", throttle=0, steering=0, fire=False)


def parse_packet(text: str) -> Optional[Tuple[str, List[int]]]:
    """'V|1500,1500,...' -> ('V', [1500, ...]). None for anything else."""
    text = text.strip()
    if len(text) < 2 or text[1] != "|" or text[0] not in "VR":
        return None
    try:
        values = [int(v) for v in text[2:].split(",") if v.strip() != ""]
    except ValueError:
        return None
    return text[0], values


def map_channels(pwm: List[int], prev: DriveCommand) -> Optional[DriveCommand]:
    """Nine or more PWM values -> the command. None if there are too few.

    `prev` matters for exactly one rule: pivot (P) is sticky while the drive
    stick is centred and the gear switch sits exactly at 1500.
    """
    if len(pwm) < 9:
        return None
    ch1_steer, ch2_throttle, _ch3, ch4_pivot, ch5_tilt, ch6_pan, ch7_gear, ch8_fire, ch9_cam = pwm[:9]

    if ch7_gear < 1250:
        gear = "R"
    elif ch7_gear > 1750:
        gear = "D"
    else:
        gear = "N"
    if ch4_pivot != NEUTRAL or (ch1_steer == NEUTRAL and prev.gear == "P" and ch7_gear == NEUTRAL):
        gear = "P"

    # Floor division, as the Pi did: (1499 - 1500) // 5 == -1, (1501 - 1500) // 5 == 0.
    throttle = (ch2_throttle - NEUTRAL) // 5
    steering = (ch4_pivot - NEUTRAL) // 5 if gear == "P" else (ch1_steer - NEUTRAL) // 5

    if gear in ("P", "N"):
        actual = 0
    elif gear == "R":
        actual = -abs(throttle) if throttle != 0 else 0
    else:  # D
        actual = throttle

    return DriveCommand(
        gear=gear, throttle=actual, steering=steering,
        pan_deg=max(0.0, min(180.0, (ch6_pan - 1000) * 180.0 / 1000.0)),
        tilt_deg=max(0.0, min(180.0, (ch5_tilt - 1000) * 180.0 / 1000.0)),
        fire=ch8_fire > 1500,
        camera=1 if ch9_cam > 1500 else 0,
    )


def from_twist(v: float, w: float, prev: DriveCommand, full_speed_m_s: float,
               full_yaw_rate_rad_s: float, pivot_below_m_s: float = 0.05,
               steering_right_positive: bool = True) -> DriveCommand:
    """A ROS Twist (/cmd_vel: m/s forward, rad/s counter-clockwise) -> the same command.

    Linear in both: full_speed_m_s is throttle 100, full_yaw_rate_rad_s is
    steering 100. Neither is known until measured on the vehicle — drive at a
    fixed throttle, time it, and set them; until then gcs_bridge.yaml keeps
    this input OFF. Nearly-zero speed with a turn rate is a pivot (P), which is
    how the operator turns in place too. Never fires; the turret holds.
    """
    thr = int(round(100.0 * v / full_speed_m_s)) if full_speed_m_s > 0 else 0
    steer = int(round(100.0 * w / full_yaw_rate_rad_s)) if full_yaw_rate_rad_s > 0 else 0
    if steering_right_positive:
        steer = -steer              # ROS: +w turns LEFT
    thr = max(-100, min(100, thr))
    steer = max(-100, min(100, steer))
    if abs(v) < pivot_below_m_s:
        gear, thr = ("P", 0) if steer != 0 else ("N", 0)
    elif thr >= 0:
        gear = "D"
    else:
        gear = "R"
    return replace(prev, gear=gear, throttle=thr, steering=steer, fire=False)
