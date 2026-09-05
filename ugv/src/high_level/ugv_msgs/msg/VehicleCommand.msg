# One velocity setpoint, as the low-level board will receive it.
#
# The bridge normally builds this from /cmd_vel, so most of the stack never sees
# this type. It is published on /ugv/command_echo so that what was actually sent
# down the wire — after limiting, after mode arbitration — is recordable in a bag
# and comparable against what Nav2 asked for. "The planner commanded X" and "the
# vehicle was commanded X" are different claims, and after an incident the
# difference is the whole investigation.

std_msgs/Header header

uint8 MODE_IDLE=0
uint8 MODE_MANUAL=1           # teleop: radio or gamepad
uint8 MODE_AUTO=2             # the autonomy stack has the vehicle
uint8 MODE_HOLD=3             # actively hold position
uint8   mode

float32 linear_mps            # + forward
float32 angular_rps           # + LEFT (REP-103)
uint16  sequence              # echoed in the board's acknowledgement
