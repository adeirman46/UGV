#!/usr/bin/env bash
# Drive the vehicle by hand.
#
#   ./scripts/run/operate/teleop.sh              WASD
#   TWIST_KB=1 ./scripts/run/operate/teleop.sh   the old u/i/o layout          keyboard
#   ./scripts/run/operate/teleop.sh --joy    gamepad
#
# Phase 0 of the plan (docs/semantic_navigation.md): nothing autonomous should
# be attempted before a human can drive it and stop it.
#
# The e-stop is separate and always available:
#   ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
#   ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: false}"   # release
#
# Whatever consumes /cmd_vel must stop on silence: the simulator's drive does,
# ugv_gcs_bridge (accept_cmd_vel) does after 0.5 s, and the plan's V6X path
# holds after ~0.5 s without a command. So closing this window stops it — a host
# that crashes and a window that is closed look identical from the vehicle.
#
# Releasing an e-stop does not re-arm the vehicle. It clears the latch, and
# motion resumes only when a fresh command arrives.
# ── Load the shared library ─────────────────────────────────────────────────
# Resolved ABSOLUTELY, so this works from any working directory, and FATAL on
# failure — because `set -euo pipefail` lives inside common.sh. A source that
# quietly fails therefore leaves the script running with no error handling AND no
# helpers, which is how one missing file turns into a cascade of "command not
# found" and finally an stty on an empty device name. Fail here, loudly, once.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

source_ros

if [ "${1:-}" = "--joy" ]; then
  ros2 pkg prefix teleop_twist_joy >/dev/null 2>&1 \
    || die "teleop_twist_joy is not installed (it is in the 'full' image profile)"
  heading "gamepad teleop"
  exec ros2 launch teleop_twist_joy teleop-launch.py joy_config:='xbox'
fi

ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1 \
  || die "teleop_twist_keyboard is not installed (it is in the 'full' image profile)"
heading "keyboard teleop — this window must keep focus"
step "closing this window stops the vehicle (300 ms command timeout)"
# WASD by default. teleop_twist_keyboard's layout is a numeric keypad grid
# (u i o / j k l) that nobody who has played a game will guess, and this is a
# vehicle people drive rather than a manipulator people jog.
#
# --twist-keyboard keeps the old one, for anyone who prefers it.
if [ "${TWIST_KB:-0}" = "1" ]; then
  exec ros2 run teleop_twist_keyboard teleop_twist_keyboard
fi
exec python3 "${UGV_PROJECT}/tools/sim/wasd.py"
