#!/usr/bin/env bash
# PX4's fixed-heading compass calibration, for a vehicle too big to turn through every orientation:
#   1. point the vehicle down a road whose bearing you know (a phone compass a few metres AWAY from the vehicle,
#      or the OSM road's bearing), away from the parked armoured vehicles and other big steel;
#   2. ./scripts/run/inspect/mag_cal.sh 108      # that true heading, degrees from north
# PX4 takes its GPS position and the world magnetic model there and sets the compass offsets so it reads that
# heading. Needs a GPS fix, the V6X disarmed. The FCU node logs the result (journalctl -u ugv-autonomy -f).
# The console does the same from the map (AUTONOMOUS: Calibrate, an arrow turned to where the vehicle points);
# the mission refuses start / resume / rth until one has held (ugv_mission/heading_cal.py, 2026-12-17).
set -euo pipefail
yaw="${1:?usage: mag_cal.sh <true heading, deg from north>}"
c="$(docker ps --format '{{.Names}}' | grep '^ugv-run-' | head -1)"
[ -n "${c}" ] || { echo "no stack running"; exit 1; }
docker exec -u ugv -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/dds/fastdds_localhost.xml \
  -e RMW_FASTRTPS_USE_QOS_FROM_XML=0 "${c}" bash -lc \
  "source /opt/ros/jazzy/setup.bash; source /workspace/ugv/install/setup.bash;
   ros2 topic pub --once -w 1 /ugv/fcu/mag_cal_yaw std_msgs/msg/Float64 '{data: ${yaw}}' >/dev/null"
echo "sent: calibrate the compass to ${yaw} deg. The V6X's answer:"
sleep 3
# ugv_fcu runs in its own detached `ros2 launch` (fcu.sh): its words are in ITS log file, not the stack's output
docker exec -u ugv "${c}" bash -c '
  pid=$(pgrep -f "[f]cu_node.py" | head -1)
  f=$(ls -t ~/.ros/log/python3_${pid}_*.log 2>/dev/null | head -1)
  [ -n "$f" ] && grep -E "compass calibration|V6X says" "$f" | tail -3 | sed -E "s/^\[[A-Z]+\] \[[0-9.]+\] \[fcu_node\]: /  /"
' || true
echo "Check: point the vehicle somewhere else and compare the app's heading with a phone compass a few metres away."
