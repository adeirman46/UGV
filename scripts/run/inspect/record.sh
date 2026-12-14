#!/usr/bin/env bash
# Record an autonomy test: the camera, the LiDAR, SAM / the VLM, the vision path and its pictures, the mission,
# the drive, the odometry, GPS and IMU, TF. For looking back at a run and for docs/autonomy's figures.
#
#   ./scripts/run/inspect/record.sh               start, in the background: records the stack that runs; when
#                                                  it restarts (restart.sh, a reboot) a new part starts by itself
#   ./scripts/run/inspect/record.sh --stop        stop: every part closed cleanly, then where they are, how big
#   ./scripts/run/inspect/record.sh --status      recording? which part, how big so far
#   --minutes N     stop by itself after N minutes (default 45)
#   --no-lidar      without the raw LiDAR scans (~5 MB/s of the ~8)
#
# Bags: outputs/bags/<date_time>/part<N>_<container>/ (MCAP, zstd), ros2 bag info / ros2 bag play to read.
# Log of the background part: ~/.cache/ugv/record/record.log
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

STATE="${HOME}/.cache/ugv/record"
MODE=start; MINUTES=45; LIDAR=1
while [ $# -gt 0 ]; do
  case "${1}" in
    --stop)     MODE=stop ;;
    --status)   MODE=status ;;
    --watch)    MODE=watch ;;            # the background part (start runs it)
    --minutes)  [ $# -ge 2 ] || die "--minutes needs a number"; MINUTES="${2}"; shift ;;
    --no-lidar) LIDAR=0 ;;
    *)          die "unknown option: ${1} (--help)" ;;
  esac
  shift
done

TOPICS=(/tf /tf_static
        /ugv/cam/front/image_raw/compressed
        /ugv/semantics/overlay/compressed /ugv/semantics/regions /ugv/semantics/vlm_debug /ugv/semantics/terrain
        /ugv/vision/path /ugv/vision/status /ugv/vision/overlay/compressed /ugv/vision/bev/compressed
        /ugv/vision/road /ugv/terrain/costmap
        /ugv/mission/status /ugv/mission/follow_path /ugv/mission/geometry /ugv/mission/route_kml
        /ugv/drive/state /ugv/drive/mode /ugv/drive/pivot /cmd_vel /cmd_vel_nav /ugv/estop
        /odometry/local /odometry/filtered /odometry/gps /ugv/gnss/fix /ugv/imu/data /ugv/fcu/velocity
        /ugv/vehicle/status)
[ "${LIDAR}" = "1" ] && TOPICS+=(/livox/lidar)

# The stack: the boot service's container (ugv-run-<its main PID>), else one running autonomy.sh.
stack() {
  local pid n
  pid="$(systemctl show -p MainPID --value ugv-autonomy 2>/dev/null || true)"
  if [ -n "${pid}" ] && [ "${pid}" != "0" ] && docker ps --format '{{.Names}}' | grep -qx "ugv-run-${pid}"; then
    echo "ugv-run-${pid}"; return 0
  fi
  for n in $(docker ps --format '{{.Names}}' | grep '^ugv-run-' || true); do
    docker inspect -f '{{join .Args " "}}' "${n}" 2>/dev/null | grep -q 'run/system/autonomy\.sh' && { echo "${n}"; return 0; }
  done
  return 1
}

recording_in() {   # recording_in <container> <session dir>: is our recorder running in it?
  docker exec "${1}" pgrep -f "[r]os2 bag record .*${2}" >/dev/null 2>&1
}

stop_in() {        # stop_in <container> <session dir>: SIGINT (the bag is closed cleanly), then wait for it
  local c="${1}" s="${2}" i
  [ -n "${c}" ] && docker ps --format '{{.Names}}' | grep -qx "${c}" || return 0
  docker exec "${c}" pkill -INT -f "[r]os2 bag record .*${s}" 2>/dev/null || true
  for i in $(seq 30); do recording_in "${c}" "${s}" || return 0; sleep 1; done
  warn "the recorder in ${c} did not stop in 30 s"
}

case "${MODE}" in
  start)
    not_root
    mkdir -p "${STATE}"
    if [ -f "${STATE}/watcher.pid" ] && kill -0 "$(cat "${STATE}/watcher.pid")" 2>/dev/null; then
      die "already recording ($(cat "${STATE}/session" 2>/dev/null)): ${BASH_SOURCE[0]} --stop first"
    fi
    stack >/dev/null || warn "no autonomy stack running yet: recording starts when it does"
    rm -f "${STATE}/stop"
    session="outputs/bags/$(date +%Y%m%d_%H%M%S)"
    echo "${session}" > "${STATE}/session"
    args=(--watch --minutes "${MINUTES}")
    [ "${LIDAR}" = "0" ] && args+=(--no-lidar)
    setsid nohup "${BASH_SOURCE[0]}" "${args[@]}" >> "${STATE}/record.log" 2>&1 < /dev/null &
    echo $! > "${STATE}/watcher.pid"
    ok "recording to ${session}/ (${#TOPICS[@]} topics; stops by itself after ${MINUTES} min)"
    step "stop:   ${BASH_SOURCE[0]} --stop"
    step "status: ${BASH_SOURCE[0]} --status"
    exit 0 ;;

  watch)
    session="$(cat "${STATE}/session")"
    deadline=$(( $(date +%s) + MINUTES * 60 ))
    last=""; part=0
    echo "$(date '+%F %T') recording ${session}, until $(date -d "@${deadline}" '+%T')"
    while [ ! -f "${STATE}/stop" ] && [ "$(date +%s)" -lt "${deadline}" ]; do
      c="$(stack || true)"
      if [ -n "${c}" ] && { [ "${c}" != "${last}" ] || ! recording_in "${c}" "${session}"; }; then
        [ -n "${last}" ] && [ "${c}" != "${last}" ] && stop_in "${last}" "${session}"
        sleep 20                         # a fresh stack: its nodes up first (TF, the topics' types)
        part=$((part + 1))
        out="/workspace/${session}/part${part}_${c}"
        echo "$(date '+%T') part ${part}: ${c} -> ${out}"
        docker exec -d -u ugv -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/docker/dds/fastdds_localhost.xml \
          -e RMW_FASTRTPS_USE_QOS_FROM_XML=0 "${c}" bash -lc \
          "source /opt/ros/jazzy/setup.bash; source /workspace/ugv/install/setup.bash; exec ros2 bag record -s mcap --storage-preset-profile zstd_fast -o ${out} --topics ${TOPICS[*]} > /tmp/record_part${part}.log 2>&1"
        echo "${c}" > "${STATE}/container"
        last="${c}"
      fi
      sleep 3
    done
    echo "$(date '+%T') stopping"
    stop_in "${last}" "${session}"
    rm -f "${STATE}/watcher.pid"
    echo "$(date '+%T') stopped"
    exit 0 ;;

  stop)
    [ -f "${STATE}/session" ] || die "nothing recorded yet"
    session="$(cat "${STATE}/session")"
    touch "${STATE}/stop"
    pid="$(cat "${STATE}/watcher.pid" 2>/dev/null || true)"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
      step "stopping (the bag is closed cleanly; a few seconds)"
      for _ in $(seq 45); do kill -0 "${pid}" 2>/dev/null || break; sleep 1; done
    fi
    ok "recorded: ${UGV_REPO}/${session}/  ($(du -sh "${UGV_REPO}/${session}" 2>/dev/null | cut -f1))"
    ls -1 "${UGV_REPO}/${session}" 2>/dev/null | sed 's/^/     /'
    exit 0 ;;

  status)
    [ -f "${STATE}/session" ] || { warn "never recorded"; exit 0; }
    session="$(cat "${STATE}/session")"
    pid="$(cat "${STATE}/watcher.pid" 2>/dev/null || true)"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then ok "recording: ${session}/"
    else warn "not recording (last: ${session}/)"; fi
    du -sh "${UGV_REPO}/${session}"/* 2>/dev/null | sed 's/^/     /'
    tail -3 "${STATE}/record.log" 2>/dev/null | sed 's/^/     /'
    exit 0 ;;
esac
