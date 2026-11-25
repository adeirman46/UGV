#!/usr/bin/env bash
# Look at a map that was recorded earlier.
#
#   ./scripts/run/inspect/map.sh                      the newest map in outputs/
#   ./scripts/run/inspect/map.sh path/to/scans.pcd
#   ./scripts/run/inspect/map.sh --list               what has been recorded
#   ./scripts/run/inspect/map.sh file.pcd --size 0.05
#
# ── The two files a survey leaves ───────────────────────────────────────────
#
#   outputs/map_pcd/scans.pcd     FAST-LIO2's registered cloud — every point
#                                 the LiDAR returned, in the odometry frame
#   outputs/map_voxel/*.pcd       the STVL grid, one point per occupied voxel
#
# Both open here, through pcl_ros's pcd_to_pointcloud, and both are drawn in
# `map` so two of them can be loaded at once and compared.
#
# ── About the .vdb ──────────────────────────────────────────────────────────
#
# STVL's save_grid writes OpenVDB, which is the right format for reloading a
# grid INTO STVL and the wrong one for looking at: this image ships libopenvdb
# but no vdb_print, no vdb_view and no Python bindings, so nothing here can
# open one. voxel.sh therefore writes a .pcd of the same grid beside it —
# that is the file this script reads.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

FILE=""; SIZE="0.03"; LIST=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --list)    LIST=1 ;;
    --size)    SIZE="${2:?--size needs metres}"; shift ;;
    -h|--help) sed -n '2,28p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    -*)        die "unknown option: ${1}" ;;
    *)         FILE="${1}" ;;
  esac
  shift
done

MAPS="${UGV_REPO}/outputs/map_voxel"
PCD_DIR="${UGV_REPO}/outputs/map_pcd"

if [ "${LIST}" = "1" ]; then
  heading "recorded maps"
  found=0
  for d in "${MAPS}" "${PCD_DIR}"; do
    [ -d "${d}" ] || continue
    while IFS= read -r f; do
      [ -n "${f}" ] || continue
      found=1
      printf "     %-52s %8s  %s\n" "${f#"${UGV_REPO}/"}" \
        "$(du -h "${f}" | cut -f1)" "$(date -r "${f}" '+%Y-%m-%d %H:%M')"
    done < <(find "${d}" -maxdepth 1 -name '*.pcd' 2>/dev/null | sort)
    while IFS= read -r f; do
      [ -n "${f}" ] || continue
      printf "     %-52s %8s  %s\n" "${f#"${UGV_REPO}/"}(vdb, not viewable)" \
        "$(du -h "${f}" | cut -f1)" "$(date -r "${f}" '+%Y-%m-%d %H:%M')"
    done < <(find "${d}" -maxdepth 1 -name '*.vdb' 2>/dev/null | sort)
  done
  [ "${found}" = "1" ] || step "nothing recorded yet — see ./scripts/run/system/fastlio2.sh --save-map"
  exit 0
fi

# Newest first, across both places, when nothing was named.
if [ -z "${FILE}" ]; then
  FILE="$(find "${MAPS}" "${PCD_DIR}" -maxdepth 1 -name '*.pcd' 2>/dev/null \
          | xargs -r ls -t 2>/dev/null | head -1)"
  [ -n "${FILE}" ] || die "no .pcd found. Record one:
     ./scripts/run/system/fastlio2.sh --save-map
     ./scripts/run/system/voxel.sh    --save-map"
fi

# TRANSLATED before the relay, not merely made absolute.
#
# The repo is bind-mounted at a different path inside the container:
# /home/you/UGV on the host is /workspace there. A relative path resolves to
# nothing on the other side, and an absolute HOST path resolves to nothing
# either — the failure arrives as "no such file" about a file you are looking
# at. Rewriting the prefix is the only form that survives the boundary.
if ! in_container && [ -n "${FILE}" ]; then
  case "${FILE}" in
    /*) ;;
    *)  FILE="$(cd "$(dirname "${FILE}")" 2>/dev/null && pwd)/$(basename "${FILE}")" ;;
  esac
  [ -f "${FILE}" ] || die "no such file: ${FILE}"
  case "${FILE}" in
    "${UGV_REPO}"/*) FILE="/workspace/${FILE#"${UGV_REPO}"/}" ;;
    *) die "${FILE} is outside the repo, so the container cannot see it.
     Copy it under outputs/ first." ;;
  esac
  UGV_ARGV=("${FILE}")
  [ "${SIZE}" != "0.03" ] && UGV_ARGV+=(--size "${SIZE}") || true
fi

if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
[ -f "${FILE}" ] || die "no such file: ${FILE}"
ros2 pkg prefix pcl_ros >/dev/null 2>&1 \
  || die "pcl_ros is missing. Rebuild the image: ./scripts/ugv.sh image"

[ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ] \
  || die "no display. Over ssh use -X."

heading "$(basename "${FILE}")"
step "$(du -h "${FILE}" | cut -f1) on disk"

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for (( i=${#PIDS[@]}-1 ; i>=0 ; i-- )); do kill "${PIDS[i]}" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

# Latched, and slowly. The cloud never changes, so publishing it once a second
# with transient-local durability means rviz gets it whenever it happens to
# start — rather than the operator restarting rviz to catch a single message.
ros2 run pcl_ros pcd_to_pointcloud --ros-args \
  -p file_name:="${FILE}" \
  -p tf_frame:=map \
  -p publishing_period_ms:=1000 \
  -r cloud_pcd:=/map_cloud &
PIDS+=("$!")

sleep 2
if out_matches 'Publisher count: [1-9]' timeout 8 ros2 topic info /map_cloud; then
  ok "publishing /map_cloud in frame map"
else
  warn "nothing on /map_cloud — is the file a valid PCD?"
fi

RV="$(ros2 pkg prefix ugv_navigation 2>/dev/null)/share/ugv_navigation/config/map.rviz"
step "close rviz to stop"
ugv_gl_offload
if [ -f "${RV}" ]; then rviz2 -d "${RV}"; else rviz2 -f map; fi
