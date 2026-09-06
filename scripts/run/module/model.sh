#!/usr/bin/env bash
# The vehicle in rviz, with nothing else running.
#
#   ./scripts/run/module/model.sh              boxes, from the measured dimensions
#   ./scripts/run/module/model.sh --mesh       the tessellated CAD
#   ./scripts/run/module/model.sh --mesh --pick  click a spot, get its <origin> line
#
# What it is for: checking the URDF BEFORE anything depends on it. If a sensor
# is in the wrong place here, every obstacle it reports is in the wrong place
# too — consistently, and with nothing reporting a fault.
#
# Look at:
#   * base_footprint sits ON the ground, not inside the hull
#   * the camera's height and its downward tilt
#   * the tracks' separation against the real vehicle (gauge 1.333 m)
#
# The mesh comes from the CAD:
#   ./scripts/setup/assets/convert_cad.sh
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

MESH=false; PICK=0
for a in "$@"; do
  case "${a}" in
    --mesh)    MESH=true ;;
    --pick)    PICK=1 ;;
    -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${a}" ;;
  esac
done

[ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ] \
  || die "no display. Over ssh use -X."

# ── In the container, like every other run script ───────────────────────────
#
# This one was not, and it was the only one. It found the host's ROS and the
# host's install/ — a directory that is SHADOWED inside the container by a
# named volume, so the two are entirely different trees. The host copy was a
# week old, and three URDF corrections in a row appeared to do nothing: the
# edit landed in src/, the container's install/ symlinked to it correctly, and
# rviz was reading a stale copy on the host that neither of them touched.
#
# Nothing errors when that happens. rviz opens, the model appears, and it is
# simply the wrong model.
if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros
ros2 pkg prefix ugv_description >/dev/null 2>&1 \
  || die "ugv_description is not built. Run: ./scripts/ugv.sh build"

if [ "${MESH}" = "true" ]; then
  MESH_FILE="$(ros2 pkg prefix ugv_description)/share/ugv_description/meshes/base_link.stl"
  [ -f "${MESH_FILE}" ] || die "no mesh yet. Build it from the CAD:
       ./scripts/setup/assets/convert_cad.sh"
fi

heading "vehicle model"
step "$([ "${MESH}" = "true" ] && echo "tessellated CAD" || echo "primitives from the measured dimensions")"

if [ "${PICK}" = "1" ]; then
  # Everything dies together, including on Ctrl-C: a robot_state_publisher left
  # behind keeps answering TF queries with the URDF it was started with, and the
  # next run then shows a model that no file on disk describes. That has already
  # cost an afternoon here.
  PIDS=()
  cleanup() { trap - INT TERM EXIT
              for p in "${PIDS[@]}"; do kill "${p}" 2>/dev/null || true; done
              wait 2>/dev/null || true; }
  trap cleanup INT TERM EXIT

  ros2 launch ugv_description display.launch.py use_meshes:="${MESH}" &
  PIDS+=("$!")
  sleep 4
  step "use rviz's 'Publish Point' tool and click the model —"
  step "each click prints the <origin> line for that spot"
  python3 "${UGV_PROJECT}/tools/urdf/pick_point.py" &
  PIDS+=("$!")
  wait
  exit 0
fi

exec ros2 launch ugv_description display.launch.py use_meshes:="${MESH}"
