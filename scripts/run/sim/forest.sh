#!/usr/bin/env bash
# The vehicle in a forest, with no vehicle.
#
#   ./scripts/run/sim/forest.sh                 the world, as generated
#   ./scripts/run/sim/forest.sh --seed 12       a different forest
#   ./scripts/run/sim/forest.sh --regen         re-roll it before starting
#   ./scripts/run/sim/forest.sh --trees 500 --slope 14 --regen
#   ./scripts/run/sim/forest.sh --headless      no window, for a soak test
#
# ── What this is for ────────────────────────────────────────────────────────
#
# Terrain that goes up and down, several hundred trees, rocks, buildings and
# animals that walk. It runs the SAME URDF as the hardware and publishes the
# SAME topics — /livox/lidar, /livox/imu, /ugv/cam/index_0/image_raw,
# /ugv/gnss/fix — so this works against it unchanged:
#
#   ./scripts/run/system/fastlio2.sh      odometry, from simulated scans
#   ./scripts/run/system/terrain.sh       the semantic elevation map, from simulated scans
#   ./scripts/run/operate/teleop.sh       drive it
#
# ── What it is NOT ──────────────────────────────────────────────────────────
#
# Two differences will mislead you if you forget them.
#
# The drive is DiffDrive. gz has no tracked-vehicle model, and a skid-steer
# hull is a differential drive as far as /cmd_vel is concerned — but track slip
# in a turn, the dominant error on loose ground, is not reproduced at all. Do
# not tune turning here and expect the field to agree.
#
# The LiDAR is a uniform 59-degree band. A MID-360 scans a non-repetitive
# rosette that fills in over several sweeps, so a single simulated frame is
# sparser than the real one and a one-second accumulation is denser. Judge
# coverage over a second, never over a frame.
#
# DEVELOPMENT MACHINES ONLY. The Jetson and DGX images are built with
# WITH_SIM=0: they carry a vehicle, not a renderer.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

UGV_ARGV=("$@")

SEED=7; REGEN=0; HEADLESS=0
GEN_ARGS=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --seed)     SEED="${2:?--seed needs a number}"; REGEN=1; shift ;;
    --regen)    REGEN=1 ;;
    --headless) HEADLESS=1 ;;
    --trees|--rocks|--houses|--animals|--size|--slope|--clear)
                GEN_ARGS+=("${1}" "${2:?${1} needs a value}"); REGEN=1; shift ;;
    -h|--help)  sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) die "unknown option: ${1}" ;;
  esac
  shift
done

if [ "${HOST:-0}" != "1" ]; then
  relay_to_container "${UGV_ARGV[@]}" || true
fi

source_ros

{ command -v ign || command -v gz; } >/dev/null 2>&1 || die "gazebo is not in this image.
   It is development-only, so make sure WITH_SIM is not 0:
     cd docker && docker compose build dev"

ros2 pkg prefix ugv_simulation >/dev/null 2>&1 \
  || die "ugv_simulation is not built. Run: ./scripts/ugv.sh build"

SHARE="$(ros2 pkg prefix ugv_simulation)/share/ugv_simulation"
WORLD="${SHARE}/worlds/forest.sdf"

heading "forest"

# The world is GENERATED, and the generator is the only place it exists in a
# form anyone can change. Re-rolling is cheap; editing 300 KB of SDF is not.
if [ "${REGEN}" = "1" ] || [ ! -f "${WORLD}" ]; then
  step "generating the world (seed ${SEED})"
  SRC="${UGV_PROJECT}/src/high_level/simulation/ugv_simulation/worlds"
  python3 "${UGV_PROJECT}/tools/sim/make_forest.py" \
    --out "${SRC}/forest.sdf" --seed "${SEED}" "${GEN_ARGS[@]}" \
    || die "could not generate the world"
fi
[ -f "${WORLD}" ] || die "no world at ${WORLD} — run ./scripts/ugv.sh build"

if [ "${HEADLESS}" = "0" ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  warn "no display — running headless"
  HEADLESS=1
fi

# Everything dies together. A gz server left running holds the GPU and the
# world's name, and the next start fails on both.
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for (( i=${#PIDS[@]}-1 ; i>=0 ; i-- )); do kill "${PIDS[i]}" 2>/dev/null || true; done
  pkill -f 'ign gazebo' 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

step "world:  ${WORLD#"${SHARE}/"}  ($(du -h "${WORLD}" | cut -f1))"
step "topics: /livox/lidar  /livox/imu  /ugv/cam/index_0/image_raw  /ugv/gnss/fix"
step "drive:  ./scripts/run/operate/teleop.sh   in another terminal"
step "map:    ./scripts/run/system/fastlio2.sh  in another terminal"

# use_sim_time, everywhere, or nothing agrees about when anything happened.
export ROS_ARGS_SIM="-p use_sim_time:=true"

ARGS=(headless:="$([ "${HEADLESS}" = "1" ] && echo true || echo false)")
exec ros2 launch ugv_simulation forest.launch.py "${ARGS[@]}"
