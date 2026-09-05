#!/usr/bin/env bash
# Container entrypoint, shared by all three target devices.
#
# Its whole job is to make `docker compose run` land you somewhere you can
# immediately work: ROS sourced, the workspace sourced if it has been built, and
# — the part that is easy to get wrong and painful to live with — files you
# create owned by YOU on the host rather than by root.
set -euo pipefail

# `cmd | grep -q` under pipefail reports FAILURE when it matches: grep -q closes
# the pipe, the producer takes SIGPIPE, and pipefail surfaces that. Capture
# first, match after.
out_multicast_lo() {
  local out
  out="$(ip link show lo 2>/dev/null || true)"
  printf '%s' "${out}" | grep -q MULTICAST
}

# ── ROS ──────────────────────────────────────────────────────────────────────
# `set -u` OFF across the sourcing, and this is not optional: ROS's own
# setup.bash reads AMENT_TRACE_SETUP_FILES and COLCON_TRACE without defaulting
# them, so under `set -u` the entrypoint dies with
#
#     /opt/ros/humble/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable
#
# before the container has run anything at all. The strictness is worth keeping
# for OUR code, so it is turned off for exactly these two lines and back on
# afterwards.
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

# The workspace overlay, but only once it exists. Sourcing it before the first
# build prints a confusing error on a fresh clone, which is precisely the moment
# a new person is least able to tell a real problem from a cosmetic one.
if [ -f "${UGV_WS}/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "${UGV_WS}/install/setup.bash"
fi

# ── The RMW must exist, and must match the host ─────────────────────────────
#
# docker-compose passes RMW_IMPLEMENTATION through from the host. If the host
# uses CycloneDDS and this image does not have it, EVERY ros2 command fails with
#
#   Error getting RMW implementation identifier / RMW implementation not
#   installed (expected identifier of 'rmw_cyclonedds_cpp')
#
# which looks like every package being missing rather than like one library
# being missing. Worse, if the image silently fell back to a DIFFERENT RMW, the
# container and the host would both work and simply never see each other's
# topics — different DDS implementations do not interoperate, and nothing
# reports it.
if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
  if ! ls "/opt/ros/${ROS_DISTRO}/lib/lib${RMW_IMPLEMENTATION}.so" >/dev/null 2>&1; then
    echo "ugv: RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION} is not installed in this image." >&2
    echo "     Available:" >&2
    ls "/opt/ros/${ROS_DISTRO}/lib/" 2>/dev/null \
      | grep -oE 'librmw_[a-z_]+_cpp\.so' | sed 's/^lib/       /;s/\.so$//' >&2
    echo "     Your host sets it (check ~/.bashrc). Either add the package to" >&2
    echo "     docker/deps/ros_base.txt and rebuild, or unset it before running." >&2
    exit 1
  fi
fi

# ── Discovery without multicast ─────────────────────────────────────────────
#
# ROS 2 finds nodes by multicast. When the loopback carries no MULTICAST flag —
# the default on this machine, and on several distributions —
#
#     $ ip link show lo
#     1: lo: <LOOPBACK,UP,LOWER_UP>          <- no MULTICAST
#
# two processes on the SAME machine never find each other. `ros2 topic list`
# shows only the built-ins and NOTHING reports an error: from each side it looks
# as though the other was never started. It cost an evening here, with the
# micro-ROS agent cheerfully reporting "publisher created" for topics nobody
# could see.
#
# So: if lo has no multicast, point the RMW at a profile that discovers over
# unicast loopback instead. Applied only when it is needed, so a machine with
# working multicast keeps the default behaviour.
# Only when loopback cannot carry multicast — see the long note in
# scripts/lib/common.sh, which this must match. The unicast fallback replaces
# the default locator set and sweeps only the first few participant indices, so
# it breaks a busy graph; multicast is the path when it is available at all.
if ! out_multicast_lo; then
  case "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" in
    *fastrtps*)
      export FASTRTPS_DEFAULT_PROFILES_FILE=/opt/ugv/dds/fastdds_localhost.xml
      export RMW_FASTRTPS_USE_QOS_FROM_XML=0
      ;;
    *cyclonedds*)
      export CYCLONEDDS_URI=file:///opt/ugv/dds/cyclonedds_localhost.xml
      ;;
  esac
  # ROS_LOCALHOST_ONLY and an explicit peer list are the same intent stated
  # twice; the peer list is the one that works without multicast.
  export ROS_LOCALHOST_ONLY=0
fi

# ── CUDA libraries that pip installed ───────────────────────────────────────
# torch ships its own CUDA stack as pip packages under dist-packages/nvidia/*,
# and loads them explicitly. onnxruntime does NOT — it dlopens
# libonnxruntime_providers_cuda.so and lets the dynamic loader find cuDNN. With
# those directories absent from LD_LIBRARY_PATH it fails with
#
#   Failed to load library libonnxruntime_providers_cuda.so with error:
#   libcudnn.so.9: cannot open shared object file
#
# and then falls back to CPU while still REPORTING CUDAExecutionProvider as
# available. Segmentation ran at 2.5 Hz that way, on a machine with an RTX 4060
# sitting idle. Put them on the path.
_nv="/usr/local/lib/python3.10/dist-packages/nvidia"
if [ -d "${_nv}" ]; then
  for _d in "${_nv}"/*/lib; do
    [ -d "${_d}" ] || continue
    case ":${LD_LIBRARY_PATH:-}:" in
      *":${_d}:"*) ;;
      *) LD_LIBRARY_PATH="${_d}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ;;
    esac
  done
  export LD_LIBRARY_PATH
fi

# The micro-ROS agent, if this image has one. Overlaid BEFORE the workspace above
# would be wrong: the workspace is what the user is editing and must win.
if [ -f /opt/microros_ws/install/setup.bash ]; then
  # shellcheck disable=SC1090
  source /opt/microros_ws/install/setup.bash
fi
set -u

# ── Serial access ────────────────────────────────────────────────────────────
# The board appears as a character device owned by group `dialout`, and the
# group's NUMERIC id differs between the host distributions we target (20 on
# Ubuntu, 18 elsewhere). Matching the id of the device that is actually present
# is more reliable than assuming a number.
if [ -e /dev/ugv_mcu ] || [ -e /dev/ttyACM0 ]; then
  dev=$([ -e /dev/ugv_mcu ] && echo /dev/ugv_mcu || echo /dev/ttyACM0)
  gid=$(stat -c '%g' "$(readlink -f "$dev")" 2>/dev/null || echo "")
  if [ -n "$gid" ] && ! id -nG "$(id -un)" | grep -qw "$(getent group "$gid" | cut -d: -f1)"; then
    if [ "$(id -u)" = "0" ]; then
      groupadd -g "$gid" ugvserial 2>/dev/null || true
      usermod -aG "$gid" "${UGV_USER}" 2>/dev/null || true
    fi
  fi
fi

# ── Who you are ──────────────────────────────────────────────────────────────
# Running as root writes root-owned build/ and install/ directories into a
# bind-mounted source tree, and the next `colcon build` on the host then fails
# with a permission error that has nothing to do with the code. So the container
# user is remapped to the host's uid/gid, passed in by docker-compose.
if [ "$(id -u)" = "0" ] && [ -n "${HOST_UID:-}" ] && [ "${HOST_UID}" != "0" ]; then
  current_uid=$(id -u "${UGV_USER}")
  if [ "${current_uid}" != "${HOST_UID}" ]; then
    groupmod -o -g "${HOST_GID:-${HOST_UID}}" "${UGV_USER}" 2>/dev/null || true
    usermod  -o -u "${HOST_UID}" "${UGV_USER}" 2>/dev/null || true
    chown -R "${HOST_UID}:${HOST_GID:-${HOST_UID}}" "/home/${UGV_USER}" 2>/dev/null || true
  fi
  # The workspace's build/install/log are NAMED VOLUMES. Docker creates them
  # owned by root, and the moment we drop to the host uid colcon cannot write
  # its own log directory:
  #
  #     PermissionError: [Errno 13] Permission denied: 'log/build_...'
  #
  # Only the mount points need it, and only when they are still root-owned —
  # chown -R over a populated install tree on every start would be slow for
  # nothing.
  for d in build install log; do
    p="${UGV_WS:-/workspace/ugv}/${d}"
    [ -d "${p}" ] || continue
    [ "$(stat -c '%u' "${p}" 2>/dev/null)" = "${HOST_UID}" ] && continue
    chown "${HOST_UID}:${HOST_GID:-${HOST_UID}}" "${p}" 2>/dev/null || true
  done

  exec gosu "${UGV_USER}" "$@"
fi

exec "$@"
