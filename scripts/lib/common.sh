#!/usr/bin/env bash
# Shared by every script in this directory. Sourced, never executed.
#
# Each script here is meant to be short enough to read in one screen and obvious
# enough to copy as the starting point for the next one. That only stays true if
# the boilerplate — finding the repo, printing a heading, checking a dependency —
# lives in exactly one place. Otherwise every new script drags a slightly
# different copy of it along, and they drift.

set -euo pipefail

UGV_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && cd .. && pwd)"
UGV_PROJECT="${UGV_REPO}/ugv"

# The calling script's own arguments, as it was started. `source` without
# arguments hands the sourced file the caller's "$@", and every script sources
# this first, before it parses (and shifts) them. source_ros and ensure_docker
# use it to re-run the script, unchanged, in the container or under `sg docker`.
UGV_SCRIPT_ARGV=("$@")

# ── The ROS 2 domain, the RMW, and where DDS looks ───────────────────────────
# One decision in three settings, and every process on the vehicle must agree.
#
# DOMAIN 0: the default, so a tool started anywhere without our environment is
# on the same graph.
#
# FASTDDS, not Cyclone: Jazzy's default, and what docker/dds/ configures. Two
# RMWs on one graph work in theory and fail on details in practice, and this
# machine's .bashrc exports rmw_cyclonedds_cpp — this overrides that on
# purpose; UGV_RMW= sets it back.
#
# LOOPBACK. Left to itself CycloneDDS picks ONE interface out of whatever the
# machine has, and says so only under tracing:
#
#     using network interface eno1 (udp/192.168.1.5) SELECTED ARBITRARILY
#       from: eno1, wlp4s0, br-1b59…, docker0, …
#
# This machine has nine, including the LiDAR's private link and a docker bridge
# per project. The host picked lo, the container picked eno1, and neither saw
# the other nor said a word. It also sprayed discovery multicast onto the
# LiDAR's dedicated link. Machine-to-machine goes over rosbridge
# (docs/network.md), not raw DDS, so there is nothing lost by pinning it.
#
# docker-compose.yml repeats all three with the same defaults. They must agree:
# a container that differs from the host tools on any one of them sees none of
# their topics and reports nothing.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${UGV_RMW:-rmw_fastrtps_cpp}"
# ROS_LOCALHOST_ONLY IS DELIBERATELY NOT SET.
#
# The DDS profile (ugv_dds_profile, below) decides where discovery goes; this
# variable on top of it confines some processes and not others, and the failure
# is silent on both sides: `ros2 topic list` shows a topic, `ros2 topic info`
# counts zero publishers. Unset, the host, the per-script containers, the
# cameras, the LiDAR driver and the V6X node all land on one graph.
#
# UGV_DDS_LAN=1 is still the switch for deliberate multi-machine DDS; crossing
# machines normally goes over rosbridge (docs/network.md).
#
# UNSET, not just "not set": it is exported from this machine's login profile,
# so leaving it alone means inheriting the very setting that splits the graph.
if [ "${UGV_DDS_LAN:-0}" != "1" ]; then
  unset ROS_LOCALHOST_ONLY
fi
UGV_DOCKER_DIR="${UGV_REPO}/docker"
UGV_HIGH_LEVEL="${UGV_PROJECT}/src/high_level"
export UGV_REPO UGV_PROJECT UGV_DOCKER_DIR UGV_HIGH_LEVEL

# ── Output ───────────────────────────────────────────────────────────────────
# Colour only when a terminal is attached, so piping to a log file gives a log
# file rather than a file full of escape codes.
if [ -t 1 ]; then
  _C_HEAD=$'\033[1;36m'; _C_OK=$'\033[1;32m'; _C_WARN=$'\033[1;33m'
  _C_ERR=$'\033[1;31m';  _C_DIM=$'\033[2m';   _C_OFF=$'\033[0m'
else
  _C_HEAD=''; _C_OK=''; _C_WARN=''; _C_ERR=''; _C_DIM=''; _C_OFF=''
fi

heading() { printf '%s\n── %s\n%s' "${_C_HEAD}" "$*" "${_C_OFF}"; echo; }
step()    { printf '%s   • %s%s\n' "${_C_DIM}" "$*" "${_C_OFF}"; }
ok()      { printf '%s   ✓ %s%s\n' "${_C_OK}" "$*" "${_C_OFF}"; }
warn()    { printf '%s   ! %s%s\n' "${_C_WARN}" "$*" "${_C_OFF}"; }
die()     { printf '%s   ✗ %s%s\n' "${_C_ERR}" "$*" "${_C_OFF}" >&2; exit 1; }

# ── Guards ───────────────────────────────────────────────────────────────────
need_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "$1 is not installed.${2:+ $2}"
}

need_root() {
  [ "$(id -u)" = "0" ] || die "run this with sudo"
}

not_root() {
  [ "$(id -u)" != "0" ] || die "do NOT run this with sudo — it would create root-owned files in your checkout"
}

# True inside one of our containers. Several scripts do different things
# depending on which side of the container boundary they are on, and guessing
# from the presence of /opt/ros is wrong on a host that has ROS installed.
in_container() {
  [ -f /.dockerenv ] || [ -n "${UGV_WS:-}" ]
}

# ── ROS ──────────────────────────────────────────────────────────────────────
# ── How DDS finds peers on this machine ──────────────────────────────────────
# Multicast over loopback, with a unicast profile as the fallback.
#
# The fallback is NOT free, which is why it is a fallback. It sets
# metatrafficUnicastLocatorList, and that REPLACES the default locator set —
# multicast included — while initialPeersList without a port sweeps only the
# first few participant indices. On a machine running one or two nodes that is
# invisible. Run the V6X node, two viewers, a camera and a LiDAR at once and the
# later participants fall outside the sweep: the low-numbered ones work, the
# high-numbered ones report a publisher they can never receive from. The camera
# showed exactly that — "NO FRAMES" against a topic with a live publisher.
#
# So: use multicast, and make sure loopback can carry it. `lo` ships without the
# MULTICAST flag on this distribution and loses it again on every reboot, which
# is why ugv_multicast_hint exists and why setup/udev.sh makes it stick.
#
# UGV_DDS_UNICAST=1 forces the fallback; UGV_DDS_LAN=1 opts out of both.
ugv_dds_profile() {
  [ "${UGV_DDS_LAN:-0}" = "1" ] && return 0
  if [ "${UGV_DDS_UNICAST:-0}" != "1" ] && out_matches 'MULTICAST' ip link show lo; then
    return 0
  fi
  case "${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" in
    *fastrtps*)
      export FASTRTPS_DEFAULT_PROFILES_FILE="${UGV_DOCKER_DIR}/dds/fastdds_localhost.xml"
      export RMW_FASTRTPS_USE_QOS_FROM_XML=0 ;;
    *cyclonedds*)
      export CYCLONEDDS_URI="file://${UGV_DOCKER_DIR}/dds/cyclonedds_localhost.xml" ;;
  esac
}

# Loopback multicast is a precondition for everything above, and it is off by
# default here and after every reboot. Say so once, with the fix, rather than
# letting it present as five broken sensors.
ugv_multicast_hint() {
  out_matches 'MULTICAST' ip link show lo && return 0
  warn "loopback has no MULTICAST — ROS 2 discovery falls back to unicast,"
  warn "which finds only the first few nodes. Fix it for good:"
  step "  sudo ./scripts/setup/machine/udev.sh        # makes it survive a reboot"
  step "  sudo ip link set lo multicast on    # just for now"
}

# The ROS 2 daemon caches the graph, and it keeps whatever environment it was
# STARTED with. Change the domain, the RMW, or ROS_LOCALHOST_ONLY and every
# `ros2 topic list` afterwards answers from the old world — confidently, with no
# hint that it is stale. That cost an hour here: the daemon reported no camera
# topics while the viewer was rendering them at 45 Hz.
#
# So: remember the settings the daemon was started under, and restart it when
# they change. Cheap, and only when it actually matters.
ugv_daemon_guard() {
  local sig stamp
  sig="${ROS_DOMAIN_ID:-0}|${RMW_IMPLEMENTATION:-}|${ROS_LOCALHOST_ONLY:-}|${FASTRTPS_DEFAULT_PROFILES_FILE:-}|${CYCLONEDDS_URI:-}"
  stamp="${TMPDIR:-/tmp}/ugv_ros_daemon.sig"
  if [ "$(cat "${stamp}" 2>/dev/null)" != "${sig}" ]; then
    command -v ros2 >/dev/null 2>&1 || return 0   # nothing to guard yet
    ros2 daemon stop >/dev/null 2>&1 || true
    printf '%s' "${sig}" > "${stamp}" 2>/dev/null || true
  fi
}

# ── rviz on the discrete GPU ─────────────────────────────────────────────────
#
#   ugv_gl_offload        call it right before rviz2
#
# On a hybrid laptop the SCREEN belongs to the integrated GPU, and GLX picks its
# vendor library from the screen. Here that is Mesa, for an AMD Rembrandt — and
# inside the container Mesa cannot open /dev/dri/renderD*, which is group
# `render`, a group the container user is not in. So it fell back to swrast and
# rendered on the CPU. Measured with a 3-D occupancy view up: rviz2 at 238% CPU,
# then 495% once its boxes were drawing, the heaviest process on the machine —
# heavier than FAST-LIO2, and competing with it for the same cores.
#
# The RTX 4060 was sitting beside it. NVIDIA's PRIME render offload sends rviz's
# GL to it while the iGPU keeps the screen. Tested inside the container:
# libGLX_nvidia and libnvidia-glcore mapped into rviz2, swrast not at all,
# "OpenGl version: 4.6". It needs NVIDIA_DRIVER_CAPABILITIES to include
# graphics, which docker-compose.yml now sets for the dev service.
#
# Adding the container user to `render` would have fixed it on the iGPU instead,
# but the entrypoint that manages groups is baked into the image, so that is a
# rebuild; this is two variables.
#
# Only on a machine that is actually hybrid: NVIDIA's GLX present AND more than
# one DRM card. A desktop whose screen is already on the NVIDIA card, or a
# Jetson, is left exactly as it was. A caller that has set
# __GLX_VENDOR_LIBRARY_NAME itself has made its own choice and is not overridden.
ugv_gl_offload() {
  [ -n "${__GLX_VENDOR_LIBRARY_NAME:-}" ] && return 0
  ls /usr/lib/*/libGLX_nvidia.so.0 >/dev/null 2>&1 || return 0
  [ "$(ls -d /dev/dri/card* 2>/dev/null | wc -l)" -ge 2 ] || return 0
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
}

source_ros() {
  # No ROS on this host: run the whole script in the container instead, with
  # the arguments it was started with. First, before any hint below, which
  # the relayed copy prints anyway. Does not return when that works.
  if ! in_container && [ ! -f "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" ]; then
    relay_to_container "${UGV_SCRIPT_ARGV[@]}" || true
  fi
  ugv_dds_profile
  ugv_multicast_hint

  # The Livox SDK2 is a plain CMake library that livox_ros_driver2 dlopens at
  # NODE START, not at link time. The container installs it into /usr/local/lib
  # and ldconfig finds it; on a host it lands in the vendor tree and nothing
  # points the loader at it. The driver then dies the moment it is launched:
  #
  #   Could not load library dlopen error: liblivox_lidar_sdk_shared.so:
  #   cannot open shared object file
  #   [ERROR] process has died [exit code -6]
  #
  # rviz still opens, onto an empty cloud — which reads as "the LiDAR is not
  # streaming" and sends you to look at the network, where nothing is wrong.
  if [ -d "${UGV_HIGH_LEVEL}/sensing/vendor/install/lib" ]; then
    export LD_LIBRARY_PATH="${UGV_HIGH_LEVEL}/sensing/vendor/install/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  fi
  # ── Container OR a host that has ROS ─────────────────────────────────────
  #
  # Insisting on the container was wrong. A laptop with ros-humble-desktop
  # installed can run every one of these perfectly well, and refusing is
  # especially unhelpful for the viewers — which is exactly when someone is
  # trying to see whether the vehicle works at all.
  #
  # So: use whatever ROS is here. Only demand the container when there is none.
  local distro ros_setup ws
  distro="${ROS_DISTRO:-humble}"
  ros_setup="/opt/ros/${distro}/setup.bash"

  if [ ! -f "${ros_setup}" ]; then
    local self rel
    self="$(cd "$(dirname "${BASH_SOURCE[1]:-$0}")" && pwd)/$(basename "${BASH_SOURCE[1]:-$0}")"
    rel="${self#"${UGV_REPO}"/scripts/}"
    die "no ROS 2 here (${ros_setup} does not exist), and the container could not be started.
       Build it once: ${UGV_REPO}/scripts/ugv.sh image"
  fi

  # `set -u` off across the sourcing: ROS's setup.bash reads
  # AMENT_TRACE_SETUP_FILES without defaulting it, and under `set -u` that aborts
  # the script before it has done anything. Restored immediately after.
  set +u
  # shellcheck disable=SC1090
  source "${ros_setup}"

  # ── /usr/bin FIRST on PATH, and this is not cosmetic ──────────────────────
  #
  # ROS 2 Python nodes start through `#!/usr/bin/env python3`, and `env` takes
  # whatever PATH says. On a machine with conda or pyenv ahead of /usr/bin that
  # is a python which CANNOT import rclpy, and the node dies with
  #
  #     No module named 'rclpy._rclpy_pybind11'
  #     ... _rclpy_pybind11.cpython-313-...so isn't present
  #
  # naming a 3.13 extension that was never built, because ROS's is for 3.10.
  #
  # Testing "can some python3 import rclpy" is NOT enough — /usr/bin/python3 can,
  # so the check passes and the node still starts under the wrong one. What has
  # to change is the PATH the launcher itself sees.
  case ":${PATH}:" in
    *:/usr/bin:*) PATH="/usr/bin:$(echo "${PATH}" | sed 's|:*/usr/bin:*|:|g')" ;;
    *)            PATH="/usr/bin:${PATH}" ;;
  esac
  export PATH

  # The workspace overlay. On the host it is in the checkout; in the container
  # it is a named volume at the same path.
  ws="${UGV_WS:-${UGV_PROJECT}}"
  if [ -f "${ws}/install/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "${ws}/install/setup.bash"
    set -u
  else
    set -u
    # NOT fatal. rclpy, rviz2 and the standard message types all come from the
    # ROS installation, so the viewers work with no workspace at all — and
    # telling someone to build before they can look at their IMU is backwards.
    warn "workspace not built — only packages from /opt/ros are available"
    step "build it when you need ugv_lidar or ugv_camera: ./scripts/ugv.sh build"
  fi

  # ── Packages that live in the volume rather than in the image ────────────
  #
  # rosbridge_server belongs in the image, and Dockerfile.dev stage 7c installs
  # it. The image ON THIS MACHINE predates that stage: an earlier ugv:dev had
  # rosbridge, a rebuild replaced it, and the stage that puts it back had been
  # written but never wired in — so tablet_teleop.sh started failing on a
  # machine where it used to work.
  #
  # Rebuilding to add 13 MB re-runs every stage above it, PyTorch included. So
  # the packages are unpacked into install/_link instead, which is inside the
  # SAME named volume as the workspace overlay and is therefore already mounted
  # by every service. One image still — camera, fastlio2, the terrain map and
  # the console all run from ugv:dev and all see this.
  #
  # It is a bridge, not a design. After the next image rebuild, delete the
  # directory and this block does nothing:
  #
  #   ./scripts/setup/machine/link_packages.sh --remove
  local link="${ws}/install/_link" pydir
  if [ -d "${link}/opt/ros/${distro}" ]; then
    export AMENT_PREFIX_PATH="${link}/opt/ros/${distro}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
    export LD_LIBRARY_PATH="${link}/opt/ros/${distro}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
    # Two python trees: the ROS packages' own, and the plain Debian ones
    # (tornado, bson, cbor2) that rosbridge imports at start.
    for pydir in "${link}/opt/ros/${distro}"/local/lib/python3.*/dist-packages \
                 "${link}/usr/lib/python3/dist-packages"; do
      if [ -d "${pydir}" ]; then
        export PYTHONPATH="${pydir}${PYTHONPATH:+:${PYTHONPATH}}"
      fi
    done
    export PATH="${link}/usr/bin:${link}/usr/sbin:${PATH}"
  fi

  # Last: `ros2` has to be on PATH before the daemon can be restarted.
  ugv_daemon_guard
}

# ── Docker, in a terminal opened before you joined the docker group ─────────
#
#   ensure_docker             before a script's first docker call (re-runs it
#                             with UGV_SCRIPT_ARGV, the arguments it started with)
#   ensure_docker a b c       ... or with these arguments instead
#
# `usermod -aG docker` reaches only sessions started AFTER it. A terminal that
# was already open, and every script run from it, still cannot reach the docker
# socket until you log out and back in. Without this, the relay below failed
# quietly and the script ran on the host's python, with no numpy, no torch and
# no ROS ("ModuleNotFoundError: No module named 'numpy'").
#
# So when the daemon refuses us and the group database says we ARE in docker,
# the calling script runs again under `sg docker`: the same script, the same
# arguments, with the group. No password for a member. Returns 0 when docker
# answers, 1 when it cannot be made to (not installed, not a member).
ensure_docker() {
  [ $# -gt 0 ] || set -- "${UGV_SCRIPT_ARGV[@]}"
  in_container && return 0
  command -v docker >/dev/null 2>&1 || return 1
  docker version >/dev/null 2>&1 && return 0
  local me; me="$(id -un)"
  if [ "${UGV_SG_DOCKER:-0}" != "1" ] && command -v sg >/dev/null 2>&1 \
     && id -nG "${me}" 2>/dev/null | tr ' ' '\n' | grep -qx docker; then
    step "this terminal predates your docker group — re-running with it (log out and in once to stop this)"
    export UGV_SG_DOCKER=1
    local top="${BASH_SOURCE[${#BASH_SOURCE[@]}-1]}"
    exec sg docker -c "$(printf '%q ' "$(realpath "${top}")" "$@")"
  fi
  if ! id -nG "${me}" 2>/dev/null | tr ' ' '\n' | grep -qx docker; then
    warn "docker refuses you: sudo usermod -aG docker ${me}, then log out and back in"
  else
    warn "docker is not answering: is the daemon running? (systemctl status docker)"
  fi
  return 1
}

# ── Run this script in the container instead ─────────────────────────────────
#
#   relay_to_container "$@"
#
# Re-executes the CALLING script inside the container and does not return.
#
# Why a script would want this: a host with conda or pyenv ahead of /usr/bin has
# a python3 that cannot import rclpy, and no amount of explaining fixes it in the
# moment. Telling someone "run it over there" when the tool could simply go there
# is a worse answer than going.
#
# Guarded against recursion by in_container: inside, this is a no-op, so the
# relayed copy runs for real.
relay_to_container() {
  in_container && return 0

  command -v docker >/dev/null 2>&1 || return 1
  ensure_docker "$@" || return 1
  # The image for THIS machine, detected the way ugv.sh detects it. Defaulting
  # to ugv:dev meant that on the DGX, which has only ugv:dgx, every relay
  # quietly failed and the script ran on the host instead — where there is no
  # ROS and no numpy, so it died on its first import.
  if [ -z "${UGV_SERVICE:-}" ]; then
    # shellcheck source=platform.sh
    source "${UGV_REPO}/scripts/lib/platform.sh" >/dev/null 2>&1 || true
    UGV_SERVICE="${UGV_PLATFORM:-dev}"
  fi
  docker image inspect "ugv:${UGV_SERVICE}" >/dev/null 2>&1 || return 1

  # The script that was RUN: the bottom of the call stack. Not BASH_SOURCE[1],
  # the immediate caller, which is common.sh itself when source_ros relays.
  local self rel top="${BASH_SOURCE[${#BASH_SOURCE[@]}-1]}"
  self="$(cd "$(dirname "${top}")" && pwd)/$(basename "${top}")"
  rel="${self#"${UGV_REPO}"/scripts/}"

  step "this needs ROS 2 — running it in the container"
  # A window opened in the container (rviz, the SAM live view, a dashboard) is
  # drawn by the X server out here, which refuses clients it does not know.
  # Allow processes running as YOU (the container user has your uid), not every
  # local user and not every container.
  if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
    xhost "+SI:localuser:$(id -un)" >/dev/null 2>&1 || true
  fi

  # ── Ctrl-C has to reach the hardware, and on its own it does not ───────────
  #
  # `docker compose run` does not deliver an interrupt to what it started.
  # Measured, with a real ^C through a pty: the client returned, and inside the
  # container docker-init, the script, `ros2 launch` and capture_node were all
  # still running — nothing had received a signal, and the webcam LED stayed on
  # for an hour. The script's own EXIT/INT trap is correct and never ran,
  # because nothing ever signalled the script.
  #
  # So the container is NAMED and removed from this side. `docker rm -f` kills
  # every process in it, which is the one teardown that does not depend on a
  # signal arriving somewhere. The name carries this shell's PID so it only ever
  # removes its own.
  #
  # This used to be opt-in (UGV_RELAY_KEEP_SHELL=1) and only lidar.sh and
  # fastlio2.sh opted in, so the LiDAR went to standby on Ctrl-C while cameras,
  # rosbridge and everything else kept their devices and ports. It is the
  # default now: a script that holds hardware is the normal case here, not the
  # exception.
  UGV_RUN_NAME="ugv-run-$$"
  export UGV_RUN_NAME

  # ── Why the client is a background job and not a plain call ───────────────
  #
  # Bash will not run a trap while it is blocked waiting on a FOREGROUND child.
  # The signal is recorded and the handler runs after that child returns — and
  # `docker compose run` does not return on Ctrl-C, so the handler never ran and
  # the container outlived the terminal. Measured: host shell and compose client
  # both gone, container still up, capture_node still holding /dev/video0.
  #
  # `wait` IS interruptible, so the handler runs the moment the signal lands.
  #
  # Backgrounding does not cost the terminal: a non-interactive shell has job
  # control off, so `&` leaves the child in THIS process group, which is still
  # the terminal's foreground group. It reads the keyboard exactly as before —
  # which teleop.sh depends on.
  local rc=0 child
  "${UGV_REPO}/scripts/ugv.sh" "${rel}" "$@" &
  child=$!

  # Replaces whatever the caller set, which is safe only because this is the
  # HOST side: the caller's hardware traps belong to the copy of the script
  # running inside the container, and `docker rm -f` is what stops that one.
  trap 'ugv_teardown_container; kill "${child}" 2>/dev/null || true' INT TERM

  wait "${child}" || rc=$?
  trap - INT TERM
  ugv_teardown_container

  # UGV_RELAY_KEEP_SHELL=1 returns instead of exiting, for a caller with work
  # that must outlive the container — stopping the LiDAR's scan motor, which
  # cannot be done from inside a container that has already been removed.
  #
  # Written as `if` and not `[ ] && return`: this file runs under `set -e`, and
  # that shorter form has killed scripts here before.
  if [ "${UGV_RELAY_KEEP_SHELL:-0}" = "1" ]; then
    return 0
  fi

  # Otherwise behave as the old `exec` did: this script is finished, and the
  # container's exit status is the one the caller should see.
  exit "${rc}"
}

# ── Python ───────────────────────────────────────────────────────────────────
# A python3 that can actually import `$1`, printed on stdout.
#
# `python3` on PATH is not necessarily one that can run our tools. A conda or
# pyenv install shadows the system interpreter, and a Qt built for the system
# python3.10 is simply not importable from conda's 3.13 — which presents as
# "PyQt5 is missing" on a machine where PyQt5 is installed and working.
# Candidates are tried in order and the first that can import wins.
find_python() {
  local want="${1}" candidate
  for candidate in /usr/bin/python3 python3 python3.10 python3.11 python3.12; do
    command -v "${candidate}" >/dev/null 2>&1 || continue
    if "${candidate}" -c "import ${want}" 2>/dev/null; then
      command -v "${candidate}"
      return 0
    fi
  done
  return 1
}

# ── Matching the output of a command ─────────────────────────────────────────
# `cmd | grep -q PATTERN` IS BROKEN HERE, and silently.
#
# `set -o pipefail` is on (it is, at the top of this file). `grep -q` exits the
# moment it matches, which closes the pipe; the producer still writing gets
# SIGPIPE and dies non-zero; pipefail then reports the WHOLE PIPELINE as failed
# — because it matched. The success case is the one that fails.
#
#     $ set -o pipefail
#     $ seq 1 100000 | grep -q "^5$" && echo yes || echo no
#     no
#
# That is what once made every viewer say "the board never appeared on the
# graph" while `ros2 topic info` was printing "Publisher count: 1" right next to
# it: the liveness check could never return true, so each script started
# another bridge to the board, fought for the serial port, and timed out.
#
# Command substitution has no pipe to break. Capture, then match.
#
#   out_matches <pattern> <command...>     ERE, against the command's stdout
out_matches() {
  local pattern="${1}"; shift
  local out
  out="$("$@" 2>/dev/null || true)"
  printf '%s' "${out}" | grep -qE -- "${pattern}"
}

# ── The LiDAR, started for you ───────────────────────────────────────────────
#
#   ensure_lidar [--for-lio]    starts the driver if it is not already streaming
#
# A node that cannot work without the sensor should start the sensor, not print
# instructions. It is also the only place
# that knows the format rule — FAST-LIO2 needs CustomMsg, everything else needs
# PointCloud2, and the two cannot coexist because one driver holds the ports.
UGV_LIDAR_PID=""

# ── Leaving the hardware off ─────────────────────────────────────────────────
#
#   ugv_claim lidar        say which modules this script powers up
#   ugv_release            put every claimed module back to idle
#
# A script that starts a sensor owns turning it off. Nothing on this vehicle
# should keep drawing power because a program exited — the MID-360 sat at 68 C
# with nothing using it because the driver set Normal and no one set it back.
#
# Claiming is explicit rather than automatic so that a script which merely READS
# a sensor someone else started does not switch it off underneath them.
UGV_CLAIMED=""

ugv_claim() {
  case " ${UGV_CLAIMED} " in
    *" ${1} "*) ;;
    *) UGV_CLAIMED="${UGV_CLAIMED} ${1}" ;;
  esac
}

ugv_release() {
  local mod
  for mod in ${UGV_CLAIMED}; do
    case "${mod}" in
      lidar)
        ugv_lidar_standby && ok "the scan motor is stopped" \
          || warn "the scan motor may still be spinning — ./scripts/run/module/lidar.sh --standby"
        ;;
      camera)
        # V4L2 devices free themselves when the process that opened them dies,
        # so the work here is making sure it did. An orphaned capture node keeps
        # the LED on and the device busy for the next run.
        pkill -f "/capture_node[.]py( |$)" 2>/dev/null || true
        ;;
    esac
  done
  UGV_CLAIMED=""
}

# Remove the container this shell started, if it is still there.
#
# Called from the host after the relayed command returns. It is a no-op when the
# container exited cleanly, and the difference between "the sensor is idle" and
# "the sensor is still spinning" when it did not.
ugv_teardown_container() {
  [ -n "${UGV_RUN_NAME:-}" ] || return 0
  command -v docker >/dev/null 2>&1 || return 0
  docker rm -f "${UGV_RUN_NAME}" >/dev/null 2>&1 || true
  # Give the kernel a moment to release the sockets the driver held.
  sleep 2
}

# Stop the driver AND put the motor back to idle.
#
# Every script that uses the LiDAR goes through ensure_lidar, so every one of
# them must leave it stopped — not just lidar.sh. Killing the driver alone left
# the scan module turning after fastlio2.sh, ekf.sh and anything else exited,
# which is how the sensor sat at 68 C with nothing using it.
# ── Is a Livox driver holding the sensor? ───────────────────────────────────
#
# Asked from an exit trap, from --standby, and from ensure_lidar, and the naive
# answer is wrong in two different directions.
#
#   pgrep -f livox_ros_driver2_node
#
# matches ANY process whose command line contains that string — including the
# `pkill -f livox_ros_driver2_node` this script prints as the remedy, and any
# shell that ran a command mentioning it. Measured: --standby refused to run,
# reporting "the driver is running and holds the sensor's ports", when the only
# match on the machine was another shell that had the words in its argv.
#
# The [l]ivox bracket trick does NOT fix this. That trick is for `ps | grep`,
# where grep would match its own command line; pgrep already excludes itself,
# and a bracketed pattern still matches every OTHER process that mentions the
# name. What discriminates is the SLASH: the real node is executed by path,
# .../lib/livox_ros_driver2/livox_ros_driver2_node, while a shell that merely
# talks about it has a space in front of the word.
#
# The other direction is ANOTHER container. PID namespaces nest: the host sees
# every process in every container — `pgrep` on the host lists the driver by its
# /workspace/... path — but a container sees only its own. So the question
# "is a driver holding the sensor" gets a false NO when it is asked from inside
# one `docker compose run` about a driver started by a different one: fastlio2.sh
# checking for a lidar.sh left running in another terminal, say.
#
# (This comment once blamed the host for that blindness, and the "could not
# stop the motor" it was written about. The host was never blind. That failure
# was the self-matching pattern above, plus a standby sent before the driver
# had released its ports.)
#
# What crosses every one of those boundaries is the SOCKET. network_mode: host
# puts each container's sockets in the host's network namespace — the same
# reason rosbridge in a container shows up in `ss -ltn` on the host — and the
# Livox SDK binds fixed UDP ports. So the ports answer from anywhere, and pgrep
# is the quick check that covers everything visible from where it is asked.
livox_driver_running() {
  pgrep -f "/livox_ros_driver2_node( |$)" >/dev/null 2>&1 && return 0
  # 56000 is the command port; 56101/56201/56301/56401 carry point, IMU and
  # status data. Any one of them held means a driver has the sensor.
  ss -lun 2>/dev/null \
    | grep -qE '[:.](56000|56101|56201|56301|56401)([^0-9]|$)' && return 0
  return 1
}

# The sensor's own commands: discover | standby | normal | reboot.
#
# Python and the standard library only, speaking Livox's protocol directly
# (ugv/tools/livox/livox_ctl.py). It replaced an SDK-linked C++ tool that was
# built on the x86 laptop and could not run on the DGX, which is aarch64 with
# no SDK on the host, so the motor was never stopped there. Exit 0 accepted,
# 1 refused or no answer, 2 the driver holds the port.
livox_ctl() {
  local py
  py="$(find_python socket 2>/dev/null)" || py=python3
  "${py}" "${UGV_PROJECT}/tools/livox/livox_ctl.py" "$@"
}

ugv_lidar_standby() {
  [ "${UGV_NO_STANDBY:-0}" = "1" ] && return 0

  # The driver holds the sensor's UDP ports until the moment it dies, and the
  # command needs them. A command sent while it is still shutting down is refused.
  local i
  for i in $(seq 1 20); do
    livox_driver_running || break
    sleep 0.5
  done
  livox_driver_running && return 1

  livox_ctl standby >/dev/null 2>&1
}

stop_lidar() {
  [ -n "${UGV_LIDAR_PID}" ] || return 0
  kill "${UGV_LIDAR_PID}" 2>/dev/null || true
  UGV_LIDAR_PID=""
  # Best effort, and quiet: this runs from an exit trap, where a wall of text
  # about a sensor is not what anyone is looking for.
  if ugv_lidar_standby; then
    ok "the scan motor is stopped"
  else
    warn "the scan motor may still be spinning — ./scripts/run/module/lidar.sh --standby"
  fi
}

lidar_publishing() {   # $1 = CustomMsg | PointCloud2
  local want="${1:-PointCloud2}" info
  info="$(timeout 12 ros2 topic info /livox/lidar 2>/dev/null || true)"
  printf '%s' "${info}" | grep -q 'Publisher count: [1-9]' || return 1
  printf '%s' "${info}" | grep -q "${want}"
}

ensure_lidar() {
  local want="PointCloud2" flag=""
  if [ "${1:-}" = "--for-lio" ]; then want="CustomMsg"; flag="--for-lio"; fi

  if lidar_publishing "${want}"; then
    ok "the LiDAR is already publishing ${want}"
    return 0
  fi

  # Wrong format is not "not running" — it means a driver IS holding the
  # sensor's ports in the other mode, and it has to go first.
  if livox_driver_running; then
    warn "a driver is running in the wrong format — restarting it as ${want}"
    pkill -f "/livox_ros_driver2_node( |$)" 2>/dev/null || true
    pkill -f "/lidar_health_node( |$)" 2>/dev/null || true
    sleep 4
  fi

  # A sensor in kLivoxLidarError accepts every command and scans nothing, so
  # starting a driver against it produces a node that looks healthy and emits no
  # points. This unit has fallen into a scan-module error repeatedly, and a
  # FIRMWARE reboot has cleared it every time — where power cycles did not.
  # Check first, recover, then start.
  # Three outcomes, not two: 0 scanning, 2 standby, 1 a real fault. Standby is
  # where this project LEAVES the sensor when nothing is using it, so treating
  # it as a fault sent us off to reboot the firmware of a healthy unit that only
  # needed its motor started — and the reboot took a minute to come back.
  local py rc=0
  py="$(find_python socket 2>/dev/null || true)"
  if [ -n "${py}" ]; then
    "${py}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 6 >/dev/null 2>&1 || rc=$?
  fi

  if [ "${rc}" = "2" ]; then
    step "the sensor is in standby — starting the scan motor"
    "${UGV_REPO}/scripts/run/module/lidar.sh" --spin >/dev/null 2>&1 || true
    sleep 6
  elif [ "${rc}" != "0" ] && [ -n "${py}" ]; then
    warn "the sensor reports a fault — rebooting its firmware before starting"
    "${UGV_REPO}/scripts/run/module/lidar.sh" --reboot >/dev/null 2>&1 || true
    step "waiting for it to come back"
    local w
    for w in $(seq 1 40); do
      sleep 3
      "${py}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 4 >/dev/null 2>&1 && break
    done
    if "${py}" "${UGV_PROJECT}/tools/monitor/livox_status.py" --timeout 6 >/dev/null 2>&1; then
      ok "the sensor recovered"
    else
      warn "still faulted — see:  ./scripts/run/module/lidar.sh --status"
    fi
  fi

  step "starting the LiDAR driver (${want})"
  "${UGV_REPO}/scripts/run/module/lidar.sh" --headless ${flag} \
    >/tmp/ugv_lidar.log 2>&1 &
  UGV_LIDAR_PID=$!
  trap stop_lidar EXIT INT TERM

  local i
  for i in $(seq 1 60); do
    sleep 2
    if lidar_publishing "${want}"; then
      ok "the LiDAR is publishing ${want}"
      return 0
    fi
  done

  warn "the driver started but /livox/lidar never carried ${want}"
  step "its log: /tmp/ugv_lidar.log"
  step "is the sensor healthy?  ./scripts/run/module/lidar.sh --status"
  return 1
}

# ── FAST-LIO2's TF bridge, from the URDF ────────────────────────────────────
# FAST-LIO2 publishes camera_init -> body, with both names compiled in. Two
# static transforms tie that to the vehicle:
#
#     odom -> camera_init   where the LiDAR's IMU was at the start, seen from the
#                           ground under the vehicle (odom's origin, REP-105)
#     body -> base_link     the IMU's pose on the vehicle, inverted
#
# so odom -> camera_init -> body -> base_link -> every sensor resolves. BOTH come
# from the URDF through ugv/tools/urdf/mount.py, rotation included: the MID-360
# hangs upside down on the rear hoop, and the hard-coded, translation-only
# bridge this replaces would have hung the map upside down with it.
#
# Starts two static_transform_publisher in the background; their PIDs are in
# UGV_LIO_BRIDGE_PIDS for stop_lio_bridge. Needs source_ros (and xacro, which the
# container has). Returns 1, saying why, when the URDF cannot be read.
UGV_LIO_BRIDGE_PIDS=""

start_lio_bridge() {
  local bridge a b
  if ! bridge="$(python3 "${UGV_PROJECT}/tools/urdf/mount.py" lio-bridge 2>&1)"; then
    warn "cannot read the LiDAR's mount from the URDF:"
    echo "${bridge}" | tail -3 | sed 's/^/       /' >&2
    return 1
  fi
  read -r -a a <<< "$(sed -n 1p <<< "${bridge}")"
  read -r -a b <<< "$(sed -n 2p <<< "${bridge}")"
  if [ "${#a[@]}" != 7 ] || [ "${#b[@]}" != 7 ]; then
    warn "mount.py lio-bridge printed something unexpected: ${bridge}"
    return 1
  fi
  ros2 run tf2_ros static_transform_publisher \
    --x "${a[0]}" --y "${a[1]}" --z "${a[2]}" \
    --qx "${a[3]}" --qy "${a[4]}" --qz "${a[5]}" --qw "${a[6]}" \
    --frame-id odom --child-frame-id camera_init >/dev/null 2>&1 &
  UGV_LIO_BRIDGE_PIDS="$!"
  ros2 run tf2_ros static_transform_publisher \
    --x "${b[0]}" --y "${b[1]}" --z "${b[2]}" \
    --qx "${b[3]}" --qy "${b[4]}" --qz "${b[5]}" --qw "${b[6]}" \
    --frame-id body --child-frame-id base_link >/dev/null 2>&1 &
  UGV_LIO_BRIDGE_PIDS="${UGV_LIO_BRIDGE_PIDS} $!"
  step "TF: odom -> camera_init -> body -> base_link (LiDAR $(printf '%.2f' "${a[2]}") m up, from the URDF)"
}

stop_lio_bridge() {
  [ -n "${UGV_LIO_BRIDGE_PIDS}" ] || return 0
  # shellcheck disable=SC2086
  kill ${UGV_LIO_BRIDGE_PIDS} 2>/dev/null || true
  UGV_LIO_BRIDGE_PIDS=""
}

# ── FAST-LIO2, started for you ───────────────────────────────────────────────
# The EKF fuses odometry it does not produce. Starting without it yields a node
# that advertises /odometry/filtered and publishes nothing, which reads as an
# EKF fault rather than a missing input.
UGV_LIO_PID=""

stop_lio() {
  [ -n "${UGV_LIO_PID}" ] || return 0
  kill "${UGV_LIO_PID}" 2>/dev/null || true
  UGV_LIO_PID=""
}

ensure_lio() {
  if out_matches 'Publisher count: [1-9]' timeout 12 ros2 topic info /Odometry; then
    ok "FAST-LIO2 is already publishing /Odometry"
    return 0
  fi
  step "starting FAST-LIO2"
  # "$@": fastlio2.sh options, e.g. --no-gui when the caller has its own rviz.
  # Its default opens one and blocks on it, so closing that window stops the
  # odometry under everything else.
  "${UGV_REPO}/scripts/run/system/fastlio2.sh" "$@" >/tmp/ugv_lio.log 2>&1 &
  UGV_LIO_PID=$!
  trap 'stop_lio; stop_lidar' EXIT INT TERM
  local i
  for i in $(seq 1 60); do
    sleep 2
    if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /Odometry; then
      ok "FAST-LIO2 is publishing /Odometry"
      return 0
    fi
  done
  warn "FAST-LIO2 started but /Odometry never appeared"
  step "its log: /tmp/ugv_lio.log"
  return 1
}


# ── The flight controller ────────────────────────────────────────────────────
# A CUAV V6X (or any PX4/ArduPilot board) on USB, by its by-id name — stable across
# reboots and other USB serial devices, unlike /dev/ttyACM0.
find_fcu() {
  local d
  for d in "${UGV_FCU_DEVICE:-}" /dev/serial/by-id/*PX4* /dev/serial/by-id/*ArduPilot* \
           /dev/serial/by-id/*CUAV* /dev/serial/by-id/*Pixhawk*; do
    [ -n "${d}" ] && [ -e "${d}" ] && { echo "${d}"; return 0; }
  done
  return 1
}

# Where the stack reads the V6X: UGV_FCU_URL if set, else the url in ugv_fcu's
# config/fcu.yaml. Since 2026-12-16 that is ETHERNET, eth:10.41.10.2:14540: the
# V6X -> the vehicle's switch (TP-Link TL-SG1016DE) -> the DGX. A V6X on USB (the
# bench): UGV_FCU_URL=/dev/serial/by-id/usb-Auterion_PX4_FMU_v6X.x_0-if00.
fcu_url() {
  if [ -n "${UGV_FCU_URL:-}" ]; then echo "${UGV_FCU_URL}"; return 0; fi
  local y="${UGV_HIGH_LEVEL:-${UGV_REPO:-.}/ugv/src/high_level}/sensing/ugv_fcu/config/fcu.yaml"
  sed -n -E 's/^[[:space:]]*url:[[:space:]]*([^[:space:]#]+).*/\1/p' "${y}" 2>/dev/null | head -1
}

# For an eth: url: does this machine hold an address on the V6X's network (the /24)?
# Prints the V6X's IP; returns 1 when the machine has no address there.
fcu_net_ok() {
  local url="${1:-$(fcu_url)}" ip
  case "${url}" in eth:*) ;; *) return 0 ;; esac
  ip="${url#eth:}"; ip="${ip%%:*}"
  echo "${ip}"
  ip -4 -o addr show 2>/dev/null \
    | awk -v n="${ip%.*}." '{ split($4, a, "/"); if (index(a[1], n) == 1) f = 1 } END { exit !f }'
}

# IMU and GNSS on the graph, from the V6X: starts ugv_fcu in the background
# unless /ugv/imu/data already has a publisher. Sets UGV_FCU_PID to what it
# started (empty if it started nothing) so the caller can stop it on exit.
# Needs source_ros first. Returns 1 when it cannot start it. On Ethernet the node
# starts whether or not the V6X is there yet: it finds it when it comes, and says
# in its log (and /diagnostics) what is missing meanwhile.
ensure_fcu() {
  UGV_FCU_PID=""
  if out_matches 'Publisher count: [1-9]' timeout 5 ros2 topic info /ugv/imu/data; then
    ok "IMU already on the graph"
    return 0
  fi
  local url ip
  url="$(fcu_url)"
  [ -n "${url}" ] || { warn "no url for the V6X in ugv_fcu's fcu.yaml"; return 1; }
  ros2 pkg prefix ugv_fcu >/dev/null 2>&1 \
    || { warn "ugv_fcu is not built: ./scripts/ugv.sh build ugv_fcu"; return 1; }
  case "${url}" in
    eth:*)
      if ! ip="$(fcu_net_ok "${url}")"; then
        warn "this machine has no address on the V6X's network (${ip%.*}.0/24): no IMU or GPS until it has"
        step "once, on the host: ./scripts/run/module/fcu.sh --setup-net"
      fi ;;
    /dev/*)
      [ -e "${url}" ] || { warn "no V6X at ${url} (lsusb | grep -i px4)"; return 1; }
      if pgrep -x QGroundControl >/dev/null 2>&1; then
        warn "QGroundControl holds the V6X's port — close it; it reconnects via UDP 14550"
      fi ;;
  esac
  step "starting ugv_fcu on ${url}"
  ros2 launch ugv_fcu fcu.launch.py url:="${url}" >/dev/null 2>&1 &
  UGV_FCU_PID=$!
  local _
  for _ in $(seq 1 15); do
    if out_matches 'Publisher count: [1-9]' timeout 2 ros2 topic info /ugv/imu/data; then
      ok "ugv_fcu up: /ugv/imu/data, /ugv/gnss/fix as soon as the V6X talks (its log says when)"
      return 0
    fi
    sleep 1
  done
  warn "ugv_fcu started but nothing publishes /ugv/imu/data yet"
  return 0
}

# ── A camera, by position or by number ───────────────────────────────────────
#
#   find_camera front   -> /dev/ugv_cam_front, if udev named one
#   find_camera         -> the first node that can actually CAPTURE
#
# Never returns a metadata node. A UVC webcam registers two /dev/video devices
# and only one produces frames; the other fails to open with exactly the message
# a missing camera gives, which is the single most common first hour with one.
find_camera() {
  local want="${1:-}" d
  if [ -n "${want}" ] && [ -e "/dev/ugv_cam_${want}" ]; then
    echo "/dev/ugv_cam_${want}"; return 0
  fi
  for d in /dev/ugv_cam_* /dev/video*; do
    [ -e "${d}" ] || continue
    case "$(udevadm info -q property -n "${d}" 2>/dev/null \
            | sed -n 's/^ID_V4L_CAPABILITIES=//p')" in
      *:capture:*) echo "${d}"; return 0 ;;
    esac
  done
  return 1
}

# ── The same camera, by a name that survives a replug ────────────────────────
#   camera_device         -> the first capture node, as /dev/v4l/by-id/... if it has one
#   camera_device 2       -> /dev/video2 (a number), as its by-id name
#   camera_device /dev/x  -> /dev/x, checked
#
# A UVC camera that drops off USB (a marginal cable, a reset) comes back as
# ANOTHER /dev/videoN. Its /dev/v4l/by-id link follows it, so a program that
# opened the camera by that name can reopen it on its own. Run on the host or
# in the container: both see udev's database (/run/udev is mounted).
camera_device() {
  local want="${1:-}" cam link
  case "${want}" in
    "")  cam="$(find_camera)" || return 1 ;;
    /*)  cam="${want}" ;;
    *[!0-9]*) cam="$(find_camera "${want}")" || return 1 ;;
    *)   cam="/dev/video${want}" ;;
  esac
  [ -e "${cam}" ] || return 1
  case "${cam}" in /dev/v4l/*) echo "${cam}"; return 0 ;; esac
  for link in /dev/v4l/by-id/*; do
    [ -e "${link}" ] && [ "$(readlink -f "${link}")" = "$(readlink -f "${cam}")" ] \
      && { echo "${link}"; return 0; }
  done
  echo "${cam}"
}

# /dev/v4l/by-id/usb-Arducam_Arducam_B0627__USB3_3.2MP_-video-index0
#   -> "Arducam Arducam B0627 USB3 3.2MP (video0)". For headings, not for opening.
camera_label() {
  local dev="${1}" name
  case "${dev}" in
    /dev/v4l/by-id/*)
      name="${dev##*/}"; name="${name#usb-}"; name="${name%-video-index*}"
      echo "$(echo "${name//_/ }" | tr -s ' ' | sed 's/ *$//') ($(basename "$(readlink -f "${dev}")"))" ;;
    *) echo "${dev##*/}" ;;
  esac
}



