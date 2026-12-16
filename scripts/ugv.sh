#!/usr/bin/env bash
# The daily driver. Everything that is not "run a sensor" lives here.
#
#   ./scripts/ugv.sh                 shell inside the right container
#   ./scripts/ugv.sh build           build the ROS 2 workspace
#   ./scripts/ugv.sh build <pkg>...  just these, and what they need
#   ./scripts/ugv.sh test            everything checkable without hardware
#   ./scripts/ugv.sh lint            formatting and shellcheck
#   ./scripts/ugv.sh up / down       run as a service (for a deployed vehicle)
#   ./scripts/ugv.sh docs            build docs/ugv.pdf from the LaTeX source
#   ./scripts/ugv.sh clean           throw away build state
#   ./scripts/ugv.sh image           rebuild the container image
#
# It works out which of the three devices it is standing on and uses the right
# image, so the same command works on the laptop, the Jetson and the Spark.
# ── Load the shared library ─────────────────────────────────────────────────
# Resolved ABSOLUTELY, so this works from any working directory, and FATAL on
# failure — because `set -euo pipefail` lives inside common.sh. A source that
# quietly fails therefore leaves the script running with no error handling AND no
# helpers, which is how one missing file turns into a cascade of "command not
# found" and finally an stty on an empty device name. Fail here, loudly, once.
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/." && pwd)/lib/common.sh"
# shellcheck source=./lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
_UGV_ARGS=("$@")   # for ensure_docker, which may re-run this under `sg docker`

# ── Inside the container: do the work ────────────────────────────────────────
_in_build_ros() {
  # `set -u` OFF across ROS's own setup scripts. They read variables they have
  # not set yet — AMENT_TRACE_SETUP_FILES is the first one — and under `set -u`
  # that aborts the build before a single package is configured, with an error
  # that names a ROS internal and says nothing about the workspace.
  set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u
  cd "${UGV_WS:-/workspace/ugv}"
  local args=()
  [ $# -gt 0 ] && args=(--packages-up-to "$@") || true
  # The vendored Livox SDK lives in the workspace, not in /usr/local, so its
  # prefix has to be on CMAKE_PREFIX_PATH for livox_ros_driver2 to find it.
  # Written by scripts/setup/assets/vendor_livox.sh; absent until the LiDAR is vendored,
  # which is fine — every other package builds without it.
  local livox_env="${UGV_PROJECT}/src/high_level/sensing/vendor/env.sh"
  if [ -f "${livox_env}" ]; then
    set +u; source "${livox_env}"; set -u
  fi

  # --symlink-install, and it is not a preference.
  #
  # Without it, install/ holds COPIES: every URDF, launch file, config and rviz
  # view is a snapshot taken at build time. Edit ugv.urdf.xacro, open rviz, and
  # you are looking at whatever the description was days ago — the change is in
  # src/ and the launch reads install/. Nothing errors, nothing warns, and the
  # only symptom is that a fix appears not to work. That cost an afternoon here:
  # three URDF corrections were invisible because install/ was a week stale.
  #
  # With symlinks, editing a non-compiled file IS deploying it.
  # The NGC base exports OPAL_PREFIX=/usr/local/mpi, which relocates EVERY
  # OpenMPI wrapper — Ubuntu's /usr/bin/mpicc included — to an include
  # directory that is not there. PCL -> VTK -> FindMPI then fails its
  # try_compile in livox_ros_driver2 and fast_lio (see ugv/colcon.meta, which
  # names Ubuntu's mpicc). Nothing built here uses MPI at run time.
  unset OPAL_PREFIX
  heading "colcon build ${*:-(everything)}"
  colcon build --symlink-install "${args[@]}"
  ok "built — in a new shell: source ${UGV_WS:-/workspace/ugv}/install/setup.bash"
}

_in_test() {
  heading "1/3  the vehicle's numbers agree (URDF, Nav2, terrain map, FAST-LIO2)"
  python3 "${UGV_PROJECT}/tests/test_geometry_consistency.py"

  heading "2/3  the drive Teensy's firmware (RE_UGV_UART: combined/auto_teensy, auto_teensy_safe, ethernet_combined/ front and rear, and SAFE / DEFAULT), on a PC"
  local fw="${UGV_REPO}/scripts/low_level_control/RE_UGV_UART" bin f
  bin="$(mktemp -d)"
  local a
  for a in auto_teensy auto_teensy_safe auto_rf_teensy auto_rf_teensy_safe sbus_to_ethernet sbus_to_ethernet_safe; do
    g++ -std=c++17 -Wall -Wextra "${fw}/alt_codes/${a}/test_${a}.cpp" -o "${bin}/${a}" && "${bin}/${a}" | tail -1
    for f in "${fw}/combined/${a}.cpp" "${fw}/ethernet_combined/front/${a}.cpp" "${fw}/ethernet_combined/rear/${a}.cpp" \
             "${fw}/src/${a}.cpp"; do
      if [ -f "${f}" ]; then
        if cmp -s "${f}" "${fw}/alt_codes/${a}/${a}.cpp"; then step "${f#"${fw}"/}: the tested file"
        else warn "${f#"${fw}"/} differs from alt_codes/${a}/${a}.cpp"; fi
      fi
    done
  done
  for v in autonomous_safe autonomous_default; do
    g++ -std=c++17 -Wall -Wextra -DFIRMWARE="\"${v}.cpp\"" \
      "${fw}/alt_codes/combined_teensy/test_autonomous.cpp" -o "${bin}/${v}" && "${bin}/${v}" | tail -1
  done
  rm -rf "${bin}"
  # combined/ (or src/, once moved there to flash) must be the file the test just checked
  for f in "${fw}/combined/autonomous_safe.cpp" "${fw}/src/autonomous_safe.cpp"; do
    if [ -f "${f}" ]; then
      if cmp -s "${f}" "${fw}/alt_codes/combined_teensy/autonomous_safe.cpp"; then step "${f#"${fw}"/}: the tested file"
      else warn "${f#"${fw}"/} differs from alt_codes/combined_teensy/autonomous_safe.cpp"; fi
    fi
  done

  heading "3/3  ROS 2 package tests"
  set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u
  cd "${UGV_WS:-/workspace/ugv}"
  colcon build && colcon test && colcon test-result --verbose
  heading "all green"
}

_in_docs() {
  need_cmd pdflatex "Install texlive, or run this inside the container: ./scripts/ugv.sh docs"
  heading "docs/ugv.pdf"
  make -C "${UGV_REPO}/docs/latex" clean >/dev/null 2>&1 || true
  make -C "${UGV_REPO}/docs/latex"
}

_in_lint() {
  # Our C++ only: vendored code (FAST-LIO2, the Livox driver) keeps its own style.
  mapfile -t files < <(find "${UGV_PROJECT}" -type f \
    \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) \
    -not -path '*/vendor/*' -not -path '*/build/*' -not -path '*/install/*' -not -path '*/log/*')
  heading "clang-format (${#files[@]} files)"
  if command -v clang-format >/dev/null 2>&1; then
    if [ "${1:-}" = "--fix" ]; then clang-format -i "${files[@]}"; ok "reformatted"
    else
      local bad=0
      for f in "${files[@]}"; do
        clang-format --dry-run --Werror "${f}" >/dev/null 2>&1 || { echo "  ${f#"${UGV_REPO}"/}"; bad=1; }
      done
      [ "${bad}" = "0" ] && ok "clean" || die "run: ./scripts/ugv.sh lint --fix"
    fi
  else warn "clang-format not installed"; fi

  heading "shellcheck"
  if command -v shellcheck >/dev/null 2>&1; then
    shellcheck -x "${UGV_REPO}"/scripts/*.sh "${UGV_REPO}"/scripts/*/*.sh && ok "clean"
  else warn "shellcheck not installed"; fi
}

# ── Outside the container: hand the work to it ───────────────────────────────
_compose() {
  need_cmd docker "See scripts/setup/machine/pc.sh"
  ensure_docker "${_UGV_ARGS[@]}" || die "cannot use docker from this terminal (see above)"
  docker compose version >/dev/null 2>&1 || die "the docker compose plugin is missing"
  source "${UGV_REPO}/scripts/lib/platform.sh"
  UGV_SERVICE="${UGV_SERVICE:-${UGV_PLATFORM}}"
  # HOST_UID / HOST_GID, NOT UID / GID. `UID` is a readonly special variable in
  # both bash and zsh, so assigning to it aborts the script:
  #     ./ugv.sh: line 118: UID: readonly variable
  # And it is not exported by default either, so even where the assignment
  # succeeded, compose's ${UID:-1000} silently took the 1000 — which is how a
  # container ends up writing root-owned files into your checkout.
  export HOST_UID HOST_GID L4T_TAG
  HOST_UID="$(id -u)"; HOST_GID="$(id -g)"
  [ -n "${UGV_L4T_TAG}" ] && L4T_TAG="${UGV_L4T_TAG}" || true
  # The model cache compose bind-mounts. Created HERE, as you: a bind mount of a
  # path that does not exist is created by the docker daemon, owned by root, and
  # the next `hf download` fails with a permission error that names the cache.
  mkdir -p "${UGV_HF_CACHE:-${HOME}/.cache/huggingface}"
  cd "${UGV_DOCKER_DIR}"
}

_ensure_image() {
  docker image inspect "ugv:${UGV_SERVICE}" >/dev/null 2>&1 && return 0
  heading "building ugv:${UGV_SERVICE} — first run, several minutes"
  docker compose build "${UGV_SERVICE}"
}

_relay() {   # re-enter this same script inside the container
  _compose
  _ensure_image
  [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1 && xhost +local:docker >/dev/null 2>&1 || true
  # ── The container must not outlive this command ───────────────────────────
  #
  # `docker compose run` does not deliver Ctrl-C to what it started. Measured:
  # after a real ^C the client had exited and the container was still up, with
  # capture_node holding /dev/video0. Nothing inside had been signalled, so the
  # scripts' own traps — which are correct — never ran.
  #
  # So the container is named and removed from here. `docker rm -f` kills every
  # process in it, which is the only teardown that does not depend on a signal
  # arriving somewhere. The name carries this shell's PID so it removes only its
  # own container.
  #
  # UGV_RUN_NAME may already be set by relay_to_container, which is the outer
  # caller for scripts that relay themselves; then it owns the teardown and this
  # only has to not fight it.
  local owns_name=0
  if [ -z "${UGV_RUN_NAME:-}" ]; then
    UGV_RUN_NAME="ugv-run-$$"
    export UGV_RUN_NAME
    owns_name=1
  fi

  # Backgrounded, and waited on, because bash will not run a trap while blocked
  # on a FOREGROUND child: the signal is recorded and the handler runs only once
  # that child returns, and this one does not return. `wait` is interruptible.
  #
  # Job control is off in a non-interactive shell, so `&` leaves the client in
  # THIS process group — still the terminal's foreground group — and it reads
  # the keyboard exactly as before, which teleop.sh depends on.
  local rc=0 child
  # --progress quiet: without it compose prints "Container ugv-run-N Creating /
  # Created" on every run, which reads like a problem and is not one.
  docker compose --progress quiet run --rm --name "${UGV_RUN_NAME}" "${UGV_SERVICE}" \
    bash -lc "/workspace/scripts/ugv.sh $(printf '%q ' "$@")" &
  child=$!

  if [ "${owns_name}" = "1" ]; then
    trap 'docker rm -f "${UGV_RUN_NAME}" >/dev/null 2>&1 || true' INT TERM
  fi

  wait "${child}" || rc=$?

  if [ "${owns_name}" = "1" ]; then
    trap - INT TERM
    docker rm -f "${UGV_RUN_NAME}" >/dev/null 2>&1 || true
  fi
  exit "${rc}"
}

CMD="${1:-shell}"; shift || true

if in_container; then
  case "${CMD}" in
    build)  _in_build_ros "$@" ;;
    test)   _in_test ;;
    lint)   _in_lint "$@" ;;
    docs)   _in_docs ;;
    shell)  exec bash ;;
    # A relayed script arrives as a path RELATIVE TO scripts/ ("run/imu.sh").
    # The container's working_dir is /workspace/ugv, not /workspace/scripts, so
    # exec'ing it as given looked for /workspace/ugv/run/imu.sh and failed with
    # "No such file or directory" — for a file that is right there. Resolve it
    # against scripts/ first, and only then fall back to a command on PATH.
    *)      if [ -x "${UGV_REPO}/scripts/${CMD}" ]; then
              exec "${UGV_REPO}/scripts/${CMD}" "$@"
            elif [ -x "${CMD}" ]; then
              exec "${CMD}" "$@"
            else
              exec "${CMD}" "$@"
            fi ;;
  esac
  exit 0
fi

case "${CMD}" in
  shell)  _compose; _ensure_image
          [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1 && xhost +local:docker >/dev/null 2>&1 || true
          heading "${UGV_PLATFORM} — ${UGV_DETECT_REASON}"
          exec docker compose run --rm "${UGV_SERVICE}" bash ;;
  image)  _compose; heading "building ugv:${UGV_SERVICE}"
          exec docker compose build "$@" "${UGV_SERVICE}" ;;
  up)     _compose; _ensure_image
          heading "starting ugv-${UGV_SERVICE} (restarts after a power cut)"
          docker compose up -d "${UGV_SERVICE}"
          ok "running. Logs: docker compose logs -f ${UGV_SERVICE}" ;;
  down)   _compose
          # `stop`, not `down`: down drops the named volumes' references and the
          # next start rebuilds the whole workspace for nothing.
          exec docker compose stop "${UGV_SERVICE}" ;;
  clean)  _compose
          heading "clearing build state"
          docker compose down 2>/dev/null || true
          docker volume rm ugv_ugv-build ugv_ugv-install ugv_ugv-log 2>/dev/null || true
          ok "cleared (images and ccache kept — pass --all to drop those too)"
          if [ "${1:-}" = "--all" ]; then
            docker image rm ugv:dev ugv:jetson ugv:dgx 2>/dev/null || true
            docker volume rm ugv_ugv-ccache 2>/dev/null || true
            ok "images and caches cleared"
          fi ;;
  *)      _relay "${CMD}" "$@" ;;
esac
