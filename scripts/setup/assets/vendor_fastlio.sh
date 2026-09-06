#!/usr/bin/env bash
# Fetch and build FAST-LIO2 — Node 1, the odometry.
#
#   ./scripts/setup/assets/vendor_fastlio.sh
#
# Pinned in ugv/src/high_level/localization/vendor/fastlio.repos and cloned here,
# so the pin is in version control and the vendor source is not.
#
# It depends on livox_ros_driver2 for the CustomMsg type, so run
# scripts/setup/assets/vendor_livox.sh first — FAST-LIO2's CMake does not say that
# clearly, it just fails to find a header.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

# --help prints the header above. The documentation already existed; this is a
# way to read it without opening the file.
case "${1:-}" in
  -h|--help) sed -n '2,11p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac


not_root
need_cmd git "install git"

VENDOR="${UGV_PROJECT}/src/high_level/localization/vendor"
REPOS="${VENDOR}/fastlio.repos"
mkdir -p "${VENDOR}"

[ -f "${REPOS}" ] || cat > "${REPOS}" <<'REPOS_EOF'
# Vendored, not committed. PINNED to a commit: an odometry that changes under you
# between two builds of the same vehicle is a variable nobody wants.
repositories:
  FAST_LIO:
    type: git
    url: https://github.com/hku-mars/FAST_LIO.git
    # ROS2, NOT master. Upstream's default branch is the ROS 1 version and its
    # CMakeLists does find_package(catkin) — which fails with "Could not find
    # Findcatkin.cmake", an error that says nothing about being on the wrong
    # branch of the right repository.
    version: ROS2
REPOS_EOF

heading "FAST-LIO2"

ros2 pkg prefix livox_ros_driver2 >/dev/null 2>&1 || \
  ls "${UGV_PROJECT}/src/high_level/sensing/vendor/livox_ros_driver2" >/dev/null 2>&1 || \
  die "livox_ros_driver2 must be vendored first — FAST-LIO2 needs its CustomMsg:
       ./scripts/setup/assets/vendor_livox.sh"

DIR="${VENDOR}/FAST_LIO"
if [ -d "${DIR}/.git" ]; then
  step "already cloned; fetching"
  git -C "${DIR}" fetch --quiet origin 2>/dev/null || true
else
  step "cloning the ROS2 branch"
  git clone --quiet --recursive --branch ROS2 \
    https://github.com/hku-mars/FAST_LIO.git "${DIR}" || die "clone failed"
fi

# An existing clone may be on master from before this was pinned.
BRANCH="$(git -C "${DIR}" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?')"
if [ "${BRANCH}" != "ROS2" ]; then
  step "on '${BRANCH}' — switching to ROS2 (master is the ROS 1 version)"
  git -C "${DIR}" fetch --quiet origin ROS2 || die "cannot fetch ROS2"
  git -C "${DIR}" checkout --quiet ROS2 || die "cannot check out ROS2"
fi
ok "FAST_LIO at $(git -C "${DIR}" rev-parse --short HEAD)"

# It needs PCL and Eigen, and its CMake reports their absence as a missing
# header rather than as a missing package.
for pkg in libpcl-dev libeigen3-dev; do
  dpkg -s "${pkg}" >/dev/null 2>&1 || warn "${pkg} is not installed — the build will fail"
done

heading "next"
step "./scripts/ugv.sh build"
step "./scripts/run/system/localization.sh"
