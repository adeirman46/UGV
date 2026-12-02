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

[ -f "${REPOS}" ] || die "missing ${REPOS}"
URL="$(grep -E '^\s+url:' "${REPOS}" | head -1 | sed 's/.*url: *//')"
PIN="$(grep -E '^\s+version:' "${REPOS}" | head -1 | sed 's/.*version: *//')"

heading "FAST-LIO2"

ros2 pkg prefix livox_ros_driver2 >/dev/null 2>&1 || \
  ls "${UGV_PROJECT}/src/high_level/sensing/vendor/livox_ros_driver2" >/dev/null 2>&1 || \
  die "livox_ros_driver2 must be vendored first — FAST-LIO2 needs its CustomMsg:
       ./scripts/setup/assets/vendor_livox.sh"

DIR="${VENDOR}/FAST_LIO"
if [ ! -d "${DIR}/.git" ]; then
  step "cloning at ${PIN:0:8} (the ROS2 branch; master is ROS 1)"
  mkdir -p "${DIR}"
  git -C "${DIR}" init -q
  git -C "${DIR}" remote add origin "${URL}"
fi
if [ "$(git -C "${DIR}" rev-parse HEAD 2>/dev/null || true)" != "${PIN}" ]; then
  git -C "${DIR}" fetch -q --depth 1 origin "${PIN}" || die "cannot fetch ${PIN}"
  git -C "${DIR}" checkout -q --detach FETCH_HEAD || die "cannot check out ${PIN}"
fi
# ikd-Tree, its map structure, is a submodule.
git -C "${DIR}" submodule update -q --init --depth 1 || die "cannot fetch its submodules"
ok "FAST_LIO at ${PIN:0:8}"

# Jazzy's rclcpp headers need C++17 (std::is_same_v, std::is_convertible_v);
# FAST_LIO forces -std=c++14 in four places, so a CMAKE_CXX_STANDARD on the
# command line loses to it. Rewritten in the clone, every time — idempotent.
sed -i 's/-std=c++14/-std=c++17/g; s/-std=c++0x/-std=c++17/g; s/CMAKE_CXX_STANDARD 14/CMAKE_CXX_STANDARD 17/' \
  "${DIR}/CMakeLists.txt"
ok "C++17 for Jazzy's rclcpp"

# It needs PCL and Eigen, and its CMake reports their absence as a missing
# header rather than as a missing package.
for pkg in libpcl-dev libeigen3-dev; do
  dpkg -s "${pkg}" >/dev/null 2>&1 || warn "${pkg} is not installed — the build will fail"
done

heading "next"
step "./scripts/ugv.sh build"
step "./scripts/run/system/localization.sh"
