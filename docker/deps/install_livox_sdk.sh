#!/usr/bin/env bash
# Livox-SDK2 — the C++ SDK the MID-360 driver links against.
#
# Built into the image rather than into the workspace, because it is a plain
# CMake library with no ROS in it and it changes about once a year. Vendoring it
# into src/ would mean colcon rebuilding it on every clean build for nothing.
#
# livox_ros_driver2 (the ROS 2 wrapper) IS vendored into the workspace, because
# it must be built against the ROS distribution in this image.
set -euo pipefail

SDK_REF="${1:-master}"
BUILD=/tmp/livox-sdk2

git clone --depth 1 -b "${SDK_REF}" https://github.com/Livox-SDK/Livox-SDK2.git "${BUILD}"
# -include cstdint: Livox-SDK2 uses uint8_t/uint32_t in headers that never
# include <cstdint>. GCC up to 12 pulled it in transitively; GCC 13 (Ubuntu
# 24.04, the DGX image) does not, and the build stops with "'uint32_t' has not
# been declared". Harmless on the older compilers.
cmake -S "${BUILD}" -B "${BUILD}/build" -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_CXX_FLAGS="-include cstdint"
cmake --build "${BUILD}/build" -j"$(nproc)"
cmake --install "${BUILD}/build"
ldconfig
rm -rf "${BUILD}"

echo "Livox-SDK2 installed. The ROS 2 wrapper is vendored separately:"
echo "  cd ugv/src/high_level/sensing"
echo "  git clone --depth 1 -b \${ROS_DISTRO} https://github.com/Livox-SDK/livox_ros_driver2.git"
