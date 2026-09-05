# Host tests for the low-level modules.
#
# Deliberately CMake and not `pio test`. The suites here exercise pure logic —
# a coordinate transform, a Kalman filter, a CAN protocol, tracked kinematics —
# none of
# which needs an MCU, and all of which needs to run on every push, on a laptop
# with no board plugged in, and in a CI container with no PlatformIO and no
# network. Anything that genuinely needs the hardware belongs in a `pio test`
# on-target suite, and there is nothing here that does.
#
#   cmake -S . -B build && cmake --build build -j && ctest --test-dir build --output-on-failure
#
# or just:  ../../../../scripts/build/test_low_level.sh

cmake_minimum_required(VERSION 3.16)
project(ugv_low_level_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# -Werror on purpose. These are the modules that also compile into the firmware,
# where a warning is the only notice you get before an int overflows on a part
# with no debugger attached.
add_compile_options(-Wall -Wextra -Werror)

set(MODULES ${CMAKE_CURRENT_SOURCE_DIR}/../modules)

# Only the Arduino-free translation units. imu_mra02.cpp and gnss_rtk.cpp talk to
# hardware and are firmware-only by construction — if either ever becomes
# testable here, that will be because it stopped depending on <Arduino.h>, which
# is exactly the refactor worth making.
add_library(ugv_transform  STATIC ${MODULES}/ugv_imu_mra02/src/imu_transform.cpp)
target_include_directories(ugv_transform PUBLIC ${MODULES}/ugv_imu_mra02/include)

add_library(ugv_ekf        STATIC ${MODULES}/ugv_ekf/src/ekf.cpp)
target_include_directories(ugv_ekf PUBLIC ${MODULES}/ugv_ekf/include)

# The chassis CAN protocol and the tracked-vehicle kinematics. Both are pure
# arithmetic over a documented wire format, which is exactly the kind of thing
# that is wrong in ways no amount of driving reveals — a byte order, an offset,
# a gear ratio. Neither touches <Arduino.h>.
add_library(ugv_can        STATIC ${MODULES}/ugv_can/src/j1939.cpp
                                  ${MODULES}/ugv_can/src/messages.cpp)
target_include_directories(ugv_can PUBLIC ${MODULES}/ugv_can/include)

add_library(ugv_track_odom STATIC ${MODULES}/ugv_track_odometry/src/track_odometry.cpp)
target_include_directories(ugv_track_odom PUBLIC ${MODULES}/ugv_track_odometry/include)

enable_testing()

function(ugv_test name)
  add_executable(${name} ${ARGN})
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME ${name} COMMAND ${name})
endfunction()

ugv_test(test_imu_transform test_imu_transform/test_imu_transform.cpp)
target_link_libraries(test_imu_transform PRIVATE ugv_transform)

ugv_test(test_ekf           test_ekf/test_ekf.cpp)
target_link_libraries(test_ekf PRIVATE ugv_ekf)

ugv_test(test_ugv_can       test_ugv_can/test_ugv_can.cpp)
target_link_libraries(test_ugv_can PRIVATE ugv_can)

ugv_test(test_track_odometry test_track_odometry/test_track_odometry.cpp)
target_link_libraries(test_track_odometry PRIVATE ugv_track_odom)

# Not C++, and it belongs here anyway: it checks that the SAME NUMBER written in
# the URDF, in Nav2's YAML, in the segmentation config and in the firmware still
# agrees with itself. Every assertion in it was wrong at some point, and none of
# them produced an error at runtime — they produced a vehicle that was
# confidently wrong.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  add_test(NAME test_geometry_consistency
           COMMAND ${Python3_EXECUTABLE}
                   ${CMAKE_CURRENT_SOURCE_DIR}/test_geometry/test_geometry_consistency.py)
endif()
