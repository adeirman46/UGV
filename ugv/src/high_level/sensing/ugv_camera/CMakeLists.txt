cmake_minimum_required(VERSION 3.16)
project(ugv_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(diagnostic_msgs REQUIRED)

set(DEPS rclcpp rclcpp_components sensor_msgs diagnostic_updater diagnostic_msgs)

add_library(${PROJECT_NAME}_component SHARED src/camera_health_node.cpp)
target_include_directories(${PROJECT_NAME}_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_component ${DEPS})

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "ugv_camera::CameraHealthNode"
  EXECUTABLE camera_health_component_node)

add_executable(camera_health_node src/main.cpp)
target_link_libraries(camera_health_node ${PROJECT_NAME}_component)
ament_target_dependencies(camera_health_node ${DEPS})

# The camera DRIVER is v4l2_camera, from ros-${ROS_DISTRO}-v4l2-camera. It is not
# reimplemented here: it already handles V4L2 formats, controls and camera_info,
# and a second implementation would be a second thing to keep correct. What this
# package adds is the four-camera configuration and the health monitoring, which
# is what a driver deliberately does not do.
find_package(v4l2_camera QUIET)
if(NOT v4l2_camera_FOUND)
  message(STATUS
    "ugv_camera: v4l2_camera not found. The health node still builds; "
    "cameras.launch.py explains what to install.")
endif()

install(TARGETS ${PROJECT_NAME}_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS camera_health_node DESTINATION lib/${PROJECT_NAME})

# The capture node is Python: it is a cv2.VideoCapture loop and a memcpy into a
# sensor_msgs/Image, and writing that in C++ buys nothing a profiler can find.
# Installed with install(PROGRAMS) rather than ament_python because this package
# is ament_cmake for the C++ health node — the two coexist fine, and splitting
# the package in two to satisfy a build system would be the tail wagging the dog.
# ipcam_node.py: the IP cameras (RTSP) the same way, as JPEG for the operator console.
install(PROGRAMS scripts/capture_node.py scripts/v4l2_devices.py scripts/ipcam_node.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_component)
ament_export_dependencies(${DEPS})
ament_package()
