cmake_minimum_required(VERSION 3.16)
project(ugv_lidar)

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

add_library(${PROJECT_NAME}_component SHARED src/lidar_health_node.cpp)
target_include_directories(${PROJECT_NAME}_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_component ${DEPS})

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN "ugv_lidar::LidarHealthNode"
  EXECUTABLE lidar_health_component_node)

add_executable(lidar_health_node src/main.cpp)
target_link_libraries(lidar_health_node ${PROJECT_NAME}_component)
ament_target_dependencies(lidar_health_node ${DEPS})

# The vendor driver is optional at BUILD time on purpose: this package must
# compile on a machine that has never seen the Livox SDK, so that a workspace
# checkout builds for everyone and only the launch fails — with an explanation —
# on a machine that has no driver.
find_package(livox_ros_driver2 QUIET)
if(livox_ros_driver2_FOUND)
  message(STATUS "ugv_lidar: livox_ros_driver2 found — the full launch will work")
else()
  message(STATUS
    "ugv_lidar: livox_ros_driver2 NOT found. The health node still builds; "
    "lidar.launch.py will explain how to vendor the driver. See README.md")
endif()

install(TARGETS ${PROJECT_NAME}_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS lidar_health_node DESTINATION lib/${PROJECT_NAME})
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
