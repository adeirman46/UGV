cmake_minimum_required(VERSION 3.16)
project(ugv_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/McuStatus.msg
  msg/FusedFix.msg
  msg/VehicleCommand.msg
  msg/TerrainRegion.msg
  msg/TerrainAssessment.msg
  DEPENDENCIES std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
