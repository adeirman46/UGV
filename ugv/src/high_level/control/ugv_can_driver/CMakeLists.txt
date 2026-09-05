cmake_minimum_required(VERSION 3.16)
project(ugv_can_driver)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/can_telemetry_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
