cmake_minimum_required(VERSION 3.16)
project(ugv_segmentation)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/segmentation_node.py
  scripts/ground_projection_node.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
