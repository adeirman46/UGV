cmake_minimum_required(VERSION 3.16)
project(ugv_navigation)

find_package(ament_cmake REQUIRED)

# Configuration and launch. Nav2's own nodes do the work; what is specific to
# this vehicle is the tuning, and the tuning is the part that is wrong when it
# drives into things.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
