cmake_minimum_required(VERSION 3.16)
project(ugv_localization)

find_package(ament_cmake REQUIRED)

# Configuration and launch only. The estimators themselves are FAST-LIO2 and
# robot_localization — both far better than anything written here would be, and
# both configured entirely from YAML. What this package owns is the CONFIGURATION,
# which is the part that is specific to this vehicle and the part that is wrong
# when the tree does not line up.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
