cmake_minimum_required(VERSION 3.16)
project(ugv_vehicle_bus)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The reader and the status mapping are a Python package so the node and the tests share one copy.
# The decoding itself is RE.py's (scripts/high_level_control/RE_Speed_and_Battery), imported at run time.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/vehicle_bus_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bus test/test_bus.py)
endif()

ament_package()
