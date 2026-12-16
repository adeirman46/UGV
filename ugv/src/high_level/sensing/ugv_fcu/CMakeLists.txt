cmake_minimum_required(VERSION 3.16)
project(ugv_fcu)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The conversions and the link are a Python package so the node, the probe
# tool (ugv/tools/monitor/fcu_probe.py) and the tests share one copy.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/fcu_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_conversions test/test_conversions.py)
  ament_add_pytest_test(test_px4_setup test/test_px4_setup.py)
  ament_add_pytest_test(test_link_eth test/test_link_eth.py)
endif()

ament_package()
