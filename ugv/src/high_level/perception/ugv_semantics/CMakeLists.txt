cmake_minimum_required(VERSION 3.16)
project(ugv_semantics)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The schema, the VLM client, the novelty gate, SAM 3 and the risk composition
# are a Python package: the nodes, the bring-up tools in ugv/tools/semantics and
# the tests all import the same copy.
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/vlm_node.py
  scripts/risk_segmentation_node.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_semantics test/test_semantics.py)
endif()

ament_package()
