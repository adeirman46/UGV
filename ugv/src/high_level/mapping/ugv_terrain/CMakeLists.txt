cmake_minimum_required(VERSION 3.16)
project(ugv_terrain)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/terrain_map_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_projection_cost test/test_projection_cost.py)
  ament_add_pytest_test(test_emc_map test/test_emc_map.py)
  ament_add_pytest_test(test_urdf_geometry test/test_urdf_geometry.py)
endif()

ament_package()
