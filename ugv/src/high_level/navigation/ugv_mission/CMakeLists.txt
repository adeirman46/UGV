cmake_minimum_required(VERSION 3.16)
project(ugv_mission)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/mission_node.py scripts/osm_fetch.py scripts/vision_path_node.py scripts/override_recorder_node.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mission test/test_mission.py)
  ament_add_pytest_test(test_vision_path test/test_vision_path.py)
  ament_add_pytest_test(test_override_log test/test_override_log.py)
  ament_add_pytest_test(test_heading_cal test/test_heading_cal.py)
  ament_add_pytest_test(test_logging test/test_logging.py)
endif()

ament_package()
