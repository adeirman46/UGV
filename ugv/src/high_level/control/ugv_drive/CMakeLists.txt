cmake_minimum_required(VERSION 3.16)
project(ugv_drive)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/drive_node.py scripts/drive_calibrate.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_drive test/test_drive.py)
  ament_add_pytest_test(test_driver_lock test/test_driver_lock.py)
endif()

ament_package()
