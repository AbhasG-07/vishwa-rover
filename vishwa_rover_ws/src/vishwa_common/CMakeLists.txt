cmake_minimum_required(VERSION 3.8)
project(vishwa_common)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_protocol test/test_protocol.py TIMEOUT 20)
  ament_add_pytest_test(test_qos test/test_qos.py TIMEOUT 20)
  ament_add_pytest_test(test_cameras test/test_cameras.py TIMEOUT 20)
endif()

ament_package()
