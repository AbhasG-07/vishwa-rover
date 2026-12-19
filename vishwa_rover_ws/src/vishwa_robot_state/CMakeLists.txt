cmake_minimum_required(VERSION 3.8)
project(vishwa_robot_state)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/robot_state DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_state test/test_state.py TIMEOUT 20)
endif()

ament_package()
