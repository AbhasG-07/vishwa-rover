cmake_minimum_required(VERSION 3.8)
project(vishwa_safety)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/safety_manager DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_safety_core test/test_safety_core.py TIMEOUT 20)
endif()

ament_package()
