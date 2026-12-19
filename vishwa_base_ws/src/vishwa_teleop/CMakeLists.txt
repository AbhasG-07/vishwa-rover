cmake_minimum_required(VERSION 3.8)
project(vishwa_teleop)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/teleop_node scripts/joystick_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_core test/test_core.py TIMEOUT 20)
  ament_add_pytest_test(test_joystick_core test/test_joystick_core.py TIMEOUT 20)
  ament_add_pytest_test(test_joystick_device test/test_joystick_device.py TIMEOUT 20)
endif()

ament_package()
