cmake_minimum_required(VERSION 3.8)
project(vishwa_rover_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config dds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/render_fastdds_profile.py
  scripts/setup_env.sh
  scripts/rover_start.sh
  scripts/rover_shutdown.sh
  scripts/validate_config
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config_validator test/test_config_validator.py TIMEOUT 30)
endif()

ament_package()
