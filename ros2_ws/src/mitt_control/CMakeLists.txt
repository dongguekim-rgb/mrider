cmake_minimum_required(VERSION 3.8)
project(mitt_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

# TEMPORARY joystick bridge until mitt_hardware exists.
install(PROGRAMS scripts/cmd_vel_to_dbw scripts/joy_steer_relay DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
