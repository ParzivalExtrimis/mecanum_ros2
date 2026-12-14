cmake_minimum_required(VERSION 3.8)
project(mecanum_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(launch_testing_ament_cmake REQUIRED)
  # The PS5 mapping of joy_teleop.launch.py, on synthetic /joy (no pad needed).
  add_launch_test(test/test_ps5_teleop_launch.py TIMEOUT 60 ENV ROS_DOMAIN_ID=94)
endif()

ament_package()
