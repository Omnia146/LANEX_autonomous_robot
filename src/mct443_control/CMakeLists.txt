cmake_minimum_required(VERSION 3.8)
project(mct443_control)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/lane_follower_node.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
