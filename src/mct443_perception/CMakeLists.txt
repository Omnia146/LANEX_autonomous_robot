cmake_minimum_required(VERSION 3.8)
project(mct443_perception)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(scripts/lane_vision.py)
install(PROGRAMS
  scripts/lane_detector_node.py
  scripts/obstacle_detector_node.py
  scripts/lane_vision.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
