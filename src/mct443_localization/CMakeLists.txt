cmake_minimum_required(VERSION 3.8)
project(mct443_localization)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(scripts/localization_ekf.py)
install(PROGRAMS
  scripts/localization_node.py
  scripts/wheel_odometry_node.py
  scripts/localization_ekf.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
