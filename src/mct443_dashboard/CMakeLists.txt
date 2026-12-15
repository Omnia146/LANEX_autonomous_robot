cmake_minimum_required(VERSION 3.8)
project(mct443_dashboard)
find_package(ament_cmake REQUIRED)
install(PROGRAMS
  scripts/debug_gui.py
  scripts/localization_tab.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
