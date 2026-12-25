cmake_minimum_required(VERSION 3.8)
project(lanex_autonomy)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/lane_vision.py
  scripts/lane_keeper.py
  scripts/autonomy_node.py
  scripts/localization_ekf.py
  scripts/localization_node.py
  scripts/localization_tab.py
  scripts/debug_gui.py
  scripts/lane_detector_node.py
  scripts/lane_follower_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
