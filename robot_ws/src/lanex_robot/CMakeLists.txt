cmake_minimum_required(VERSION 3.8)
project(lanex_robot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config firmware systemd web DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/lanex_base_bridge.py scripts/zed_uvc_node.py scripts/vision_node.py scripts/depth_obstacle.py scripts/web_gui_node.py DESTINATION lib/${PROJECT_NAME})

ament_package()
