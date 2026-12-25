cmake_minimum_required(VERSION 3.8)
project(lanex_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf worlds config meshes DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sonar_range_node.py scripts/generate_track_worlds.py
  scripts/drive_mechanism_node.py scripts/wheel_odometry_node.py
  scripts/camera_calibration.py scripts/imu_error_node.py scripts/generate_calibration_world.py DESTINATION lib/${PROJECT_NAME})

ament_package()
