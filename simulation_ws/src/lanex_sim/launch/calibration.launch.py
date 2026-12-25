"""ZED Mini calibration in Gazebo: calibration world (robot + movable checkerboard) and the calibration node.

  ros2 launch lanex_sim calibration.launch.py              # Gazebo window: watch the board move
  ros2 launch lanex_sim calibration.launch.py headless:=true poses:=40

Results in ~/lanex_calibration/: zed_calibration.yaml and calibration_report.png.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('lanex_sim'), 'launch', 'sim.launch.py')),
        launch_arguments={'track': 'calibration', 'headless': LaunchConfiguration('headless'),
                          'drive_errors': 'false'}.items())
    calib = Node(package='lanex_sim', executable='camera_calibration.py', name='zed_calibration', output='screen',
                 parameters=[{'poses': LaunchConfiguration('poses'), 'use_sim_time': True}])
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('poses', default_value='30', description='number of checkerboard views'),
        sim,
        TimerAction(period=8.0, actions=[calib]),
    ])
