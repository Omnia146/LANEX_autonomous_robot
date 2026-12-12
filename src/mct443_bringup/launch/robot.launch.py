"""Shortcut for: ros2 launch mct443_bringup bringup.launch.py mode:=robot"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('mct443_bringup'), 'launch', 'bringup.launch.py')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup), launch_arguments={'mode': 'robot'}.items())])
