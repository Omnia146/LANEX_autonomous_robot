"""Shortcut: ros2 launch mct443_bringup task1.launch.py [mode:=sim|robot] [gui:=false] [headless:=true] ...
= ros2 launch mct443_bringup bringup.launch.py task:=task1"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ARGS = {'mode': 'sim', 'gui': 'true', 'camera_view': 'false', 'headless': 'false', 'autostart': 'true',
        'params_file': '', 'esp32_port': '/dev/ttyUSB0'}


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('mct443_bringup'), 'launch', 'bringup.launch.py')
    forwarded = {k: LaunchConfiguration(k) for k in ARGS}
    forwarded['task'] = 'task1'
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup), launch_arguments=forwarded.items())])
