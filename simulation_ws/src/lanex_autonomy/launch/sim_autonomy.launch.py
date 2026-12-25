"""Everything at once: Gazebo track + autonomy node + debug GUI.

  ros2 launch lanex_autonomy sim_autonomy.launch.py                  # press Start in the GUI
  ros2 launch lanex_autonomy sim_autonomy.launch.py autostart:=true track:=single_lane
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('lanex_sim'), 'launch', 'sim.launch.py')
    aut = os.path.join(get_package_share_directory('lanex_autonomy'), 'launch', 'autonomy.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='two_lane'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim),
                                 launch_arguments={'track': LaunchConfiguration('track'),
                                                   'headless': LaunchConfiguration('headless')}.items()),
        TimerAction(period=8.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(aut),
            launch_arguments={'track': LaunchConfiguration('track'),
                              'autostart': LaunchConfiguration('autostart'),
                              'gui': LaunchConfiguration('gui')}.items())]),
    ])
