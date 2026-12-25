"""Autonomy node + debug GUI.

  ros2 launch lanex_autonomy autonomy.launch.py                    # with the sim already running
  ros2 launch lanex_autonomy autonomy.launch.py autostart:=true    # drive straight away
  ros2 launch lanex_autonomy autonomy.launch.py use_sim_time:=false gui:=false   # real robot (Jetson, headless)

Nodes: autonomy (lanes, driving), localization (encoders + IMU) and the dashboard. track:= picks the map and start pose.
"""
import json
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    cfg = os.path.join(get_package_share_directory('lanex_autonomy'), 'config', 'autonomy.yaml')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    track_file, init = '', {}
    try:
        track_file = os.path.join(get_package_share_directory('lanex_sim'), 'worlds',
                                  LaunchConfiguration('track').perform(context) + '_track.json')
        with open(track_file) as f:
            init = dict(zip(('init_x', 'init_y', 'init_yaw'), json.load(f)['start']))
    except (PackageNotFoundError, OSError):
        pass                                    # no simulation package here: default map and start pose
    return [
        Node(package='lanex_autonomy', executable='autonomy_node.py', name='lanex_autonomy', output='screen',
             parameters=[cfg, {'use_sim_time': sim_time,
                               'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool)}]),
        Node(package='lanex_autonomy', executable='localization_node.py', name='lanex_localization', output='screen',
             parameters=[cfg, {'use_sim_time': sim_time, **init}]),
        Node(package='lanex_autonomy', executable='debug_gui.py', name='lanex_debug_gui', output='screen',
             parameters=[{'use_sim_time': sim_time, 'track_file': track_file}],
             condition=IfCondition(LaunchConfiguration('gui'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('track', default_value='two_lane', description='two_lane or single_lane'),
        OpaqueFunction(function=setup),
    ])
