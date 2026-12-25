"""LANEX dashboard for the real robot, on the laptop (the robot runs task.launch.py on the Pi).

  ros2 launch lanex_robot dashboard.launch.py task:=task1

Laptop and Pi must share ROS_DOMAIN_ID (default 0) and see each other on the Ethernet cable.
Starts the dashboard (Start / Stop / Manual, live lane view) and the encoder + IMU EKF for its Localization tab.
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CLEAN_ENV = {'PYTHONNOUSERSITE': '1'}   # pip OpenCV / NumPy 2 in ~/.local break Qt on the laptop
TRACKS = {'task1': 'single_lane', 'task2': 'two_lane'}


def setup(context):
    task = LaunchConfiguration('task').perform(context)
    track_file = os.path.join(get_package_share_directory('lanex_sim'), 'worlds', f'{TRACKS[task]}_track.json')
    with open(track_file) as f:
        init = dict(zip(('init_x', 'init_y', 'init_yaw'), json.load(f)['start']))
    loc_cfg = os.path.join(get_package_share_directory('lanex_autonomy'), 'config', 'autonomy.yaml')
    real_sensors = {'gyro_noise': 0.0, 'gyro_bias': 0.0, 'compass_noise': 0.0, 'compass_bias': 0.0,
                    'enc_noise': 0.0, 'enc_scale_error': 0.0, 'use_compass': False}
    return [
        Node(package='lanex_autonomy', executable='debug_gui.py', name='lanex_debug_gui', output='screen',
             additional_env=CLEAN_ENV,
             parameters=[{'track_file': track_file, 'state_topic': '/lane_follower/state',
                          'overlay_topic': '/lane/debug/image', 'bev_topic': '/lane/debug/bev',
                          'autonomy_node': '/lane_follower', 'detector_node': '/lane_detector',
                          'change_at_init': 1.5}]),
        Node(package='lanex_autonomy', executable='localization_node.py', name='lanex_localization', output='screen',
             parameters=[loc_cfg, {**init, **real_sensors}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='task1', description='task1 or task2'),
        OpaqueFunction(function=setup),
    ])
