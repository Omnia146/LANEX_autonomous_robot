"""Gazebo Harmonic + track world + robot spawn + ros_gz bridge + sim sensor adapter.
This is the ONLY sim-specific part of the system; it provides the same driver-layer
topics (/cmd_vel, /wheel/joint_states, /imu/data, /sonar/*, /camera/*) as the real robot."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory('mct443_sim')
    desc_share = get_package_share_directory('mct443_description')
    gz_share = get_package_share_directory('ros_gz_sim')
    world = os.path.join(sim_share, 'worlds', 'track.sdf')

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 2 ', world, ' ', LaunchConfiguration('gz_extra_args')],
                          'on_exit_shutdown': 'true'}.items())

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'mct443_robot', '-topic', '/robot_description',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-z', '0.01', '-Y', LaunchConfiguration('yaw')])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                  output='screen',
                  parameters=[{'config_file': os.path.join(sim_share, 'config', 'bridge.yaml'),
                               'use_sim_time': True}])

    adapter = Node(package='mct443_sim', executable='sim_sensor_adapter', output='screen',
                 parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='-2.0'),
        DeclareLaunchArgument('y', default_value='-2.4'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gz_extra_args', default_value='',
                              description='e.g. "-s --headless-rendering" for no GUI'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),
        gz, spawn, bridge, adapter,
    ])
