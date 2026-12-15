"""MCT443 track simulation.

  ros2 launch mct443_sim sim.launch.py                       # two-lane track with boxes
  ros2 launch mct443_sim sim.launch.py track:=single_lane    # single-lane task
  ros2 launch mct443_sim sim.launch.py headless:=true        # no Gazebo window

Spawn pose defaults to the start of the right lane (two_lane) or of the lane (single_lane).
This launch is only the simulated world + driver layer. robot_state_publisher (mct443_description) must run too;
mct443_bringup/bringup.launch.py starts both.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'mct443_sim'
# right-lane centre: half of (lane width 0.40 + tape 0.048)
DEFAULT_SPAWN = {'two_lane': (0.15, -0.224), 'single_lane': (0.15, 0.0)}


def setup(context):
    share = get_package_share_directory(PKG)
    track = LaunchConfiguration('track').perform(context)
    world = os.path.join(share, 'worlds', f'{track}_track.sdf')
    if not os.path.isfile(world):
        raise RuntimeError(f'unknown track "{track}" (use two_lane or single_lane)')

    x, y = DEFAULT_SPAWN[track]
    x = LaunchConfiguration('x').perform(context) or str(x)
    y = LaunchConfiguration('y').perform(context) or str(y)
    yaw = LaunchConfiguration('yaw').perform(context)

    gz_args = f'-r {world}' + (' -s --headless-rendering' if LaunchConfiguration('headless').perform(context) == 'true' else '')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'mct443_robot',
                            '-x', x, '-y', y, '-z', '0.01', '-Y', yaw])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(share, 'config', 'ros_gz_bridge.yaml'),
                               'use_sim_time': True}])

    # /world/<name>/set_pose: the dashboard's Reset puts the robot and the boxes back
    set_pose = Node(package='ros_gz_bridge', executable='parameter_bridge', name='set_pose_bridge', output='screen',
                    arguments=[f'/world/{track}_track/set_pose@ros_gz_interfaces/srv/SetEntityPose'])

    sonar = Node(package=PKG, executable='sonar_range_node.py', output='screen',
                 parameters=[{'use_sim_time': True}])

    return [gz, spawn, bridge, set_pose, sonar]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='two_lane', description='two_lane or single_lane'),
        DeclareLaunchArgument('x', default_value='', description='spawn x (m), empty = lane start'),
        DeclareLaunchArgument('y', default_value='', description='spawn y (m), empty = lane centre'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn yaw (rad)'),
        DeclareLaunchArgument('headless', default_value='false', description='run Gazebo without the GUI'),
        OpaqueFunction(function=setup),
    ])
