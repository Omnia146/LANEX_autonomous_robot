"""LANEX track simulation.

  ros2 launch lanex_sim sim.launch.py                       # two-lane track with boxes
  ros2 launch lanex_sim sim.launch.py track:=single_lane    # single-lane task
  ros2 launch lanex_sim sim.launch.py robot_file:=/abs/path/my_robot.urdf.xacro   # another robot (default: urdf/robot.urdf.xacro, from the Inventor CAD)
  ros2 launch lanex_sim sim.launch.py headless:=true        # no Gazebo window

Spawn pose defaults to the start of the right lane (two_lane) or of the lane (single_lane).
"""
import math
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

PKG = 'lanex_sim'
# right-lane centre: half of (lane width 0.40 + tape 0.048)
DEFAULT_SPAWN = {'two_lane': (0.15, -0.224), 'single_lane': (0.15, 0.0), 'calibration': (0.0, 0.0)}


def setup(context):
    share = get_package_share_directory(PKG)
    track = LaunchConfiguration('track').perform(context)
    world = os.path.join(share, 'worlds', f'{track}_track.sdf')
    if not os.path.isfile(world):
        raise RuntimeError(f'unknown track "{track}" (use two_lane, single_lane or calibration)')

    robot_file = LaunchConfiguration('robot_file').perform(context) or os.path.join(share, 'urdf', 'robot.urdf.xacro')
    x, y = DEFAULT_SPAWN[track]
    x = LaunchConfiguration('x').perform(context) or str(x)
    y = LaunchConfiguration('y').perform(context) or str(y)
    yaw = LaunchConfiguration('yaw').perform(context)
    # corner case: robot put down at an angle and/or off the lane centre
    tilt = float(LaunchConfiguration('tilt_deg').perform(context) or 0.0)
    offset = float(LaunchConfiguration('offset_y').perform(context) or 0.0)
    yaw = str(float(yaw) + math.radians(tilt))
    y = str(float(y) + offset)

    gz_args = f'-r {world}' + (' -s --headless-rendering' if LaunchConfiguration('headless').perform(context) == 'true' else '')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    # drive-mechanism errors (config/drive_errors.yaml): physical wheel sizes go into the URDF, the rest to the nodes
    errors_on = LaunchConfiguration('drive_errors').perform(context) == 'true'
    err_file = os.path.join(share, 'config', 'drive_errors.yaml')
    with open(os.path.join(share, 'config', 'wheel_sizes.yaml')) as f:
        wheels = yaml.safe_load(f)['wheels']
    xacro_args = ''.join(f' {k}:={v}' for k, v in wheels.items()) if errors_on else ''
    description = ParameterValue(Command(['xacro ', robot_file, xacro_args]), value_type=str)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'lanex_robot',
                            '-x', x, '-y', y, '-z', '0.01', '-Y', yaw])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(share, 'config', 'ros_gz_bridge.yaml'),
                               'use_sim_time': True}])

    # /world/<name>/set_pose: the dashboard's Reset puts the robot and the boxes back
    set_pose = Node(package='ros_gz_bridge', executable='parameter_bridge', name='set_pose_bridge', output='screen',
                    arguments=[f'/world/{track}_track/set_pose@ros_gz_interfaces/srv/SetEntityPose'])

    sonar = Node(package=PKG, executable='sonar_range_node.py', output='screen',
                 parameters=[{'use_sim_time': True}])

    # robot "hardware" nodes: motor driver with errors, and encoder odometry (/odom, TF odom->base_footprint)
    drive = Node(package=PKG, executable='drive_mechanism_node.py', name='drive_mechanism', output='screen',
                 parameters=[err_file, {'use_sim_time': True, 'enabled': errors_on}])
    odom = Node(package=PKG, executable='wheel_odometry_node.py', name='wheel_odometry', output='screen',
                parameters=[err_file, {'use_sim_time': True}])

    imu = Node(package=PKG, executable='imu_error_node.py', name='imu_error', output='screen',
               parameters=[err_file, {'use_sim_time': True,
                                      'enabled': LaunchConfiguration('imu_errors').perform(context) == 'true'}])

    return [gz, rsp, spawn, bridge, set_pose, sonar, drive, odom, imu]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='two_lane', description='two_lane or single_lane'),
        DeclareLaunchArgument('robot_file', default_value='', description='URDF/xacro of the robot (default: robot from the Inventor CAD)'),
        DeclareLaunchArgument('x', default_value='', description='spawn x (m), empty = lane start'),
        DeclareLaunchArgument('y', default_value='', description='spawn y (m), empty = lane centre'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='spawn yaw (rad)'),
        DeclareLaunchArgument('tilt_deg', default_value='0', description='corner case: start turned by this angle (deg, + = left)'),
        DeclareLaunchArgument('offset_y', default_value='0', description='corner case: start this far left of the lane centre (m)'),
        DeclareLaunchArgument('headless', default_value='false', description='run Gazebo without the GUI'),
        DeclareLaunchArgument('imu_errors', default_value='true',
                              description='true = the real MPU6050 errors (gyro drift growing with speed, no compass)'),
        DeclareLaunchArgument('drive_errors', default_value='true',
                              description='true = motor/wheel errors of config/drive_errors.yaml, false = ideal drive'),
        OpaqueFunction(function=setup),
    ])
