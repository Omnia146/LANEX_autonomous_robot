"""robot_state_publisher for the CAD robot (TF of every sensor). Used by both sim and robot bringup."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default = PathJoinSubstitution([FindPackageShare('mct443_description'), 'urdf', 'robot.urdf.xacro'])
    desc = ParameterValue(Command(['xacro ', LaunchConfiguration('robot_file')]), value_type=str)
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('robot_file', default_value=default),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': desc, 'use_sim_time': use_sim_time}]),
    ])
