"""robot_state_publisher for the MCT443 robot (used by both sim and hardware bringup)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    xacro_file = PathJoinSubstitution([FindPackageShare('mct443_description'), 'urdf', 'robot.urdf.xacro'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file, ' sim:=', sim]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
             remappings=[('/joint_states', '/wheel/joint_states')],
             output='screen'),
    ])
