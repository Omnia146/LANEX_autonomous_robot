"""Platform-independent autonomy stack: description, perception, localization, control.
Started by bringup.launch.py for both mode:=sim and mode:=robot."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    sim = LaunchConfiguration('sim')

    def node(pkg, exe, name=None):
        return Node(package=pkg, executable=exe, name=name or exe, parameters=[params], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('sim', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('mct443_description'), 'launch', 'description.launch.py'])),
            launch_arguments={'sim': sim, 'use_sim_time': sim}.items()),
        node('mct443_perception', 'lane_detector'),
        node('mct443_perception', 'obstacle_detector'),
        node('mct443_localization', 'wheel_odometry'),
        node('robot_localization', 'ekf_node', 'ekf_filter_node'),
        node('mct443_control', 'lane_controller'),
    ])
