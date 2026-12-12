"""Single entry point.  mode:=sim  -> Gazebo world + bridge
                       mode:=robot -> ZED Mini + micro-ROS agent + ESP32 base driver
Both then start the SAME autonomy stack with config/<mode>.yaml. No code changes."""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(pkg):
    return get_package_share_directory(pkg)


def has_pkg(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('sim', 'robot'):
        raise RuntimeError(f"mode must be 'sim' or 'robot', got '{mode}'")
    is_sim = mode == 'sim'
    params = LaunchConfiguration('params_file').perform(context) or \
        os.path.join(share('mct443_bringup'), 'config', f'{mode}.yaml')
    actions = [LogInfo(msg=f'[mct443] mode={mode} params={params}')]

    if is_sim:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('mct443_sim'), 'launch', 'sim_world.launch.py')),
            launch_arguments={'gz_extra_args': LaunchConfiguration('gz_extra_args').perform(context)}.items()))
        actions.append(Node(package='mct443_localization', executable='localization_evaluator',
                            parameters=[{'use_sim_time': True}]))
    else:
        # --- ESP32 over USB: micro-ROS agent + Jetson-side driver
        if has_pkg('micro_ros_agent'):
            actions.append(Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
                                arguments=['serial', '--dev', LaunchConfiguration('esp32_port').perform(context),
                                           '-b', '115200'], output='screen'))
        else:
            actions.append(LogInfo(msg='[mct443] micro_ros_agent not installed: ESP32 NOT connected '
                                       '(see README "Jetson setup")'))
        actions.append(Node(package='mct443_hardware', executable='base_driver', parameters=[params],
                            output='screen'))
        # --- ZED Mini (its IMU, odometry TF and URDF are disabled; our URDF owns the camera frames)
        try:
            zed = os.path.join(share('zed_wrapper'), 'launch', 'zed_camera.launch.py')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(zed),
                launch_arguments={'camera_model': 'zedm', 'camera_name': 'zed',
                                  'publish_urdf': 'false', 'publish_tf': 'false',
                                  'publish_map_tf': 'false', 'publish_imu_tf': 'false'}.items()))
        except PackageNotFoundError:
            actions.append(LogInfo(msg='[mct443] zed_wrapper not installed: camera NOT started'))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('mct443_bringup'), 'launch', 'autonomy.launch.py')),
        launch_arguments={'params_file': params, 'sim': 'true' if is_sim else 'false'}.items()))

    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', os.path.join(share('mct443_bringup'), 'rviz', 'mct443.rviz')],
                            parameters=[{'use_sim_time': is_sim}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description="'sim' or 'robot'"),
        DeclareLaunchArgument('params_file', default_value='',
                              description='override config/<mode>.yaml'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('esp32_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('gz_extra_args', default_value='',
                              description='e.g. "-s --headless-rendering" to run Gazebo without GUI'),
        OpaqueFunction(function=setup),
    ])
