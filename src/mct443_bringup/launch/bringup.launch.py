"""MCT443 single entry point: the same nodes in simulation and on the real robot.

  ros2 launch mct443_bringup bringup.launch.py mode:=sim   task:=task1   # Gazebo, one lane, lane following
  ros2 launch mct443_bringup bringup.launch.py mode:=sim   task:=task2   # Gazebo, two lanes, obstacle lane changes
  ros2 launch mct443_bringup bringup.launch.py mode:=robot task:=task2   # Jetson: ZED Mini + ESP32 (micro-ROS)

Options: gui:=false (no dashboard), camera_view:=true (rqt_image_view on /lane/debug/image),
headless:=true (sim, no Gazebo window), autostart:=false (wait for Start), params_file:=<yaml> (override config),
esp32_port:=/dev/ttyUSB0 (robot).

mode only chooses the DRIVER LAYER and the YAML file:
  sim   -> Gazebo + ros_gz_bridge + sonar_range_node                 + config/sim.yaml
  robot -> zed_wrapper + micro_ros_agent + base_driver + wheel_odometry + config/robot.yaml
Both give the same topics (/zed/zed_node/left/*, /sonar/*/range, /imu/data, /joint_states, /odom + TF, /cmd_vel),
so lane_detector, obstacle_detector, lane_follower, mct443_localization and the dashboard run unchanged.
"""
import json
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TASKS = {  # task -> (track, lane changes)
    'task1': ('single_lane', False),
    'task2': ('two_lane', True),
}
# pip packages in ~/.local (OpenCV, NumPy 2) break Qt and cv_bridge: keep them out of the GUI tools
CLEAN_ENV = {'PYTHONNOUSERSITE': '1'}


def share(pkg):
    return get_package_share_directory(pkg)


def has_pkg(pkg):
    try:
        share(pkg)
        return True
    except PackageNotFoundError:
        return False


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    mode, task = arg('mode'), arg('task')
    if mode not in ('sim', 'robot'):
        raise RuntimeError(f"mode must be 'sim' or 'robot', got '{mode}'")
    if task not in TASKS:
        raise RuntimeError(f"task must be one of {list(TASKS)}, got '{task}'")
    track, lane_changes = TASKS[task]
    sim = mode == 'sim'
    params = arg('params_file') or os.path.join(share('mct443_bringup'), 'config', f'{mode}.yaml')
    track_file = os.path.join(share('mct443_sim'), 'worlds', f'{track}_track.json')
    with open(track_file) as f:
        init = dict(zip(('init_x', 'init_y', 'init_yaw'), json.load(f)['start']))
    autostart = arg('autostart').lower() == 'true'
    gui = arg('gui').lower() == 'true'

    out = [LogInfo(msg=f'[mct443] mode={mode} task={task} track={track} params={params}')]
    out.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('mct443_description'), 'launch', 'description.launch.py')),
        launch_arguments={'use_sim_time': str(sim).lower()}.items()))

    # ---------------- driver layer ----------------
    if sim:
        out.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('mct443_sim'), 'launch', 'sim.launch.py')),
            launch_arguments={'track': track, 'headless': arg('headless')}.items()))
    else:
        if has_pkg('micro_ros_agent'):
            out.append(Node(package='micro_ros_agent', executable='micro_ros_agent', name='micro_ros_agent',
                            arguments=['serial', '--dev', arg('esp32_port'), '-b', '115200'], output='screen'))
        else:
            out.append(LogInfo(msg='[mct443] micro_ros_agent not installed: ESP32 NOT connected (README "Jetson setup")'))
        out.append(Node(package='mct443_hardware', executable='base_driver', parameters=[params], output='screen'))
        out.append(Node(package='mct443_localization', executable='wheel_odometry_node.py', name='wheel_odometry',
                        parameters=[params], output='screen'))
        if has_pkg('zed_wrapper'):
            # ZED IMU, odometry/TF and URDF off: our URDF owns the camera frames, the BNO085 is the IMU
            out.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share('zed_wrapper'), 'launch', 'zed_camera.launch.py')),
                launch_arguments={'camera_model': 'zedm', 'camera_name': 'zed', 'publish_urdf': 'false',
                                  'publish_tf': 'false', 'publish_map_tf': 'false',
                                  'publish_imu_tf': 'false'}.items()))
        else:
            out.append(LogInfo(msg='[mct443] zed_wrapper not installed: camera NOT started'))

    # ---------------- platform-independent nodes ----------------
    nodes = [
        Node(package='mct443_perception', executable='lane_detector_node.py', name='lane_detector',
             parameters=[params], output='screen'),
        Node(package='mct443_perception', executable='obstacle_detector_node.py', name='obstacle_detector',
             parameters=[params], output='screen'),
        Node(package='mct443_control', executable='lane_follower_node.py', name='lane_follower', output='screen',
             parameters=[params, {'task': task, 'lane_change_enabled': lane_changes, 'start_lane': 'right',
                                  'autostart': autostart}]),
        Node(package='mct443_localization', executable='localization_node.py', name='mct443_localization',
             parameters=[params, init], output='screen'),
    ]
    if gui:
        nodes.append(Node(
            package='mct443_dashboard', executable='debug_gui.py', name='mct443_debug_gui', output='screen',
            additional_env=CLEAN_ENV,
            parameters=[{'use_sim_time': sim, 'track_file': track_file, 'state_topic': '/lane_follower/state',
                         'overlay_topic': '/lane/debug/image', 'bev_topic': '/lane/debug/bev',
                         'autonomy_node': '/lane_follower', 'detector_node': '/lane_detector',
                         'change_at_init': 1.5}]))
    if arg('camera_view').lower() == 'true':
        nodes.append(Node(package='rqt_image_view', executable='rqt_image_view', name='lane_view', output='log',
                          arguments=['/lane/debug/image'], additional_env=CLEAN_ENV))
    # in sim, give Gazebo time to load and spawn the robot before the robot starts driving
    out.append(TimerAction(period=8.0, actions=nodes) if sim else TimerAction(period=1.0, actions=nodes))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description="'sim' or 'robot'"),
        DeclareLaunchArgument('task', default_value='task2', description="'task1' (one lane) or 'task2' (two lanes, obstacles)"),
        DeclareLaunchArgument('params_file', default_value='', description='override config/<mode>.yaml'),
        DeclareLaunchArgument('gui', default_value='true', description='open the MCT443 dashboard'),
        DeclareLaunchArgument('camera_view', default_value='false', description='rqt_image_view on /lane/debug/image'),
        DeclareLaunchArgument('headless', default_value='false', description='sim: no Gazebo window'),
        DeclareLaunchArgument('autostart', default_value='true', description='drive as soon as the lane is seen'),
        DeclareLaunchArgument('esp32_port', default_value='/dev/ttyUSB0', description='robot: ESP32 serial port'),
        OpaqueFunction(function=setup),
    ])
