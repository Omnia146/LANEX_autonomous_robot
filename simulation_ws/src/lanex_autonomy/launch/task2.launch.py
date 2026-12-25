"""Task 2: two 40 cm lanes, 10 m long. Start in the right lane; obstacle in the right lane at 4 m and in the
left lane at 8 m. The sonars see each obstacle and the robot changes lane around it, guided by the camera.

  ros2 launch lanex_autonomy task2.launch.py                   # Gazebo + nodes + dashboard (live lane detection)
  ros2 launch lanex_autonomy task2.launch.py gui:=false camera_view:=true   # plain rqt_image_view instead of the dashboard
  ros2 launch lanex_autonomy task2.launch.py headless:=true    # no Gazebo window
  ros2 launch lanex_autonomy task2.launch.py drive_errors:=false   # ideal motors and wheels
  ros2 launch lanex_autonomy task2.launch.py imu_errors:=false     # ideal IMU (default: the real MPU6050's drift)
  ros2 launch lanex_autonomy task2.launch.py tilt_deg:=25 offset_y:=0.05   # corner case: put down at an angle
  ros2 launch lanex_autonomy task2.launch.py autostart:=false  # wait for:  ros2 topic pub -1 /lanex/command std_msgs/String "data: start"

Nodes started here (see rqt_graph):
  Gazebo + ros_gz_bridge   simulated robot: camera, sonars, IMU, wheel odometry /odom, /cmd_vel
  robot_state_publisher    TF of the robot (camera pose for the bird's-eye view)
  sonar_range_node         sonar ray fans -> sensor_msgs/Range
  drive_mechanism          /cmd_vel -> motor model with errors -> /motor/cmd_vel (Gazebo wheels)
  wheel_odometry           encoder ticks (/joint_states) -> /odom + TF odom->base_footprint
  imu_error                Gazebo IMU -> the real MPU6050's errors -> /imu/data
  lane_detector            camera image -> /lane/lines + /lane/debug/image (live view)
  lane_follower            /lane/lines + sonars + /odom -> /cmd_vel
  lanex_debug_gui         dashboard: live overlay / bird-eye / raw camera, sonars, Start/Stop/Manual, tuning, event log
  lanex_localization      encoders + IMU EKF for the dashboard's Localization tab (the driving does not use it)
  rqt_image_view           optional (camera_view:=true): shows /lane/debug/image
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TASK = 'task2'
TRACK = 'two_lane'
LANE_CHANGES = True
# pip packages in ~/.local (OpenCV, NumPy 2) break Qt and cv_bridge: keep them out of the GUI tools
CLEAN_ENV = {'PYTHONNOUSERSITE': '1'}


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('lanex_autonomy'), 'config', 'tasks.yaml')
    sim = os.path.join(get_package_share_directory('lanex_sim'), 'launch', 'sim.launch.py')
    track_file = os.path.join(get_package_share_directory('lanex_sim'), 'worlds', f'{TRACK}_track.json')
    with open(track_file) as f:
        init = dict(zip(('init_x', 'init_y', 'init_yaw'), json.load(f)['start']))
    gui = IfCondition(LaunchConfiguration('gui'))
    autostart = ParameterValue(LaunchConfiguration('autostart'), value_type=bool)
    nodes = [
        Node(package='lanex_autonomy', executable='lane_detector_node.py', name='lane_detector', output='screen',
             parameters=[cfg, {'use_sim_time': True}]),
        Node(package='lanex_autonomy', executable='lane_follower_node.py', name='lane_follower', output='screen',
             parameters=[cfg, {'use_sim_time': True, 'task': TASK, 'lane_change_enabled': LANE_CHANGES,
                               'start_lane': 'right', 'autostart': autostart}]),
        Node(package='lanex_autonomy', executable='debug_gui.py', name='lanex_debug_gui', output='screen',
             additional_env=CLEAN_ENV, condition=gui,
             parameters=[{'use_sim_time': True, 'track_file': track_file, 'state_topic': '/lane_follower/state',
                          'overlay_topic': '/lane/debug/image', 'bev_topic': '/lane/debug/bev',
                          'autonomy_node': '/lane_follower', 'detector_node': '/lane_detector',
                          'change_at_init': 1.5}]),
        Node(package='lanex_autonomy', executable='localization_node.py', name='lanex_localization', output='screen',
             condition=gui, parameters=[os.path.join(get_package_share_directory('lanex_autonomy'), 'config',
                                                     'autonomy.yaml'), {'use_sim_time': True, **init,
                                                     'use_camera_heading': ParameterValue(LaunchConfiguration('camera_heading'), value_type=bool)}]),
        Node(package='rqt_image_view', executable='rqt_image_view', name='lane_view', output='log',
             arguments=['/lane/debug/image'], additional_env=CLEAN_ENV,
             condition=IfCondition(LaunchConfiguration('camera_view'))),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='true = no Gazebo window'),
        DeclareLaunchArgument('drive_errors', default_value='true',
                              description='motor / wheel errors (lanex_sim/config/drive_errors.yaml); false = ideal'),
        DeclareLaunchArgument('imu_errors', default_value='true',
                              description='real MPU6050 errors: gyro drift growing with speed, no compass; false = ideal IMU'),
        DeclareLaunchArgument('tilt_deg', default_value='0',
                              description='corner case: robot starts turned by this angle in the lane (deg, + = left)'),
        DeclareLaunchArgument('offset_y', default_value='0',
                              description='corner case: robot starts this far left (+) / right (-) of the lane centre (m)'),
        DeclareLaunchArgument('camera_heading', default_value='true',
                              description='EKF corrects its heading with the lane direction seen by the camera'),
        DeclareLaunchArgument('autostart', default_value='true', description='drive as soon as the lane is seen'),
        DeclareLaunchArgument('gui', default_value='true', description='open the LANEX dashboard'),
        DeclareLaunchArgument('camera_view', default_value='false', description='also open rqt_image_view on /lane/debug/image'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim),
                                 launch_arguments={'track': TRACK, 'headless': LaunchConfiguration('headless'),
                                                   'drive_errors': LaunchConfiguration('drive_errors'),
                                                   'imu_errors': LaunchConfiguration('imu_errors'),
                                                   'tilt_deg': LaunchConfiguration('tilt_deg'),
                                                   'offset_y': LaunchConfiguration('offset_y')}.items()),
        # give Gazebo time to load and spawn the robot before the robot starts driving
        TimerAction(period=8.0, actions=nodes),
    ])
