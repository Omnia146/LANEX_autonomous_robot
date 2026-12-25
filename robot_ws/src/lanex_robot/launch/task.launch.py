"""LANEX Task 1 / Task 2 on the real robot (run on the Raspberry Pi). Same nodes and tasks.yaml as the simulation.

  ros2 launch lanex_robot task.launch.py task:=task1                 # one lane, lane following
  ros2 launch lanex_robot task.launch.py task:=task2                 # two lanes, sonar lane changes
  ros2 launch lanex_robot task.launch.py task:=task1 speed:=0.25     # full speed (default 0.10 for first runs)

The robot waits for Start (dashboard on the laptop:  ros2 launch lanex_robot dashboard.launch.py task:=task1)
or:  ros2 topic pub -1 /lanex/command std_msgs/String "data: start"     Stop:  "data: stop"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    task = LaunchConfiguration('task').perform(context)
    if task not in ('task1', 'task2'):
        raise RuntimeError('task must be task1 or task2')
    cfg = os.path.join(get_package_share_directory('lanex_autonomy'), 'config', 'tasks.yaml')
    speed = float(LaunchConfiguration('speed').perform(context))
    autostart = LaunchConfiguration('autostart').perform(context) == 'true'
    sonar = LaunchConfiguration('sonar').perform(context) == 'true'
    # sonar:=false: no reading can be smaller than 0 m, so the robot never stops or changes lane for an obstacle
    no_sonar = {} if sonar else {'stop_distance': 0.0, 'obstacle_trigger': 0.0}
    return [
        LogInfo(msg='sonars: used' if sonar else
                'SONARS IGNORED (SONAR=off): the robot will NOT stop for obstacles. Keep a hand on Stop.'),
        # camera + lane detector in one program (nodes zed_uvc and lane_detector); no name= here, it would rename both
        Node(package='lanex_robot', executable='vision_node.py', output='screen',
             parameters=[os.path.join(get_package_share_directory('lanex_robot'), 'config', 'robot.yaml'), cfg,
                         {'calib_file': LaunchConfiguration('calib_file').perform(context)}]),
        Node(package='lanex_autonomy', executable='lane_follower_node.py', name='lane_follower', output='screen',
             parameters=[cfg, {'task': task, 'lane_change_enabled': task == 'task2', 'start_lane': 'right',
                               'autostart': autostart, 'speed': speed,
                               'max_manual_speed': 0.98, **no_sonar}]),
        Node(package='lanex_robot', executable='web_gui_node.py', name='web_gui', output='screen',
             parameters=[os.path.join(get_package_share_directory('lanex_robot'), 'config', 'robot.yaml')]),
    ]


def generate_launch_description():
    robot = os.path.join(get_package_share_directory('lanex_robot'), 'launch', 'robot.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='task1', description='task1 or task2'),
        DeclareLaunchArgument('speed', default_value='0.10', description='m/s while following (sim: 0.25)'),
        DeclareLaunchArgument('autostart', default_value='false', description='false = wait for Start'),
        DeclareLaunchArgument('sonar', default_value='true', description='false = ignore the ultrasonic sensors'),
        DeclareLaunchArgument('zed_pitch_deg', default_value='0'),
        DeclareLaunchArgument('calib_file', default_value='/home/lanex/zed/SN10029877.conf'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot),
                                 launch_arguments={'camera': 'false', 'zed_pitch_deg': LaunchConfiguration('zed_pitch_deg'),
                                                   'calib_file': LaunchConfiguration('calib_file')}.items()),
        OpaqueFunction(function=setup),
    ])
