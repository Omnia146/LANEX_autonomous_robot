"""LANEX real robot base, on the Raspberry Pi: replaces Gazebo + ros_gz_bridge + drive_mechanism + sonar_range_node.

  ros2 launch lanex_robot robot.launch.py                     # base + camera
  ros2 launch lanex_robot robot.launch.py camera:=false       # base only (motor / odometry tests)
  ros2 launch lanex_robot robot.launch.py zed_pitch_deg:=8    # camera tilted 8 deg down (measure it)

Nodes
  robot_state_publisher   TF from lanex_sim's URDF (camera pose for the lane detector's bird's-eye view)
  lanex_base_bridge       ESP32 serial <-> /cmd_vel, /joint_states, /imu/data, /sonar/*/range
                          and /odom, the wheel odometry (publish_odom in robot.yaml)
  zed_uvc                 ZED Mini (UVC) left eye -> /zed/zed_node/left/image_rect_color + camera_info
Parameters: config/robot.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('lanex_robot'), 'config', 'robot.yaml')
    urdf = os.path.join(get_package_share_directory('lanex_sim'), 'urdf', 'robot.urdf.xacro')
    description = ParameterValue(
        Command(['xacro ', urdf, ' zed_pitch_deg:=', LaunchConfiguration('zed_pitch_deg')]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='true', description='start the ZED Mini node'),
        DeclareLaunchArgument('zed_pitch_deg', default_value='0', description='downward tilt of the ZED (deg)'),
        DeclareLaunchArgument('calib_file', default_value='/home/lanex/zed/SN10029877.conf', description='ZED factory calibration SN<serial>.conf ("" = none)'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description}]),
        Node(package='lanex_robot', executable='lanex_base_bridge.py', name='lanex_base_bridge', output='screen',
             parameters=[cfg]),
        Node(package='lanex_robot', executable='zed_uvc_node.py', name='zed_uvc', output='screen',
             parameters=[cfg, {'calib_file': LaunchConfiguration('calib_file')}],
             condition=IfCondition(LaunchConfiguration('camera'))),
    ])
