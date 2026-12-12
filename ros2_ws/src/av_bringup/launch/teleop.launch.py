"""게임패드 텔레옵 (USB/블루투스 게임패드, 선택 사항).

  ros2 launch av_bringup teleop.launch.py
LB를 누르고 있는 동안 왼쪽 스틱으로 운전, RB를 같이 누르면 빠르게.
키보드로 운전하려면 별도 터미널에서:  ros2 run av_bringup teleop_keyboard.sh
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('av_bringup'), 'config', 'teleop_joy.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('joy_dev', default_value='0'),
        Node(package='joy', executable='joy_node', name='joy_node',
             parameters=[{'device_id': LaunchConfiguration('joy_dev'),
                          'deadzone': 0.1, 'autorepeat_rate': 20.0}]),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
             parameters=[params]),
    ])
