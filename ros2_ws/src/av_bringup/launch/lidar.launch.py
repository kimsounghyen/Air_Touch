"""YDLIDAR X4 PRO 드라이버만 실행 → /scan (frame: lidar_link).

  ros2 launch av_bringup lidar.launch.py [port:=/dev/ydlidar]
TF(base_link → lidar_link)는 robot_state_publisher(URDF)가 낸다. 라이다만 단독 확인할 때는 static_tf:=true.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('av_bringup'), 'config', 'ydlidar_x4pro.yaml')

    driver = Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
                  name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
                  respawn=True, respawn_delay=3.0,   # 라이다를 늦게 꽂거나 빠졌다 다시 꽂아도 재시작
                  parameters=[params, {'port': LaunchConfiguration('port')}])
    # URDF 없이 라이다만 볼 때: base_link 기준 스캔면 높이 (0.183 - 0.033 m)
    static_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                     arguments=['--z', '0.150', '--frame-id', 'base_link',
                                '--child-frame-id', 'lidar_link'],
                     condition=IfCondition(LaunchConfiguration('static_tf')))

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ydlidar'),
        DeclareLaunchArgument('static_tf', default_value='false'),
        driver,
        static_tf,
    ])
