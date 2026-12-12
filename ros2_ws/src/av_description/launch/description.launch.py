"""robot_state_publisher로 URDF와 고정 TF(base_footprint → base_link → 센서들)를 발행한다.

ros2 launch av_description description.launch.py [use_sim_time:=false] [lidar_yaw:=0.0]
실차 bringup과 시뮬레이션 런치가 이 파일을 include 한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory('av_description'), 'urdf', 'av_bot.urdf.xacro')

    robot_description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' cam_w:=', LaunchConfiguration('cam_w'),
        ' cam_h:=', LaunchConfiguration('cam_h'),
        ' cam_fps:=', LaunchConfiguration('cam_fps'),
        ' lidar_yaw:=', LaunchConfiguration('lidar_yaw'),
    ]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'publish_frequency': 30.0,
        }],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cam_w', default_value='640'),
        DeclareLaunchArgument('cam_h', default_value='480'),
        DeclareLaunchArgument('cam_fps', default_value='30'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0',
                              description='라이다 0도 방향 보정 [rad]. 앞뒤가 반대면 3.14159'),
        rsp,
    ])
