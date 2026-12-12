"""하드웨어 없이 모델만 RViz로 확인 (바퀴는 슬라이더로 돌려 볼 수 있음).

ros2 launch av_description display.launch.py [gui:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('av_description')
    gui = LaunchConfiguration('gui')

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'description.launch.py')))

    jsp = Node(package='joint_state_publisher', executable='joint_state_publisher',
               condition=UnlessCondition(gui))
    jsp_gui = Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
                   condition=IfCondition(gui))
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', os.path.join(pkg, 'rviz', 'av_bot.rviz'),
                           '-f', 'base_footprint'])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='true면 바퀴 관절 슬라이더 창을 띄움 (joint_state_publisher_gui 필요)'),
        description, jsp, jsp_gui, rviz,
    ])
