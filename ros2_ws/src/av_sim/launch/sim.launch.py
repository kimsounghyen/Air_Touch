"""자율주행차 Gazebo 시뮬레이션 실행
ros2 launch av_sim sim.launch.py [world:=test_arena.sdf] [rviz:=true] [cam_w:=640 cam_h:=480]
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('av_sim')
    world = LaunchConfiguration('world')
    use_rviz = LaunchConfiguration('rviz')

    desc_pkg = get_package_share_directory('av_description')
    # 실차와 같은 URDF (av_description 패키지) 를 사용
    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(desc_pkg, 'urdf', 'av_bot.urdf.xacro'),
        ' cam_w:=', LaunchConfiguration('cam_w'),
        ' cam_h:=', LaunchConfiguration('cam_h'),
        ' cam_fps:=', LaunchConfiguration('cam_fps'),
    ]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', PathJoinSubstitution([pkg, 'worlds', world])]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'av_bot',
                            '-x', '0', '-y', '-1.2', '-z', '0.01'])  # 아래쪽 차선 위에서 시작

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml'),
                               'use_sim_time': True}])

    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(use_rviz),
                arguments=['-d', os.path.join(desc_pkg, 'rviz', 'av_bot.rviz')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_arena.sdf'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('cam_w', default_value='640'),
        DeclareLaunchArgument('cam_h', default_value='480'),
        DeclareLaunchArgument('cam_fps', default_value='30'),
        gz, rsp, spawn, bridge, rviz,
    ])
