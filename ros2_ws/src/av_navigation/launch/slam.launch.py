"""SLAM으로 지도 만들기 (slam_toolbox online async) + Nav2 (지도 만들면서 목표 주행 가능)

ros2 launch av_navigation slam.launch.py [world:=test_arena.sdf] [explore:=false] [nav:=true]
                                         [sim:=true] [rviz:=true] [headless:=false]

 - explore:=true 이면 프런티어 탐색 노드가 알아서 돌아다니며 지도를 채웁니다.
 - 지도 저장: ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
 - 실차에서는 sim:=false (라이다·odom·tf는 실차 드라이버가 냄)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('av_navigation')
    sim_pkg = get_package_share_directory('av_sim')
    bringup = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        condition=IfCondition(LaunchConfiguration('sim')),
        launch_arguments={'world': LaunchConfiguration('world'),
                          'headless': LaunchConfiguration('headless'),
                          'render_engine': LaunchConfiguration('render_engine'),
                          'cam_w': LaunchConfiguration('cam_w'),
                          'cam_h': LaunchConfiguration('cam_h'),
                          'cam_fps': LaunchConfiguration('cam_fps'),
                          'rviz': 'false'}.items())

    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                output='screen',
                parameters=[os.path.join(nav_pkg, 'config', 'slam_toolbox.yaml'),
                            {'use_sim_time': use_sim_time}])

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'navigation_launch.py')),
        condition=IfCondition(LaunchConfiguration('nav')),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': LaunchConfiguration('params_file'),
                          'autostart': 'true'}.items())

    explore = Node(package='av_navigation', executable='auto_explore.py', name='auto_explore',
                   output='screen', condition=IfCondition(LaunchConfiguration('explore')),
                   parameters=[{'use_sim_time': use_sim_time}])

    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(nav_pkg, 'rviz', 'nav.rviz')],
                parameters=[{'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_arena.sdf'),
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('explore', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('render_engine', default_value='ogre2'),
        DeclareLaunchArgument('cam_w', default_value='320'),
        DeclareLaunchArgument('cam_h', default_value='240'),
        DeclareLaunchArgument('cam_fps', default_value='10'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(nav_pkg, 'config', 'nav2_params.yaml')),
        sim,
        # Gazebo가 뜨고 /scan·tf가 나온 뒤에 시작
        TimerAction(period=5.0, actions=[slam, nav2, rviz]),
        TimerAction(period=15.0, actions=[explore]),
    ])
