"""카메라 차선 인식 + 차선 추종

ros2 launch av_lane lane_following.launch.py [sim:=true] [follow:=true] [rviz:=true] [headless:=false]

sim:=true 이면 차선 트랙 월드(lane_track.sdf)와 차량도 같이 띄웁니다.
follow:=false 이면 인식만 하고 차는 움직이지 않습니다(키보드로 몰면서 인식 확인할 때).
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
    lane_pkg = get_package_share_directory('av_lane')
    sim_pkg = get_package_share_directory('av_sim')
    params = os.path.join(lane_pkg, 'config', 'lane.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        condition=IfCondition(LaunchConfiguration('sim')),
        launch_arguments={'world': LaunchConfiguration('world'),
                          'rviz': LaunchConfiguration('rviz'),
                          'headless': LaunchConfiguration('headless'),
                          'render_engine': LaunchConfiguration('render_engine'),
                          'rviz_config': os.path.join(sim_pkg, 'rviz', 'av_sim.rviz'),
                          'cam_w': LaunchConfiguration('cam_w'),
                          'cam_h': LaunchConfiguration('cam_h'),
                          'cam_fps': LaunchConfiguration('cam_fps')}.items())

    detector = Node(package='av_lane', executable='lane_detector', output='screen',
                    parameters=[params, {'use_sim_time': use_sim_time}])
    follower = Node(package='av_lane', executable='lane_follower', output='screen',
                    condition=IfCondition(LaunchConfiguration('follow')),
                    parameters=[params, {'use_sim_time': use_sim_time}])

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value='lane_track.sdf'),
        DeclareLaunchArgument('follow', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('render_engine', default_value='ogre2'),
        DeclareLaunchArgument('cam_w', default_value='640'),
        DeclareLaunchArgument('cam_h', default_value='480'),
        DeclareLaunchArgument('cam_fps', default_value='15'),
        sim,
        TimerAction(period=8.0, actions=[detector]),
        TimerAction(period=10.0, actions=[follower]),
    ])
