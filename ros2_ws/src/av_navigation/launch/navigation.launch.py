"""저장된 지도에서 위치 추정(AMCL) + Nav2 목표 지점 주행

ros2 launch av_navigation navigation.launch.py [world:=test_arena.sdf] [map:=<지도.yaml>]
                                               [init_x:=0 init_y:=0 init_yaw:=0]
                                               [sim:=true] [rviz:=true] [headless:=false]

좌표 약속: SLAM 지도(map)의 원점 = 지도를 만들기 시작한 차의 위치·방향.
그래서 지도를 만들 때와 같은 자리에서 출발하면 초기 위치는 (0,0,0) 그대로 두면 됩니다.
(실차도 같음: 항상 같은 출발점에서 켜기. 다른 데서 켰으면 RViz "2D Pose Estimate"로 찍기)
test_arena 월드에서는 차가 월드 (0,-1.2)에서 출발하므로  map 좌표 = 월드 좌표 - (0, -1.2).

 - RViz 위쪽 "Nav2 Goal"로 목표를 찍거나, 스크립트로 여러 목표 순회(map 좌표):
     ros2 run av_navigation goal_tour.py --ros-args -p waypoints:="1.2,0,1.57; 1.5,2.7,3.14"
"""
import os
import sys
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import spawn_pose  # noqa: E402


def _nav(context):
    nav_pkg = get_package_share_directory('av_navigation')
    bringup = get_package_share_directory('nav2_bringup')
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731

    world = lc('world')
    x, y, yaw = spawn_pose(world)   # Gazebo 스폰 위치(월드 좌표). 지도 만들 때와 같은 자리
    map_yaml = lc('map') or os.path.join(nav_pkg, 'maps', os.path.splitext(world)[0] + '.yaml')

    # AMCL 초기 위치(map 좌표)를 넣은 파라미터 파일을 임시로 만듦
    with open(lc('params_file')) as f:
        params = yaml.safe_load(f)
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(lc('init_x')), 'y': float(lc('init_y')), 'z': 0.0, 'yaw': float(lc('init_yaw'))}
    tmp = tempfile.NamedTemporaryFile('w', suffix='_nav2_params.yaml', delete=False)
    yaml.safe_dump(params, tmp)
    tmp.close()

    common = {'use_sim_time': lc('use_sim_time'), 'params_file': tmp.name, 'autostart': 'true'}
    loc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'localization_launch.py')),
        launch_arguments={**common, 'map': map_yaml}.items())
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'navigation_launch.py')),
        launch_arguments=common.items())
    sim_args = {'world': world, 'x': str(x), 'y': str(y), 'yaw': str(yaw), 'rviz': 'false',
                'headless': lc('headless'), 'render_engine': lc('render_engine'), 'cam_w': lc('cam_w'), 'cam_h': lc('cam_h'),
                'cam_fps': lc('cam_fps')}
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('av_sim'), 'launch', 'sim.launch.py')),
        condition=IfCondition(lc('sim')), launch_arguments=sim_args.items())
    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(lc('rviz')),
                arguments=['-d', os.path.join(nav_pkg, 'rviz', 'nav.rviz')],
                parameters=[{'use_sim_time': lc('use_sim_time') == 'true'}])
    return [sim, TimerAction(period=5.0, actions=[loc, nav, rviz])]


def generate_launch_description():
    nav_pkg = get_package_share_directory('av_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_arena.sdf'),
        DeclareLaunchArgument('map', default_value='',
                              description='지도 yaml. 비우면 maps/<월드이름>.yaml'),
        DeclareLaunchArgument('init_x', default_value='0.0'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('render_engine', default_value='ogre2'),
        DeclareLaunchArgument('cam_w', default_value='320'),
        DeclareLaunchArgument('cam_h', default_value='240'),
        DeclareLaunchArgument('cam_fps', default_value='10'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(nav_pkg, 'config', 'nav2_params.yaml')),
        OpaqueFunction(function=_nav),
    ])
