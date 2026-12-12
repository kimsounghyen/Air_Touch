"""자율주행차 Gazebo 시뮬레이션 실행

ros2 launch av_sim sim.launch.py [world:=test_arena.sdf|lane_track.sdf] [x:= y:= yaw:=]
                                 [rviz:=true] [headless:=false] [cam_w:=640 cam_h:=480 cam_fps:=30]

world를 lane_track.sdf로 주고 x,y를 안 주면 차선 시작점(0, -0.7)에 놓입니다.
headless:=true 는 Gazebo 창 없이 서버만 띄웁니다(원격·저사양 PC·자동 테스트용).
render_engine:=ogre 는 OpenGL 4.3 미만(예: WSL의 Mesa 23)에서 Gazebo가 꺼질 때 씁니다.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 월드별 기본 출발 위치 (x, y, yaw)
DEFAULT_SPAWN = {
    'test_arena.sdf': ('0.0', '-1.2', '0.0'),   # 아래쪽 빈 공간
    'lane_track.sdf': ('0.0', '-0.7', '0.0'),   # 차선 중앙, 반시계 방향
    'house.sdf': ('-0.25', '-2.2', '0.0'),      # 복도 아래
}


def _spawn(context):
    world = LaunchConfiguration('world').perform(context)
    dx, dy, dyaw = DEFAULT_SPAWN.get(world, ('0.0', '0.0', '0.0'))
    x = LaunchConfiguration('x').perform(context) or dx
    y = LaunchConfiguration('y').perform(context) or dy
    yaw = LaunchConfiguration('yaw').perform(context) or dyaw
    return [Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'av_bot',
                            '-x', x, '-y', y, '-z', '0.01', '-Y', yaw])]


def _gazebo(context):
    pkg = get_package_share_directory('av_sim')
    world = os.path.join(pkg, 'worlds', LaunchConfiguration('world').perform(context))
    headless = LaunchConfiguration('headless').perform(context).lower() in ('1', 'true', 'yes')
    engine = LaunchConfiguration('render_engine').perform(context)
    gz_args = f'-r {"-s " if headless else ""}--render-engine {engine} {world}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items())]


def generate_launch_description():
    pkg = get_package_share_directory('av_sim')

    robot_description = ParameterValue(Command([
        'xacro ', os.path.join(pkg, 'urdf', 'av_bot.urdf.xacro'),
        ' cam_w:=', LaunchConfiguration('cam_w'),
        ' cam_h:=', LaunchConfiguration('cam_h'),
        ' cam_fps:=', LaunchConfiguration('cam_fps'),
        ' cam_pitch:=', LaunchConfiguration('cam_pitch'),
    ]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml'),
                               'use_sim_time': True}])

    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', LaunchConfiguration('rviz_config')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_arena.sdf',
                              description='worlds 폴더의 월드 파일 (test_arena.sdf, lane_track.sdf)'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value=''),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('render_engine', default_value='ogre2',
                              description='ogre2(기본) 또는 ogre. WSL 등 OpenGL 4.3 미만 환경에서는 ogre'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg, 'rviz', 'av_sim.rviz')),
        DeclareLaunchArgument('cam_w', default_value='640'),
        DeclareLaunchArgument('cam_h', default_value='480'),
        DeclareLaunchArgument('cam_fps', default_value='30'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0'),
        OpaqueFunction(function=_gazebo),
        rsp, bridge, OpaqueFunction(function=_spawn), rviz,
    ])
