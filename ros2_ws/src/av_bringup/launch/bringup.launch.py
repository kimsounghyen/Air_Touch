"""실차 전체 실행 (젯슨 오린 NX).

  ros2 launch av_bringup bringup.launch.py
  ros2 launch av_bringup bringup.launch.py lidar:=false camera:=false     # 모터만
  ros2 launch av_bringup bringup.launch.py fake_openrb:=true             # OpenRB 없이 (가상 보드)

켜지는 것
  robot_state_publisher  URDF → 고정 TF + 바퀴 TF (av_description)
  openrb_bridge          /cmd_vel → OpenRB-150, /odom·TF·/joint_states·/battery_state
  ydlidar_ros2_driver    /scan (YDLIDAR X4 PRO, /dev/ydlidar)
  usb_cam                /camera/image_raw, /camera/camera_info (/dev/video0)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory('av_bringup')
    desc = get_package_share_directory('av_description')

    def include(pkg_dir, name, args=None, cond=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', name)),
            launch_arguments=(args or {}).items(), condition=cond)

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='true', description='라이다 켜기'),
        DeclareLaunchArgument('camera', default_value='true', description='웹캠 켜기'),
        DeclareLaunchArgument('fake_openrb', default_value='false',
                              description='true면 가상 OpenRB로 실행 (하드웨어 없이 시험)'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0',
                              description='라이다 0도 방향 보정 [rad]. 앞뒤가 반대면 3.14159'),
        DeclareLaunchArgument('openrb_port', default_value='/dev/openrb'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ydlidar'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),

        include(desc, 'description.launch.py', {
            'lidar_yaw': LaunchConfiguration('lidar_yaw'),
        }),
        include(bringup, 'base.launch.py', {
            'port': LaunchConfiguration('openrb_port'),
            'fake': LaunchConfiguration('fake_openrb'),
        }),
        include(bringup, 'lidar.launch.py', {'port': LaunchConfiguration('lidar_port')},
                IfCondition(LaunchConfiguration('lidar'))),
        include(bringup, 'camera.launch.py', {'video_device': LaunchConfiguration('video_device')},
                IfCondition(LaunchConfiguration('camera'))),
    ])
