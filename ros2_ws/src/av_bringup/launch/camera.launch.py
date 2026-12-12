"""USB 웹캠만 실행 → /camera/image_raw, /camera/camera_info (frame: camera_optical_frame).

  ros2 launch av_bringup camera.launch.py [video_device:=/dev/video0] [width:=640 height:=480]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('av_bringup'), 'config', 'usb_cam.yaml')

    cam = Node(package='usb_cam', executable='usb_cam_node_exe', name='usb_cam',
               namespace='camera', output='screen', respawn=True, respawn_delay=3.0,
               parameters=[params, {
                   'video_device': LaunchConfiguration('video_device'),
                   'image_width': ParameterValue(LaunchConfiguration('width'), value_type=int),
                   'image_height': ParameterValue(LaunchConfiguration('height'), value_type=int),
                   'framerate': ParameterValue(LaunchConfiguration('fps'), value_type=float),
               }])

    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='30.0'),
        cam,
    ])
