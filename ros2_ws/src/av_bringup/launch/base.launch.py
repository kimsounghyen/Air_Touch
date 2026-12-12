"""OpenRB-150 브리지만 실행.

  ros2 launch av_bringup base.launch.py [port:=/dev/openrb] [fake:=false]
fake:=true 면 가상 OpenRB(/tmp/openrb_fake)를 함께 띄우고 거기에 연결한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('av_base'), 'config', 'openrb.yaml')
    fake = LaunchConfiguration('fake')
    port = PythonExpression([
        "'/tmp/openrb_fake' if '", fake, "'.lower() == 'true' else '",
        LaunchConfiguration('port'), "'"])

    fake_node = Node(package='av_base', executable='fake_openrb', name='fake_openrb',
                     output='screen', condition=IfCondition(fake))
    bridge = Node(package='av_base', executable='openrb_bridge', name='openrb_bridge',
                  output='screen', parameters=[params, {'port': port}])

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/openrb'),
        DeclareLaunchArgument('fake', default_value='false'),
        fake_node,
        bridge,
    ])
