"""替代原厂 Mcnamu_driver_X3 的底盘驱动（含 /RGBColor）。与原厂驱动二选一，勿同时启动。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='status_indicator',
            executable='color_driver',
            name='driver_node',
            output='screen',
            parameters=[{'car_type': 'X3'}],
        ),
    ])
