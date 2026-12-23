"""ROSMASTER X3 PLUS 传感器与底盘安全看门狗启动文件。

用法（真机独立终端，配合 bringup.launch.py + lidar.launch.py）：
  ros2 launch safety_watchdog watchdog.launch.py
  # 可选关闭蜂鸣器：
  ros2 launch safety_watchdog watchdog.launch.py enable_buzzer:=false
  # 仿真模式（Gazebo）：
  ros2 launch safety_watchdog watchdog.launch.py use_sim_time:=true enable_buzzer:=false laser_frame:=laser_link
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('safety_watchdog')
    default_params = os.path.join(pkg_share, 'config', 'watchdog_x3plus.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_buzzer = LaunchConfiguration('enable_buzzer')
    laser_frame = LaunchConfiguration('laser_frame')

    declare_args = [
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='看门狗 YAML 参数文件路径',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='真机为 false，Gazebo 仿真为 true',
        ),
        DeclareLaunchArgument(
            'enable_buzzer',
            default_value='true',
            choices=['true', 'false'],
            description='是否联动 X3 PLUS /Buzzer 短鸣告警',
        ),
        DeclareLaunchArgument(
            'laser_frame',
            default_value='laser',
            description='激光雷达坐标帧名（X3 PLUS 真机为 laser，FishBot 仿真为 laser_link）',
        ),
    ]

    watchdog_node = Node(
        package='safety_watchdog',
        executable='safety_watchdog_node',
        name='safety_watchdog_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'enable_buzzer': enable_buzzer,
                'laser_frame': laser_frame,
            },
        ],
    )

    return LaunchDescription([
        *declare_args,
        watchdog_node,
    ])
