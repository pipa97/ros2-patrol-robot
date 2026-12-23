"""ROSMASTER X3 PLUS 纯建图启动文件（slam_toolbox 在线异步建图）。

职责（对应出厂建图层）：
- 仅启动 async_slam_toolbox_node，加载 config/slam_toolbox_x3plus.yaml（use_sim_time=False）。
- 不捆绑底盘与雷达；重扫地图或切换至导航时直接 Ctrl+C 停止本终端即可，无需重启底盘和雷达。

前置要求：
  1. 终端 1 已启动底盘：ros2 launch x3plus_bringup bringup.launch.py
  2. 终端 2 已启动雷达：ros2 launch x3plus_bringup lidar.launch.py
  3. 确认 nav2.launch.py（amcl）未在运行，避免争抢 map -> odom TF。

用法（真机终端 3）：
  ros2 launch x3plus_bringup slam.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('x3plus_bringup')
    default_slam_params = os.path.join(bringup_share, 'config', 'slam_toolbox_x3plus.yaml')

    slam_params = LaunchConfiguration('slam_params')

    declare_args = [
        DeclareLaunchArgument(
            'slam_params',
            default_value=default_slam_params,
            description='slam_toolbox 参数文件绝对路径',
        ),
    ]

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params,
            {'use_sim_time': False},
        ],
    )

    return LaunchDescription([
        *declare_args,
        slam_toolbox_node,
    ])
