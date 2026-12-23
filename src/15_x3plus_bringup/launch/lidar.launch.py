"""ROSMASTER X3 PLUS 纯激光雷达启动文件（YDLIDAR TG30 / 4ROS，支持崩溃自动拉起）。

职责（对应出厂雷达层）：
- 直接启动 ydlidar_ros2_driver/ydlidar_ros2_driver_node 并注入 config/ydlidar_x3plus_4ros.yaml
  （有效前视 ±90°、range 0.28~30.0 m，规避后方立柱遮挡与拖尾）。
- 开启 respawn=True, respawn_delay=2.0：当 USB 线受震瞬断触发 YDLidar-SDK 重连线程死锁
  崩溃退出（Bug #9，exit -6）时，2 秒后自动拉起驱动重连 /dev/ydlidar，配合 safety_watchdog
  实现「掉线急停 -> 恢复后无缝继续建图」。
- 不发布重复的 static_transform_publisher（base_link -> laser 由底盘 bringup.launch.py 中的
  robot_state_publisher 独家提供）。

用法（真机终端 2，需配合 bringup.launch.py）：
  ros2 launch x3plus_bringup lidar.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def generate_launch_description():
    bringup_share = get_package_share_directory('x3plus_bringup')
    default_ydlidar_params = os.path.join(bringup_share, 'config', 'ydlidar_x3plus_4ros.yaml')

    ydlidar_params = LaunchConfiguration('ydlidar_params')

    declare_args = [
        DeclareLaunchArgument(
            'ydlidar_params',
            default_value=default_ydlidar_params,
            description='YDLIDAR 4ROS 参数文件绝对路径',
        ),
    ]

    # 与原厂 ydlidar_raw_launch.py 完全一致的节点配置，仅新增 respawn 自愈
    driver_node = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        namespace='/',
        output='screen',
        emulate_tty=True,
        parameters=[ydlidar_params],
        respawn=True,
        respawn_delay=2.0,
    )

    return LaunchDescription([
        *declare_args,
        driver_node,
    ])
