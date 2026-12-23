"""ROSMASTER X3 PLUS 纯手柄遥控启动文件（操作层）。

职责（对应出厂操作层）：
- 启动 joy/joy_node 与 yahboomcar_ctrl/yahboom_joy_X3。
- 与底盘/雷达/建图/导航完全解耦，不需要手柄或怕误触时可直接不启动或随时 Ctrl+C 关闭。

注：键盘遥控需独占终端 tty 读取按键，请在单独终端运行：
  ros2 run yahboomcar_ctrl yahboom_keyboard

用法（真机终端 4）：
  ros2 launch x3plus_bringup joy.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    joy_node = Node(
        package='joy',
        executable='joy_node',
        output='screen',
    )
    yahboom_joy_node = Node(
        package='yahboomcar_ctrl',
        executable='yahboom_joy_X3',
        output='screen',
    )

    return LaunchDescription([
        joy_node,
        yahboom_joy_node,
    ])
