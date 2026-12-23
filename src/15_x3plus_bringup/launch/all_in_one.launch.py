"""ROSMASTER X3 PLUS 一键组合启动文件（按时序串联分层子 launch，作为独立分层的便捷补充）。

职责：
- 复用本包已有的独立分层 launch（bringup / lidar / slam / nav2 / joy）以及
  safety_watchdog/watchdog.launch.py，一条命令按时序拉起整套真机栈，Ctrl+C 一键全关。
- 通过 mode 参数互斥选择业务层（base / slam / nav2），从源头杜绝 slam_toolbox 与 amcl 争抢 TF。
- 交互式键盘遥控需独占终端 tty，请仍在新终端单独运行：
    ros2 run yahboomcar_ctrl yahboom_keyboard

启动时序：
  0.0 s -> bringup.launch.py（底盘 + 实测 URDF + 里程计） [+ 可选 joy.launch.py]
  2.0 s -> lidar.launch.py（YDLIDAR 4ROS，支持掉线 respawn 自愈）
  4.0 s -> slam.launch.py（mode:=slam）或 nav2.launch.py（mode:=nav2）
  5.0 s -> safety_watchdog/watchdog.launch.py（use_watchdog:=true 时）

常用用法（真机单终端）：
  # 1. 一键建图（底盘 + 雷达 + slam_toolbox + 看门狗）
  ros2 launch x3plus_bringup all_in_one.launch.py mode:=slam

  # 2. 一键导航（底盘 + 雷达 + Nav2 + 看门狗）
  ros2 launch x3plus_bringup all_in_one.launch.py mode:=nav2 \
    map:=$HOME/zpc_ws/maps/lab_map/test_arena_v1.yaml

  # 3. 仅底盘 + 雷达 + 看门狗（不含建图/导航）
  ros2 launch x3plus_bringup all_in_one.launch.py mode:=base

  # 4. 可选开关示例（关闭看门狗 / 开启手柄 / 开启 tegrastats 性能录制）
  ros2 launch x3plus_bringup all_in_one.launch.py mode:=slam use_watchdog:=false use_joy:=true
  ros2 launch x3plus_bringup all_in_one.launch.py mode:=nav2 record_perf:=true \
    map:=$HOME/zpc_ws/maps/test_arena_v3.yaml
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def _include_watchdog_if_enabled(context, *args, **kwargs):
    if LaunchConfiguration('use_watchdog').perform(context).lower() != 'true':
        return []

    try:
        watchdog_share = get_package_share_directory('safety_watchdog')
    except PackageNotFoundError:
        return [
            LogInfo(
                msg='[all_in_one] 未找到 safety_watchdog 包，已跳过看门狗启动（可传 use_watchdog:=false 关闭提示）。'
            )
        ]

    watchdog_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(watchdog_share, 'launch', 'watchdog.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'enable_buzzer': LaunchConfiguration('enable_buzzer'),
            'laser_frame': 'laser',
        }.items(),
    )
    return [TimerAction(period=5.0, actions=[watchdog_launch])]


def generate_launch_description():
    bringup_share = get_package_share_directory('x3plus_bringup')
    default_map = os.path.expanduser('~/zpc_ws/maps/use_map/lab_v4_clean.yaml')

    mode = LaunchConfiguration('mode')
    map_yaml = LaunchConfiguration('map')
    use_ekf = LaunchConfiguration('use_ekf')
    enable_arm = LaunchConfiguration('enable_arm')
    use_color_driver = LaunchConfiguration('use_color_driver')
    use_watchdog = LaunchConfiguration('use_watchdog')
    enable_buzzer = LaunchConfiguration('enable_buzzer')
    use_joy = LaunchConfiguration('use_joy')
    record_perf = LaunchConfiguration('record_perf')
    perf_interval_ms = LaunchConfiguration('perf_interval_ms')
    perf_log_dir = LaunchConfiguration('perf_log_dir')

    declare_args = [
        DeclareLaunchArgument(
            'mode',
            default_value='slam',
            choices=['base', 'slam', 'nav2'],
            description='启动模式：base(底盘+雷达)、slam(建图)、nav2(导航)',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='静态地图 .yaml 绝对路径（仅 mode:=nav2 生效）',
        ),
        DeclareLaunchArgument(
            'use_ekf',
            default_value='true',
            choices=['true', 'false'],
            description='底盘里程计是否启用修正版 EKF（默认 true，透传至 bringup.launch.py）',
        ),
        DeclareLaunchArgument(
            'enable_arm',
            default_value='true',
            choices=['true', 'false'],
            description='URDF 是否包含折叠前置机械臂（透传至 bringup.launch.py）',
        ),
        DeclareLaunchArgument(
            'use_color_driver',
            default_value='true',
            choices=['true', 'false'],
            description='true: status_indicator/color_driver（默认）；false: 原厂 Mcnamu_driver_X3（透传至 bringup.launch.py）',
        ),
        DeclareLaunchArgument(
            'use_watchdog',
            default_value='true',
            choices=['true', 'false'],
            description='是否同步启动 safety_watchdog 安全守护节点',
        ),
        DeclareLaunchArgument(
            'enable_buzzer',
            default_value='true',
            choices=['true', 'false'],
            description='看门狗是否联动 /Buzzer 短鸣告警（仅 use_watchdog:=true 生效）',
        ),
        DeclareLaunchArgument(
            'use_joy',
            default_value='false',
            choices=['true', 'false'],
            description='是否同步启动手柄遥控 joy.launch.py',
        ),
        DeclareLaunchArgument(
            'record_perf',
            default_value='false',
            choices=['true', 'false'],
            description='是否同步启动 Jetson tegrastats 录制 CPU/内存/温度/功耗日志',
        ),
        DeclareLaunchArgument(
            'perf_interval_ms',
            default_value='1000',
            description='tegrastats 采样间隔（毫秒，仅 record_perf:=true 生效）',
        ),
        DeclareLaunchArgument(
            'perf_log_dir',
            default_value=os.path.expanduser('~/zpc_ws/logs/perf'),
            description='tegrastats 性能日志保存目录（仅 record_perf:=true 生效）',
        ),
    ]

    # T = 0.0 s：底盘 + URDF + 里程计
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={
            'use_ekf': use_ekf,
            'enable_arm': enable_arm,
            'use_color_driver': use_color_driver,
        }.items(),
    )

    # T = 0.0 s（可选）：手柄遥控
    joy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'joy.launch.py')
        ),
        condition=IfCondition(use_joy),
    )

    # T = 2.0 s：激光雷达（等待底盘与 robot_state_publisher 就绪）
    lidar_launch = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'lidar.launch.py')
                )
            )
        ],
    )

    # T = 4.0 s：业务层二选一（slam 与 nav2 互斥）
    slam_launch = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'slam.launch.py')
                )
            )
        ],
        condition=IfCondition(PythonExpression(["'", mode, "' == 'slam'"])),
    )

    nav2_launch = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'nav2.launch.py')
                ),
                launch_arguments={
                    'map': map_yaml,
                }.items(),
            )
        ],
        condition=IfCondition(PythonExpression(["'", mode, "' == 'nav2'"])),
    )

    # T = 0.0 s（可选）：复用独立 perf.launch.py 进行 Jetson tegrastats 性能录制
    perf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'perf.launch.py')
        ),
        launch_arguments={
            'tag': mode,
            'perf_interval_ms': perf_interval_ms,
            'perf_log_dir': perf_log_dir,
        }.items(),
        condition=IfCondition(record_perf),
    )

    # T = 5.0 s（可选）：安全看门狗
    watchdog_action = OpaqueFunction(function=_include_watchdog_if_enabled)

    return LaunchDescription([
        *declare_args,
        perf_launch,
        bringup_launch,
        joy_launch,
        lidar_launch,
        slam_launch,
        nav2_launch,
        watchdog_action,
    ])
