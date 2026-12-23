"""C++ rclcpp_lifecycle 多点巡检调度节点启动文件。

用法：
  # 真机默认启动（自动 configure -> activate）
  ros2 launch patrol_scheduler patrol.launch.py

  # 真机启动 + 开启 Jetson tegrastats 性能录制（CPU/内存/温度/功耗）
  ros2 launch patrol_scheduler patrol.launch.py record_perf:=true

  # Gazebo 仿真启动
  ros2 launch patrol_scheduler patrol.launch.py use_sim_time:=true \
    waypoints_file:=$(ros2 pkg prefix patrol_scheduler)/share/patrol_scheduler/config/waypoints_sim.yaml

  # 手动控制 Lifecycle 状态机（不自动 configure/activate）
  ros2 launch patrol_scheduler patrol.launch.py autostart:=false
"""

from datetime import datetime
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def _include_perf_recorder_if_enabled(context, *args, **kwargs):
    if LaunchConfiguration('record_perf').perform(context).lower() != 'true':
        return []

    tegrastats_bin = shutil.which('tegrastats')
    if not tegrastats_bin:
        return [
            LogInfo(
                msg='[patrol_scheduler] 当前环境未找到 tegrastats（非 Jetson 平台），已跳过性能录制。'
            )
        ]

    interval_ms = LaunchConfiguration('perf_interval_ms').perform(context)
    log_dir = os.path.expanduser(LaunchConfiguration('perf_log_dir').perform(context))
    os.makedirs(log_dir, exist_ok=True)

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    log_file = os.path.join(log_dir, f'tegrastats_patrol_{stamp}.log')

    return [
        LogInfo(
            msg=f'[patrol_scheduler] 已开启 tegrastats 性能录制 ({interval_ms} ms) -> {log_file}'
        ),
        ExecuteProcess(
            cmd=[tegrastats_bin, '--interval', interval_ms, '--logfile', log_file],
            name='tegrastats_patrol_recorder',
            output='log',
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_scheduler')
    default_waypoints = os.path.join(pkg_share, 'config', 'waypoints_lab_v4.yaml')

    waypoints_file = LaunchConfiguration('waypoints_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    max_laps = LaunchConfiguration('max_laps')
    exit_on_complete = LaunchConfiguration('exit_on_complete')
    enable_voice_announce = LaunchConfiguration('enable_voice_announce')
    enable_voice_control = LaunchConfiguration('enable_voice_control')

    declare_args = [
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=default_waypoints,
            description='巡检参数与航点 YAML 文件路径',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='真机为 false，Gazebo 仿真为 true',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=['true', 'false'],
            description='是否自动执行 configure -> activate 生命周期转换',
        ),
        DeclareLaunchArgument(
            'max_laps',
            default_value='1',
            description='巡检圈数：1=默认单次，>1=跑指定圈数后停稳，0=无限循环',
        ),
        DeclareLaunchArgument(
            'exit_on_complete',
            default_value='true',
            choices=['true', 'false'],
            description='巡检全部圈数完成后是否自动退出并关闭整套 launch（默认 true）',
        ),
        DeclareLaunchArgument(
            'enable_voice_announce',
            default_value='true',
            choices=['true', 'false'],
            description='是否开启巡检自动语音播报（默认 true）',
        ),
        DeclareLaunchArgument(
            'enable_voice_control',
            default_value='true',
            choices=['true', 'false'],
            description='是否开启离线语音指令控制巡检与停止（默认 true）',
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

    patrol_node = LifecycleNode(
        package='patrol_scheduler',
        executable='patrol_scheduler_node',
        name='patrol_scheduler_node',
        namespace='',
        output='screen',
        parameters=[
            waypoints_file,
            {
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                # 生命周期由下方 nav2_lifecycle_manager (lifecycle_manager_patrol) 统一编排
                'autostart': False,
                'max_laps': ParameterValue(max_laps, value_type=int),
                'exit_on_complete': ParameterValue(exit_on_complete, value_type=bool),
                'enable_voice_announce': ParameterValue(enable_voice_announce, value_type=bool),
                'enable_voice_control': ParameterValue(enable_voice_control, value_type=bool),
            },
        ],
    )

    lifecycle_manager_patrol = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_patrol',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'autostart': ParameterValue(autostart, value_type=bool),
            # patrol_scheduler_node 继承原生 rclcpp_lifecycle（无 Nav2 bond 心跳），须设 0.0 关闭 bond 检查
            'bond_timeout': 0.0,
            'node_names': ['patrol_scheduler_node'],
        }],
    )

    shutdown_on_patrol_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=patrol_node,
            on_exit=[
                LogInfo(msg='[patrol_scheduler] 巡检任务已完成退出，正在自动关闭整个 Launch 栈...'),
                EmitEvent(event=Shutdown(reason='Patrol task completed')),
            ],
        ),
        condition=IfCondition(exit_on_complete),
    )

    return LaunchDescription([
        *declare_args,
        OpaqueFunction(function=_include_perf_recorder_if_enabled),
        patrol_node,
        lifecycle_manager_patrol,
        shutdown_on_patrol_exit,
    ])
