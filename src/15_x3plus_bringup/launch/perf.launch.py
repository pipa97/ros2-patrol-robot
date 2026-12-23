"""ROSMASTER X3 PLUS 独立硬件负载录制启动文件（Jetson tegrastats）。

职责（独立监控层，与底盘/雷达/建图/导航完全解耦）：
- 启动 NVIDIA Jetson 原生 tegrastats，按指定间隔记录 6 核 CPU 占用与频率、内存、
  GPU、芯片温度与实时瓦特功耗（VDD_IN / VDD_CPU_GPU_CV / VDD_SOC）。
- 既可作为独立终端按需随时启停，也由 all_in_one.launch.py 在 record_perf:=true 时直接复用。
- 内置防重复检测：若系统已有 tegrastats 在运行则跳过拉起，避免多终端重复采样。

常用用法（真机独立终端）：
  # 默认每 1000 ms 录制一次，保存至 ~/zpc_ws/logs/perf/tegrastats_manual_<时间戳>.log
  ros2 launch x3plus_bringup perf.launch.py

  # 自定义任务标签与采样间隔（例如 500 ms 测 Nav2 负载）
  ros2 launch x3plus_bringup perf.launch.py tag:=nav2 perf_interval_ms:=500
"""

from datetime import datetime
import os
import shutil
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _launch_tegrastats(context, *args, **kwargs):
    tegrastats_bin = shutil.which('tegrastats')
    if not tegrastats_bin:
        return [
            LogInfo(
                msg='[perf] 当前环境未找到 tegrastats（非 Jetson 平台），已跳过性能录制。'
            )
        ]

    # 防止在多终端或手动场景下重复拉起多个 tegrastats 进程
    existing = subprocess.run(['pgrep', '-x', 'tegrastats'], capture_output=True, text=True)
    if existing.returncode == 0:
        pids = ', '.join(existing.stdout.strip().splitlines())
        return [
            LogInfo(
                msg=f'[perf] 检测到已有 tegrastats 进程正在运行 (PID: {pids})，本次跳过重复拉起。'
            )
        ]

    tag = LaunchConfiguration('tag').perform(context).strip() or 'manual'
    interval_ms = LaunchConfiguration('perf_interval_ms').perform(context)
    log_dir = os.path.expanduser(LaunchConfiguration('perf_log_dir').perform(context))
    os.makedirs(log_dir, exist_ok=True)

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    log_file = os.path.join(log_dir, f'tegrastats_{tag}_{stamp}.log')

    return [
        LogInfo(msg=f'[perf] 已开启 tegrastats 性能录制 ({interval_ms} ms) -> {log_file}'),
        ExecuteProcess(
            cmd=[tegrastats_bin, '--interval', interval_ms, '--logfile', log_file],
            name='tegrastats_recorder',
            output='log',
        ),
    ]


def generate_launch_description():
    declare_args = [
        DeclareLaunchArgument(
            'tag',
            default_value='manual',
            description='日志文件名标签（例如 slam / nav2 / base / manual）',
        ),
        DeclareLaunchArgument(
            'perf_interval_ms',
            default_value='1000',
            description='tegrastats 采样间隔（毫秒）',
        ),
        DeclareLaunchArgument(
            'perf_log_dir',
            default_value=os.path.expanduser('~/zpc_ws/logs/perf'),
            description='tegrastats 性能日志保存目录',
        ),
    ]

    return LaunchDescription([
        *declare_args,
        OpaqueFunction(function=_launch_tegrastats),
    ])
