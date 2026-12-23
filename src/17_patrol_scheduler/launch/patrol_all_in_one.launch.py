"""ROSMASTER X3 PLUS 多点巡检一键组合启动文件（方案 A：不改动 x3plus_bringup）。

时序（零盲等确定性编排）：
  0.0 s -> 并行拉起 x3plus_bringup/all_in_one.launch.py (mode:=nav2) 与 patrol_scheduler/patrol.launch.py
           由 lifecycle_manager_patrol 按序激活 patrol_scheduler_node，节点内部非阻塞等待
           /navigate_to_pose Action Server 与 /lifecycle_manager_navigation/is_active=true 双就绪后立即发车。

常用用法（真机单终端，Ctrl+C 一键全关）：
  # 1. 默认一键启动（lab_v4_clean + waypoints_lab_v4 + 看门狗）
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py

  # 2. 开启 Jetson tegrastats 每秒性能录制 + 指定地图
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py \
    map:=$HOME/zpc_ws/maps/use_map/test_arena_v3.yaml \
    record_perf:=true

  # 3. 先就绪不发车，在 Foxglove 确认定位后再手动 activate（注意用 patrol_autostart，不影响 Nav2 自动激活）
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py patrol_autostart:=false

  # 4. 巡检完成后保持底盘、Nav2 与语音在线待命不退出（可继续语音选点/返航或 /patrol/resume）
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py exit_on_complete:=false

  # 5. 按需单独关闭自动语音播报或语音控制（两者默认均为 true）
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py enable_voice_control:=false
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py enable_voice_announce:=false

  # 6. 视觉后端切换（默认 trt 硬币模型；可选 hsv 回退 color_detector 或 none）与视觉 perf CSV
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py enable_vision_perf_log:=true record_perf:=true
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py \
    vision_params_file:=$(ros2 pkg prefix vision_trt_pilot)/share/vision_trt_pilot/config/color_block_trt.yaml
  ros2 launch patrol_scheduler patrol_all_in_one.launch.py vision_backend:=hsv
"""

import os
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _hardware_safe_stop_on_shutdown(context, *args, **kwargs):
    """Ctrl+C 退出兜底：等待底盘驱动释放串口后，直接向 STM32 下发零速刹停 + 关灯 + 关蜂鸣器。"""
    try:
        from Rosmaster_Lib import Rosmaster
    except Exception:
        return []

    # 给 Mcnamu_driver_X3 留出释放串口时间，避免抢占串口失败
    time.sleep(0.5)
    for _ in range(5):
        car = None
        try:
            car = Rosmaster()
            for _ in range(3):
                car.set_car_motion(0.0, 0.0, 0.0)
                car.set_beep(0)
                car.set_colorful_effect(0, 6, 1)
                time.sleep(0.04)
            car.set_colorful_lamps(0xFF, 0, 0, 0)
            time.sleep(0.05)
            print('[patrol_all_in_one] OnShutdown 安全兜底完成：STM32 已刹停、熄灯、关闭蜂鸣器。')
            return []
        except Exception:
            time.sleep(0.2)
        finally:
            if car is not None:
                try:
                    del car
                except Exception:
                    pass
    return []


def _include_voice_if_enabled(context, *args, **kwargs):
    if LaunchConfiguration('use_voice').perform(context).lower() != 'true':
        return []
    try:
        voice_share = get_package_share_directory('voice_announcer')
    except PackageNotFoundError:
        return [
            LogInfo(
                msg='[patrol_all_in_one] 未找到 voice_announcer 包，已跳过离线语音节点启动。'
            )
        ]
    return [
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(voice_share, 'launch', 'voice_announcer.launch.py')
                    ),
                    launch_arguments={
                        'port': LaunchConfiguration('voice_port'),
                        'enable_voice_control': LaunchConfiguration('enable_voice_control'),
                        'use_sim_time': 'false',
                    }.items(),
                )
            ],
        )
    ]


def _include_vision_if_enabled(context, *args, **kwargs):
    # 向后兼容：显式传 use_color_detector:=false 时直接关闭视觉
    if LaunchConfiguration('use_color_detector').perform(context).lower() != 'true':
        return []

    backend = LaunchConfiguration('vision_backend').perform(context).strip().lower()
    if backend == 'none':
        return [LogInfo(msg='[patrol_all_in_one] vision_backend:=none，已跳过视觉识别节点启动。')]

    if backend == 'trt':
        try:
            trt_share = get_package_share_directory('vision_trt_pilot')
        except PackageNotFoundError:
            return [
                LogInfo(
                    msg='[patrol_all_in_one] 未找到 vision_trt_pilot 包，已跳过 TensorRT 视觉节点启动。'
                )
            ]
        params_file = LaunchConfiguration('vision_params_file').perform(context).strip()
        if not params_file:
            params_file = os.path.join(trt_share, 'config', 'vision_trt_pilot.yaml')
        return [
            LogInfo(
                msg=f'[patrol_all_in_one] 视觉后端=trt（/vision/detect_color），配置={params_file}'
            ),
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(trt_share, 'launch', 'vision_trt_all_in_one.launch.py')
                        ),
                        launch_arguments={
                            'params_file': params_file,
                            'inspect_service_name': '/vision/detect_color',
                            'launch_camera': 'auto',
                            'launch_vision_node': 'auto',
                            'enable_debug_image': 'true',
                            'enable_voice_announce': 'false',
                            'launch_voice_node': 'false',
                            'enable_perf_log': LaunchConfiguration('enable_vision_perf_log'),
                            'perf_log_path': LaunchConfiguration('vision_perf_log_path'),
                            'use_sim_time': 'false',
                        }.items(),
                    )
                ],
            ),
        ]

    # backend == 'hsv'：保留旧版 color_detector 回退通道
    try:
        color_share = get_package_share_directory('color_detector')
    except PackageNotFoundError:
        return [
            LogInfo(
                msg='[patrol_all_in_one] 未找到 color_detector 包，已跳过定点颜色识别节点启动。'
            )
        ]
    return [
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(color_share, 'launch', 'color_detector_all_in_one.launch.py')
                    ),
                    launch_arguments={
                        'camera_mode': LaunchConfiguration('color_camera_mode'),
                        'launch_voice_node': 'false',
                        'enable_voice': 'true',
                        'enable_voice_announce': 'false',
                        'enable_voice_query': LaunchConfiguration('enable_voice_control'),
                        'use_sim_time': 'false',
                    }.items(),
                )
            ],
        )
    ]


def generate_launch_description():
    patrol_share = get_package_share_directory('patrol_scheduler')
    bringup_share = get_package_share_directory('x3plus_bringup')

    default_map = os.path.expanduser('~/zpc_ws/maps/use_map/lab_v4_clean.yaml')
    default_waypoints = os.path.join(patrol_share, 'config', 'waypoints_lab_v4.yaml')

    map_yaml = LaunchConfiguration('map')
    waypoints_file = LaunchConfiguration('waypoints_file')
    patrol_autostart = LaunchConfiguration('patrol_autostart')
    max_laps = LaunchConfiguration('max_laps')
    exit_on_complete = LaunchConfiguration('exit_on_complete')
    use_ekf = LaunchConfiguration('use_ekf')
    enable_arm = LaunchConfiguration('enable_arm')
    use_watchdog = LaunchConfiguration('use_watchdog')
    enable_buzzer = LaunchConfiguration('enable_buzzer')
    use_voice = LaunchConfiguration('use_voice')
    enable_voice_announce = LaunchConfiguration('enable_voice_announce')
    enable_voice_control = LaunchConfiguration('enable_voice_control')
    voice_port = LaunchConfiguration('voice_port')
    record_perf = LaunchConfiguration('record_perf')
    perf_interval_ms = LaunchConfiguration('perf_interval_ms')
    perf_log_dir = LaunchConfiguration('perf_log_dir')

    declare_args = [
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Nav2 静态地图 .yaml 绝对路径',
        ),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=default_waypoints,
            description='巡检参数与航点 YAML 文件路径',
        ),
        DeclareLaunchArgument(
            'patrol_autostart',
            default_value='true',
            choices=['true', 'false'],
            description='仅控制巡检节点是否自动 configure -> activate 发车（不影响 Nav2 自身激活）',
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
            description='巡检全部圈数完成后是否自动关闭整套栈并触发硬件刹停熄灯（默认 true）',
        ),
        DeclareLaunchArgument(
            'use_ekf',
            default_value='true',
            choices=['true', 'false'],
            description='底盘里程计是否启用修正版 EKF（默认 true）',
        ),
        DeclareLaunchArgument(
            'enable_arm',
            default_value='true',
            choices=['true', 'false'],
            description='URDF 是否包含折叠前置机械臂',
        ),
        DeclareLaunchArgument(
            'use_watchdog',
            default_value='true',
            choices=['true', 'false'],
            description='是否同步启动 safety_watchdog 安全看门狗',
        ),
        DeclareLaunchArgument(
            'enable_buzzer',
            default_value='true',
            choices=['true', 'false'],
            description='看门狗异常故障时是否联动 /Buzzer 短鸣告警（默认 true，正常巡检不响）',
        ),
        DeclareLaunchArgument(
            'use_color_detector',
            default_value='true',
            choices=['true', 'false'],
            description='视觉节点总开关（向后兼容；设为 false 时无论 vision_backend 均不启动视觉节点）',
        ),
        DeclareLaunchArgument(
            'vision_backend',
            default_value='trt',
            choices=['trt', 'hsv', 'none'],
            description='视觉后端：trt=纯 TensorRT YOLO（默认硬币模型），hsv=旧版 color_detector，none=关闭',
        ),
        DeclareLaunchArgument(
            'vision_params_file',
            default_value='',
            description='trt 后端 YAML 参数文件（留空默认硬币 config/vision_trt_pilot.yaml；后续色块可传 color_block_trt.yaml）',
        ),
        DeclareLaunchArgument(
            'enable_vision_perf_log',
            default_value='false',
            choices=['true', 'false'],
            description='trt 后端是否追加记录每次推理耗时与 RSS 到 CSV（默认 false）',
        ),
        DeclareLaunchArgument(
            'vision_perf_log_path',
            default_value='/tmp/vision_trt_perf.csv',
            description='trt 后端性能 CSV 输出路径（仅 enable_vision_perf_log:=true 生效）',
        ),
        DeclareLaunchArgument(
            'color_camera_mode',
            default_value='astra',
            choices=['astra', 'arm'],
            description='旧版 hsv 后端使用的相机预设（astra 或 arm）；trt 后端默认复用 /dev/camera_depth',
        ),
        DeclareLaunchArgument(
            'use_voice',
            default_value='true',
            choices=['true', 'false'],
            description='是否同步启动离线语音节点 voice_announcer（默认 true）',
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
            'voice_port',
            default_value='/dev/myvoice',
            description='离线语音板串口设备路径（仅 use_voice:=true 生效）',
        ),
        DeclareLaunchArgument(
            'record_perf',
            default_value='false',
            choices=['true', 'false'],
            description='是否开启 Jetson tegrastats 录制 CPU/内存/温度/功耗（仅启动一份）',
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

    # 1. 拉起整套真机导航栈（使用 scoped GroupAction + 强制 Nav2 autostart=true，彻底防手误覆盖）
    nav2_all_in_one = GroupAction(
        scoped=True,
        actions=[
            SetLaunchConfiguration('autostart', 'true'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, 'launch', 'all_in_one.launch.py')
                ),
                launch_arguments={
                    'mode': 'nav2',
                    'map': map_yaml,
                    'use_ekf': use_ekf,
                    'enable_arm': enable_arm,
                    'use_color_driver': 'true',
                    'use_watchdog': use_watchdog,
                    'enable_buzzer': enable_buzzer,
                    'use_joy': 'false',
                    'record_perf': record_perf,
                    'perf_interval_ms': perf_interval_ms,
                    'perf_log_dir': perf_log_dir,
                }.items(),
            )
        ],
    )

    # 2. 并行拉起多点巡检调度节点（由 lifecycle_manager_patrol 编排 + 节点内双条件门控等待 Nav2 真正 ACTIVE，零盲等）
    patrol_group = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(patrol_share, 'launch', 'patrol.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'waypoints_file': waypoints_file,
                    'autostart': patrol_autostart,
                    'max_laps': max_laps,
                    'exit_on_complete': exit_on_complete,
                    'enable_voice_announce': enable_voice_announce,
                    'enable_voice_control': enable_voice_control,
                    'record_perf': 'false',
                }.items(),
            )
        ],
    )

    shutdown_safe_stop = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[OpaqueFunction(function=_hardware_safe_stop_on_shutdown)]
        )
    )

    return LaunchDescription([
        *declare_args,
        nav2_all_in_one,
        OpaqueFunction(function=_include_voice_if_enabled),
        OpaqueFunction(function=_include_vision_if_enabled),
        patrol_group,
        shutdown_safe_stop,
    ])
