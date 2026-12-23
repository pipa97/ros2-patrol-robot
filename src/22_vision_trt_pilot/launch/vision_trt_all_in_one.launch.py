"""All-in-one launch: Astra RGB camera (usb_cam) + pure-TensorRT vision_trt_node + voice_announcer.

Auto-skips any component that is already running (via fast local pgrep check, independent of
ros2-daemon stale caches) to avoid contending for /dev/camera_depth, /dev/myvoice, or GPU memory.

Defaults to the coin YOLO11n config (config/vision_trt_pilot.yaml) with voice announcement
and performance CSV logging disabled. Override params_file and enable_voice_announce:=true
to switch to config/garbage_trt.yaml.
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_process_running(pattern: str) -> bool:
    """Fast local process check (~10 ms, independent of ros2 daemon)."""
    my_pid = str(os.getpid())
    try:
        proc = subprocess.run(
            ["pgrep", "-f", pattern],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=1.0,
            check=False,
        )
        if proc.returncode != 0:
            return False
        pids = [p.strip() for p in proc.stdout.splitlines() if p.strip() and p.strip() != my_pid]
        return len(pids) > 0
    except Exception:
        return False


def _should_launch(mode: str, pattern: str, label: str, skip_reason: str, actions: list) -> bool:
    if mode == "false":
        return False
    if mode == "true":
        return True
    # mode == "auto"
    if _is_process_running(pattern):
        actions.append(LogInfo(msg=f"[vision_trt_all_in_one] 检测到 {label} 已在运行，跳过拉起（{skip_reason}）。"))
        return False
    actions.append(LogInfo(msg=f"[vision_trt_all_in_one] 未检测到 {label}，自动拉起。"))
    return True


def _build_nodes(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    engine_path = LaunchConfiguration("engine_path").perform(context)
    inspect_service_name = LaunchConfiguration("inspect_service_name").perform(context).strip()
    image_topic = LaunchConfiguration("image_topic").perform(context)
    video_device = LaunchConfiguration("video_device").perform(context)
    voice_port = LaunchConfiguration("voice_port").perform(context) or "/dev/myvoice"

    launch_camera_mode = LaunchConfiguration("launch_camera").perform(context).strip().lower()
    launch_vision_mode = LaunchConfiguration("launch_vision_node").perform(context).strip().lower()
    launch_voice_mode = LaunchConfiguration("launch_voice_node").perform(context).strip().lower()

    enable_debug_image = LaunchConfiguration("enable_debug_image").perform(context).strip().lower() == "true"
    enable_voice_announce = (
        LaunchConfiguration("enable_voice_announce").perform(context).strip().lower() == "true"
    )
    enable_perf_log = LaunchConfiguration("enable_perf_log").perform(context).strip().lower() == "true"
    perf_log_path = LaunchConfiguration("perf_log_path").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() == "true"

    actions = []

    if _should_launch(
        launch_camera_mode,
        "usb_cam_node_exe",
        "usb_cam",
        f"复用现有 {image_topic}，避免抢占 {video_device}",
        actions,
    ):
        actions.append(
            Node(
                package="usb_cam",
                executable="usb_cam_node_exe",
                name="usb_cam",
                output="screen",
                parameters=[
                    {
                        "video_device": video_device,
                        "image_width": 640,
                        "image_height": 480,
                        "framerate": 15.0,
                        "pixel_format": "mjpeg2rgb",
                        "camera_name": "x3plus_astra_cam",
                        "brightness": 0,
                        "saturation": 80,
                    }
                ],
                remappings=[("image_raw", image_topic)],
            )
        )

    if _should_launch(
        launch_vision_mode,
        "lib/vision_trt_pilot/vision_trt_node",
        "vision_trt_pilot_node",
        "避免重复加载 TensorRT 引擎与冲突服务名",
        actions,
    ):
        trt_overrides = {
            "image_topic": image_topic,
            "enable_debug_image": enable_debug_image,
            "enable_voice_announce": enable_voice_announce,
            "enable_perf_log": enable_perf_log,
            "perf_log_path": perf_log_path,
            "use_sim_time": use_sim_time,
        }
        if engine_path:
            trt_overrides["engine_path"] = engine_path
        if inspect_service_name:
            trt_overrides["inspect_service_name"] = inspect_service_name

        actions.append(
            Node(
                package="vision_trt_pilot",
                executable="vision_trt_node",
                name="vision_trt_pilot_node",
                output="screen",
                parameters=[params_file, trt_overrides],
            )
        )

    if enable_voice_announce and _should_launch(
        launch_voice_mode,
        "lib/voice_announcer/voice_announcer_node",
        "voice_announcer_node",
        f"复用现有 /voice/speak，避免抢占串口 {voice_port}",
        actions,
    ):
        actions.append(
            Node(
                package="voice_announcer",
                executable="voice_announcer_node",
                name="voice_announcer_node",
                output="screen",
                parameters=[
                    {
                        "port": voice_port,
                        "baudrate": 115200,
                        "tx_cooldown_sec": 1.2,
                        "rx_mute_after_tx_sec": 0.0,
                        "edge_dedup": False,
                        "enable_voice_control": False,
                        "use_sim_time": use_sim_time,
                    }
                ],
            )
        )

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory("vision_trt_pilot")
    default_params = os.path.join(pkg_share, "config", "vision_trt_pilot.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to vision_trt_pilot YAML config (default: config/vision_trt_pilot.yaml)",
            ),
            DeclareLaunchArgument(
                "engine_path",
                default_value="",
                description="Optional override for TensorRT FP16 engine path (empty keeps YAML value)",
            ),
            DeclareLaunchArgument(
                "inspect_service_name",
                default_value="",
                description="Optional override for Trigger service name (empty keeps YAML value, e.g. /vision/detect_color)",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/color/image_raw",
                description="Camera image topic",
            ),
            DeclareLaunchArgument(
                "video_device",
                default_value="/dev/camera_depth",
                description="Astra RGB V4L2 device path",
            ),
            DeclareLaunchArgument(
                "voice_port",
                default_value="/dev/myvoice",
                description="Offline voice module serial device path",
            ),
            DeclareLaunchArgument(
                "launch_camera",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="Camera driver mode: auto (skip if running), true, false",
            ),
            DeclareLaunchArgument(
                "launch_vision_node",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="vision_trt_node mode: auto (skip if running), true, false",
            ),
            DeclareLaunchArgument(
                "launch_voice_node",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="voice_announcer_node mode: auto (skip if running), true, false",
            ),
            DeclareLaunchArgument(
                "enable_debug_image",
                default_value="true",
                choices=["true", "false"],
                description="Publish annotated image on /vision/trt_debug_image when subscribed",
            ),
            DeclareLaunchArgument(
                "enable_voice_announce",
                default_value="false",
                choices=["true", "false"],
                description="Publish mapped semantic key to /voice/speak on successful detection",
            ),
            DeclareLaunchArgument(
                "enable_perf_log",
                default_value="false",
                choices=["true", "false"],
                description="Append per-inspection latency and RSS metrics to perf_log_path CSV",
            ),
            DeclareLaunchArgument(
                "perf_log_path",
                default_value="/tmp/vision_trt_perf.csv",
                description="CSV output path used when enable_perf_log:=true",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                choices=["true", "false"],
                description="Use simulation clock if true",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
