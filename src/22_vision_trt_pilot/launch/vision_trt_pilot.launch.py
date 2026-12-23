"""Launch standalone pure-TensorRT pilot node (optional Astra RGB camera & voice_announcer)."""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_voice_announcer_running() -> bool:
    my_pid = str(os.getpid())
    try:
        proc = subprocess.run(
            ["pgrep", "-f", "voice_announcer_node"],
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


def _build_nodes(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    engine_path = LaunchConfiguration("engine_path").perform(context)
    image_topic = LaunchConfiguration("image_topic").perform(context)
    enable_debug_image = LaunchConfiguration("enable_debug_image").perform(context).strip().lower() == "true"
    enable_perf_log = LaunchConfiguration("enable_perf_log").perform(context).strip().lower() == "true"
    perf_log_path = LaunchConfiguration("perf_log_path").perform(context)
    enable_voice_announce = (
        LaunchConfiguration("enable_voice_announce").perform(context).strip().lower() == "true"
    )
    launch_voice_mode = LaunchConfiguration("launch_voice_node").perform(context).strip().lower()
    voice_port = LaunchConfiguration("voice_port").perform(context) or "/dev/myvoice"
    launch_camera = LaunchConfiguration("launch_camera").perform(context).strip().lower() == "true"
    video_device = LaunchConfiguration("video_device").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() == "true"

    actions = []

    if launch_camera:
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

    trt_overrides = {
        "image_topic": image_topic,
        "enable_debug_image": enable_debug_image,
        "enable_perf_log": enable_perf_log,
        "perf_log_path": perf_log_path,
        "enable_voice_announce": enable_voice_announce,
        "use_sim_time": use_sim_time,
    }
    if engine_path:
        trt_overrides["engine_path"] = engine_path

    actions.append(
        Node(
            package="vision_trt_pilot",
            executable="vision_trt_node",
            name="vision_trt_pilot_node",
            output="screen",
            parameters=[params_file, trt_overrides],
        )
    )

    need_voice_node = False
    if enable_voice_announce:
        if launch_voice_mode == "true":
            need_voice_node = True
        elif launch_voice_mode == "auto":
            if _is_voice_announcer_running():
                actions.append(
                    LogInfo(
                        msg="[vision_trt_pilot] 检测到 voice_announcer_node 已在运行，直接复用 /voice/speak。"
                    )
                )
            else:
                actions.append(
                    LogInfo(
                        msg="[vision_trt_pilot] 未检测到 voice_announcer_node，自动拉起语音节点。"
                    )
                )
                need_voice_node = True

    if need_voice_node:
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
                description="Path to vision_trt_pilot YAML parameter file",
            ),
            DeclareLaunchArgument(
                "engine_path",
                default_value="",
                description="Optional override for TensorRT FP16 engine path (defaults to YAML value)",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="/camera/color/image_raw",
                description="Subscribed RGB image topic",
            ),
            DeclareLaunchArgument(
                "enable_debug_image",
                default_value="false",
                choices=["true", "false"],
                description="Publish annotated image on /vision/trt_debug_image when subscribed",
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
                "enable_voice_announce",
                default_value="false",
                choices=["true", "false"],
                description="Publish mapped semantic key to /voice/speak on successful detection",
            ),
            DeclareLaunchArgument(
                "launch_voice_node",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="Voice node startup mode when enable_voice_announce:=true",
            ),
            DeclareLaunchArgument(
                "voice_port",
                default_value="/dev/myvoice",
                description="Offline voice module serial device path",
            ),
            DeclareLaunchArgument(
                "launch_camera",
                default_value="false",
                choices=["true", "false"],
                description="Also launch Astra RGB usb_cam (/dev/camera_depth, brightness=0)",
            ),
            DeclareLaunchArgument(
                "video_device",
                default_value="/dev/camera_depth",
                description="Camera device used when launch_camera:=true",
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
