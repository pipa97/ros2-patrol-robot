"""All-in-one launch: UVC camera driver (usb_cam) + HSV color_detector + smart voice_announcer.

Supports two camera presets via `camera_mode`:
  - `astra` (default): Orbbec Astra RGB (/dev/camera_depth, 640x480 @ 15fps, mjpeg2rgb)
  - `arm`:             Arm USB camera   (/dev/camera_usb,   320x240 @ 15fps, yuyv)

Voice integration:
  - `launch_voice_node:=auto` (default) checks if `voice_announcer_node` is already running
    (e.g. started by patrol_all_in_one.launch.py) and reuses it instead of contending for /dev/myvoice.
  - `enable_voice_announce` (default true): speak "识别到红/绿/蓝/黄色" on /vision/detect_color calls.
    Set false when patrol_scheduler handles announcements to avoid duplicate speech.
  - `enable_voice_query` (default true): answer "这是红/绿/蓝/黄色" when hearing "这是什么颜色".
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_voice_announcer_running() -> bool:
    """Fast local process check (~10 ms, independent of ros2 daemon) for voice_announcer_node."""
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
    pkg_share = get_package_share_directory("color_detector")
    default_params = os.path.join(pkg_share, "config", "color_detector.yaml")

    camera_mode = LaunchConfiguration("camera_mode").perform(context).strip().lower()
    params_file = LaunchConfiguration("params_file").perform(context) or default_params
    enable_debug_image = (
        LaunchConfiguration("enable_debug_image").perform(context).strip().lower() == "true"
    )
    enable_voice = (
        LaunchConfiguration("enable_voice").perform(context).strip().lower() == "true"
    )
    enable_voice_announce = (
        enable_voice
        and LaunchConfiguration("enable_voice_announce").perform(context).strip().lower() == "true"
    )
    enable_voice_query = (
        enable_voice
        and LaunchConfiguration("enable_voice_query").perform(context).strip().lower() == "true"
    )
    launch_voice_mode = LaunchConfiguration("launch_voice_node").perform(context).strip().lower()
    voice_port = LaunchConfiguration("voice_port").perform(context) or "/dev/myvoice"
    use_sim_time = (
        LaunchConfiguration("use_sim_time").perform(context).strip().lower() == "true"
    )

    if camera_mode == "arm":
        default_device = "/dev/camera_usb"
        default_topic = "/arm_camera/image_raw"
        default_width = 320
        default_height = 240
        default_fps = 15.0
        default_fmt = "yuyv"
    else:
        default_device = "/dev/camera_depth"
        default_topic = "/camera/color/image_raw"
        default_width = 640
        default_height = 480
        default_fps = 15.0
        default_fmt = "mjpeg2rgb"

    video_device = LaunchConfiguration("video_device").perform(context) or default_device
    image_topic = LaunchConfiguration("image_topic").perform(context) or default_topic
    pixel_format = LaunchConfiguration("pixel_format").perform(context) or default_fmt

    width_str = LaunchConfiguration("image_width").perform(context)
    height_str = LaunchConfiguration("image_height").perform(context)
    fps_str = LaunchConfiguration("framerate").perform(context)

    image_width = int(width_str) if width_str else default_width
    image_height = int(height_str) if height_str else default_height
    framerate = float(fps_str) if fps_str else default_fps

    usb_cam_params = {
        "video_device": video_device,
        "image_width": image_width,
        "image_height": image_height,
        "framerate": framerate,
        "pixel_format": pixel_format,
        "camera_name": f"x3plus_{camera_mode}_cam",
    }
    if camera_mode == "astra":
        # Astra RGB brightness range is [-64, 64] (hardware default 0);
        # usb_cam defaults to +50 which severely washes out colors.
        usb_cam_params["brightness"] = 0
        usb_cam_params["saturation"] = 80

    usb_cam_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam",
        output="screen",
        parameters=[usb_cam_params],
        remappings=[("image_raw", image_topic)],
    )

    detector_node = Node(
        package="color_detector",
        executable="color_detector_node",
        name="color_detector_node",
        output="screen",
        parameters=[
            params_file,
            {
                "image_topic": image_topic,
                "enable_debug_image": enable_debug_image,
                "enable_voice_announce": enable_voice_announce,
                "enable_voice_query": enable_voice_query,
                "use_sim_time": use_sim_time,
            },
        ],
    )

    actions = [usb_cam_node, detector_node]

    need_voice_node = False
    if enable_voice and (enable_voice_announce or enable_voice_query):
        if launch_voice_mode == "true":
            need_voice_node = True
        elif launch_voice_mode == "auto":
            if _is_voice_announcer_running():
                actions.append(
                    LogInfo(
                        msg="[color_detector_all_in_one] 检测到 voice_announcer_node 已在运行，"
                        "自动复用现有语音节点（跳过重复拉起，避免抢占串口）。"
                    )
                )
            else:
                actions.append(
                    LogInfo(
                        msg="[color_detector_all_in_one] 未检测到 voice_announcer_node，"
                        "自动拉起语音节点以支持颜色播报与语音问答。"
                    )
                )
                need_voice_node = True

    if need_voice_node:
        voice_node = Node(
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
                    "enable_voice_control": True,
                    "use_sim_time": use_sim_time,
                }
            ],
        )
        actions.append(voice_node)

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory("color_detector")
    default_params = os.path.join(pkg_share, "config", "color_detector.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_mode",
                default_value="astra",
                choices=["astra", "arm"],
                description="Camera preset: 'astra' (/dev/camera_depth mjpeg2rgb) or 'arm' (/dev/camera_usb yuyv)",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Path to color_detector YAML parameter file",
            ),
            DeclareLaunchArgument(
                "video_device",
                default_value="",
                description="Optional override for V4L2 device path",
            ),
            DeclareLaunchArgument(
                "image_topic",
                default_value="",
                description="Optional override for camera image topic",
            ),
            DeclareLaunchArgument(
                "image_width",
                default_value="",
                description="Optional override for image width",
            ),
            DeclareLaunchArgument(
                "image_height",
                default_value="",
                description="Optional override for image height",
            ),
            DeclareLaunchArgument(
                "framerate",
                default_value="",
                description="Optional override for camera framerate",
            ),
            DeclareLaunchArgument(
                "pixel_format",
                default_value="",
                description="Optional override for usb_cam pixel_format (e.g. mjpeg2rgb or yuyv)",
            ),
            DeclareLaunchArgument(
                "enable_debug_image",
                default_value="true",
                choices=["true", "false"],
                description="Publish annotated ROI/contour debug image on /vision/debug_image",
            ),
            DeclareLaunchArgument(
                "enable_voice",
                default_value="true",
                choices=["true", "false"],
                description="Master switch for color voice features (announce + query)",
            ),
            DeclareLaunchArgument(
                "enable_voice_announce",
                default_value="true",
                choices=["true", "false"],
                description="Speak detected_<color> when /vision/detect_color succeeds (set false during patrol if scheduler speaks)",
            ),
            DeclareLaunchArgument(
                "enable_voice_query",
                default_value="true",
                choices=["true", "false"],
                description="Answer color_<color> when receiving cmd:query_color ('这是什么颜色')",
            ),
            DeclareLaunchArgument(
                "launch_voice_node",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="Voice node startup mode: 'auto' (reuse if running), 'true' (always launch), 'false' (never launch)",
            ),
            DeclareLaunchArgument(
                "voice_port",
                default_value="/dev/myvoice",
                description="Offline voice module serial device path",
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
