"""ROSMASTER X3 PLUS offline voice announcer & safety-gated RX bridge launch."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("voice_announcer")
    default_params = os.path.join(pkg_share, "config", "voice_announcer.yaml")

    params_file = LaunchConfiguration("voice_params_file")
    port = LaunchConfiguration("port")
    baudrate = LaunchConfiguration("baudrate")
    tx_cooldown_sec = LaunchConfiguration("tx_cooldown_sec")
    rx_mute_after_tx_sec = LaunchConfiguration("rx_mute_after_tx_sec")
    enable_voice_control = LaunchConfiguration("enable_voice_control")
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_args = [
        DeclareLaunchArgument(
            "voice_params_file",
            default_value=default_params,
            description="Path to voice_announcer YAML parameter file",
        ),
        DeclareLaunchArgument(
            "port",
            default_value="/dev/myvoice",
            description="Offline voice module UART device path",
        ),
        DeclareLaunchArgument(
            "baudrate",
            default_value="115200",
            description="Offline voice module UART baudrate",
        ),
        DeclareLaunchArgument(
            "tx_cooldown_sec",
            default_value="1.2",
            description="Minimum interval between consecutive TX voice frames (seconds)",
        ),
        DeclareLaunchArgument(
            "rx_mute_after_tx_sec",
            default_value="0.0",
            description="Optional post-TX RX quiet window to suppress speaker self-echo (seconds)",
        ),
        DeclareLaunchArgument(
            "enable_voice_control",
            default_value="true",
            choices=["true", "false"],
            description="Whether RX bidirectional voice commands are forwarded when safe",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
            description="Use simulation clock if true",
        ),
    ]

    voice_node = Node(
        package="voice_announcer",
        executable="voice_announcer_node",
        name="voice_announcer_node",
        output="screen",
        parameters=[
            params_file,
            {
                "port": port,
                "baudrate": ParameterValue(baudrate, value_type=int),
                "tx_cooldown_sec": ParameterValue(tx_cooldown_sec, value_type=float),
                "rx_mute_after_tx_sec": ParameterValue(rx_mute_after_tx_sec, value_type=float),
                "enable_voice_control": ParameterValue(enable_voice_control, value_type=bool),
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            },
        ],
    )

    return LaunchDescription([
        *declare_args,
        voice_node,
    ])
