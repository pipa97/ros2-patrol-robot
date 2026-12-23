"""ROSMASTER X3 PLUS on-demand 2D HSV color detector launch file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("color_detector")
    default_params = os.path.join(pkg_share, "config", "color_detector.yaml")

    params_file = LaunchConfiguration("params_file")
    image_topic = LaunchConfiguration("image_topic")
    enable_debug_image = LaunchConfiguration("enable_debug_image")
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_args = [
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
            description="Path to color_detector YAML parameter file",
        ),
        DeclareLaunchArgument(
            "image_topic",
            default_value="/camera/color/image_raw",
            description="Input camera RGB Image topic (Astra RGB default; override for arm camera)",
        ),
        DeclareLaunchArgument(
            "enable_debug_image",
            default_value="true",
            choices=["true", "false"],
            description="Publish annotated ROI/contour debug image on /vision/debug_image",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
            description="Use simulation clock if true",
        ),
    ]

    detector_node = Node(
        package="color_detector",
        executable="color_detector_node",
        name="color_detector_node",
        output="screen",
        parameters=[
            params_file,
            {
                "image_topic": image_topic,
                "enable_debug_image": ParameterValue(enable_debug_image, value_type=bool),
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            },
        ],
    )

    return LaunchDescription([
        *declare_args,
        detector_node,
    ])
