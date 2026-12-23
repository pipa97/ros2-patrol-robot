import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('x3plus_description')
    default_model = os.path.join(pkg_share, 'urdf', 'x3plus.urdf.xacro')
    default_rviz = os.path.join(pkg_share, 'rviz', 'x3plus_preview.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_arm = LaunchConfiguration('enable_arm')
    publish_wheel_joints = LaunchConfiguration('publish_wheel_joints')
    model = LaunchConfiguration('model')
    rviz_config = LaunchConfiguration('rviz_config')

    robot_description = ParameterValue(
        Command(['xacro ', model, ' enable_arm:=', enable_arm]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Whether to launch RViz2 preview window',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'enable_arm',
            default_value='true',
            choices=['true', 'false'],
            description='Include folded front robotic arm in URDF',
        ),
        DeclareLaunchArgument(
            'publish_wheel_joints',
            default_value='true',
            choices=['true', 'false'],
            description='Publish 4 mecanum wheel joint states for RViz/Foxglove display',
        ),
        DeclareLaunchArgument(
            'model',
            default_value=default_model,
            description='Absolute path to x3plus.urdf.xacro',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='Absolute path to RViz2 config file',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='x3plus_description',
            executable='wheel_joint_state_pub',
            output='screen',
            condition=IfCondition(publish_wheel_joints),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
