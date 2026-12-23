"""ROSMASTER X3 PLUS 纯底盘启动文件（零修改原厂代码，与雷达/建图/导航/操作完全解耦）。

职责（对应出厂底盘层）：
1. 加载实测专属模型包 x3plus_description（urdf/x3plus.urdf.xacro），由 robot_state_publisher
   单一事实来源发布完整静态 TF：base_footprint -> base_link -> laser (+0.110, 0, +0.0625)、imu_link、camera_link。
2. 启动 x3plus_description/wheel_joint_state_pub 发布 4 个麦轮连续关节状态。
3. 启动原厂串口驱动 Mcnamu_driver_X3（独占 /dev/myserial）。
4. 启动里程计：默认修正版 EKF 模式（use_ekf:=true），由 ekf_filter_node 独家发布 odom -> base_footprint TF；
   传 use_ekf:=false 可切回纯轮式模式做 A/B 对照。

不包含：激光雷达（请另开终端跑 lidar.launch.py）、手柄/键盘（joy.launch.py / yahboom_keyboard）、
        建图（slam.launch.py）、导航（nav2.launch.py）。

用法（真机终端 1）：
  ros2 launch x3plus_bringup bringup.launch.py
  # 可选参数：
  #   use_ekf:=false     切回纯轮式里程计（默认 true）
  #   enable_arm:=false  隐藏 URDF 前置机械臂（默认 true）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('x3plus_bringup')
    desc_share = get_package_share_directory('x3plus_description')

    default_model = os.path.join(desc_share, 'urdf', 'x3plus.urdf.xacro')
    default_ekf_params = os.path.join(bringup_share, 'config', 'ekf_x3plus_clean.yaml')
    imu_filter_config = os.path.join(
        get_package_share_directory('yahboomcar_bringup'),
        'param',
        'imu_filter_param.yaml',
    )

    use_ekf = LaunchConfiguration('use_ekf')
    enable_arm = LaunchConfiguration('enable_arm')
    use_color_driver = LaunchConfiguration('use_color_driver')
    ekf_params = LaunchConfiguration('ekf_params')

    declare_args = [
        DeclareLaunchArgument(
            'use_ekf',
            default_value='true',
            choices=['true', 'false'],
            description='true: 启用修正版 EKF（默认）；false: 纯轮式里程计（A/B 对照）',
        ),
        DeclareLaunchArgument(
            'enable_arm',
            default_value='true',
            choices=['true', 'false'],
            description='URDF 中是否包含折叠前置机械臂',
        ),
        DeclareLaunchArgument(
            'use_color_driver',
            default_value='true',
            choices=['true', 'false'],
            description='true: status_indicator/color_driver（默认，支持 /RGBColor 纯色灯效）；false: 原厂 Mcnamu_driver_X3（二选一）',
        ),
        DeclareLaunchArgument(
            'ekf_params',
            default_value=default_ekf_params,
            description='修正版 EKF 参数文件绝对路径（仅 use_ekf:=true 生效）',
        ),
    ]

    # 1. 专属实测 URDF 与 4 麦轮关节状态（单一事实来源发布 base_footprint -> base_link -> laser/imu_link）
    robot_description = ParameterValue(
        Command(['xacro ', default_model, ' enable_arm:=', enable_arm]),
        value_type=str,
    )
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )
    wheel_joint_state_node = Node(
        package='x3plus_description',
        executable='wheel_joint_state_pub',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    # 2. 底盘串口驱动二选一（独占 /dev/myserial）：原厂 Mcnamu_driver_X3 或纯色扩展 color_driver
    driver_node = Node(
        package='yahboomcar_bringup',
        executable='Mcnamu_driver_X3',
        condition=UnlessCondition(use_color_driver),
        output='screen',
    )
    color_driver_node = Node(
        package='status_indicator',
        executable='color_driver',
        condition=IfCondition(use_color_driver),
        output='screen',
    )

    # 3A. 纯轮式模式（默认，use_ekf:=false）：base_node_X3 独家发 TF 并重映射 /odom_raw -> /odom
    base_node_wheel_only = Node(
        package='yahboomcar_base_node',
        executable='base_node_X3',
        condition=UnlessCondition(use_ekf),
        parameters=[{
            'pub_odom_tf': True,
            'linear_scale_x': 1.0,
            'linear_scale_y': 1.0,
            'angular_scale': 1.0,
        }],
        remappings=[('odom_raw', 'odom')],
    )

    # 3B. 修正版 EKF 模式（可选，use_ekf:=true）：由 ekf_filter_node 独家发 TF
    base_node_for_ekf = Node(
        package='yahboomcar_base_node',
        executable='base_node_X3',
        condition=IfCondition(use_ekf),
        parameters=[{
            'pub_odom_tf': False,
            'linear_scale_x': 1.0,
            'linear_scale_y': 1.0,
            'angular_scale': 1.0,
        }],
    )
    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        condition=IfCondition(use_ekf),
        parameters=[imu_filter_config],
    )
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        condition=IfCondition(use_ekf),
        output='screen',
        parameters=[ekf_params],
        remappings=[('/odometry/filtered', '/odom')],
    )

    return LaunchDescription([
        *declare_args,
        robot_state_publisher_node,
        wheel_joint_state_node,
        driver_node,
        color_driver_node,
        base_node_wheel_only,
        base_node_for_ekf,
        imu_filter_node,
        ekf_node,
    ])
