"""ROSMASTER X3 PLUS 纯导航启动文件（Nav2 + AMCL + DWB，不开横移）。

职责（对应出厂导航层）：
- 仅启动 nav2_bringup/launch/bringup_launch.py，加载指定地图与 config/nav2_x3plus.yaml。
- 不捆绑底盘与雷达；可随时独立重启或切换地图文件。

前置要求：
  1. 终端 1 已启动底盘：ros2 launch x3plus_bringup bringup.launch.py
  2. 终端 2 已启动雷达：ros2 launch x3plus_bringup lidar.launch.py
  3. 确认 slam.launch.py 未在运行，避免与 amcl 争抢 map -> odom TF。

用法（真机终端 3）：
  ros2 launch x3plus_bringup nav2.launch.py
  # 指定自定义地图：
  ros2 launch x3plus_bringup nav2.launch.py map:=$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_share = get_package_share_directory('x3plus_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    default_map = os.path.expanduser('~/zpc_ws/maps/use_map/lab_v4_clean.yaml')
    default_params = os.path.join(bringup_share, 'config', 'nav2_x3plus.yaml')
    default_bt_xml = os.path.join(bringup_share, 'config', 'navigate_to_pose_no_backup.xml')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    log_level = LaunchConfiguration('log_level')

    declare_args = [
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='静态地图 .yaml 文件绝对路径',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='X3 PLUS 真机 Nav2 参数文件绝对路径',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='真机固定为 false',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            choices=['true', 'false'],
            description='是否自动激活全部 Nav2 生命周期节点',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='True',
            choices=['True', 'False', 'true', 'false'],
            description='是否使用组件容器启动 Nav2（节省 Jetson 内存与通信开销）',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Nav2 日志级别',
        ),
    ]

    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={'default_nav_to_pose_bt_xml': default_bt_xml},
        convert_types=True,
    )

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'autostart': autostart,
            'use_composition': use_composition,
            'log_level': log_level,
        }.items(),
    )

    return LaunchDescription([
        *declare_args,
        nav2_bringup_launch,
    ])
