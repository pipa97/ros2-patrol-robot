#!/bin/bash
# 容器启动脚本,自动加载ROS 2 Humble 和工作空间环境变量
# 指定用 bash 解释器运行此脚本

# 只要下面任意一条命令执行失败（返回非 0），脚本立刻终止退出，防止带着错误继续往下跑
set -e

# 1. 加载容器内预装的 ROS 2 Humble 基础环境变量（让 ros2 命令和系统包生效）
source /opt/ros/humble/setup.bash

# 2. 如果本地挂载进来的工作空间（/ws）已经 colcon build 编译过，就顺便加载你自己的功能包环境
if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi

# 3. 把控制权交接给容器启动时真正要运行的命令（比如 Dockerfile 里的 CMD ["bash"] 或 docker run 后面跟的命令）
# 使用 exec 可以让后续命令直接接管 1 号进程，确保按 Ctrl+C 时能正常向 ROS 节点发送退出信号
exec "$@"