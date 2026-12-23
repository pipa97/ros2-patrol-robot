# 【基础镜像】拉取官方 ROS 2 Humble 桌面版（底层是 Ubuntu 22.04，自带 RViz2 和基础 ROS 2 工具）
FROM osrf/ros:humble-desktop

# 【全局环境变量】写入镜像内部，后续构建过程和容器运行时都会自动生效
# DEBIAN_FRONTEND=noninteractive : 让 apt 安装全程静默，不要弹出时区/确认框导致构建卡死
# ROS_DISTRO=humble              : 明确标识 ROS 发行版
# RMW_IMPLEMENTATION             : 指定底层 DDS 通信中间件为 Fast DDS，与真机保持一致
# TURTLEBOT3_MODEL=waffle        : 指定默认仿真小车型号（waffle 带 360° 激光雷达）
# GAZEBO_MODEL_PATH              : 告诉 Gazebo 直接去本地找小车模型，避免启动时联网下载卡死
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    TURTLEBOT3_MODEL=waffle \
    GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models \
    GAZEBO_MODEL_DATABASE_URI=""

# 【切换构建 Shell】Docker 默认用功能较弱的 /bin/sh 执行 RUN 命令，这里切换成 /bin/bash
SHELL ["/bin/bash", "-c"]

# 【替换国内镜像源】将容器内的 Ubuntu 软件源和 ROS 2 官方源替换为清华 TUNA 镜像，大幅提升下载速度
RUN sed -i 's@http://.*archive.ubuntu.com@https://mirrors.tuna.tsinghua.edu.cn@g' /etc/apt/sources.list && \
    sed -i 's@http://.*security.ubuntu.com@https://mirrors.tuna.tsinghua.edu.cn@g' /etc/apt/sources.list && \
    sed -i 's@http://packages.ros.org/ros2/ubuntu@https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu@g' /etc/apt/sources.list.d/ros2*.list 2>/dev/null || true

# 【批量安装核心依赖】
# --no-install-recommends : 只装必需依赖，不装多余推荐包，减小镜像体积
# 仿真引擎与车型 : gazebo-ros-pkgs / gazebo-ros2-control / ros2-control / ros2-controllers / turtlebot3
# 建图与导航栈   : navigation2 / nav2-bringup / slam-toolbox
# 可视化与调试   : foxglove-bridge（连 Foxglove）/ teleop-twist-keyboard（键盘遥控）/ tf2-tools（画 TF 树）/ mesa-utils（提供 glxinfo 测显卡）
# 编译与测试工具 : colcon（ROS 2 编译工具）/ pytest（Week 2 单元测试）/ git / vim
# 末尾 rm -rf /var/lib/apt/lists/* : 装完立刻删掉 apt 索引缓存，防止白占几百 MB 镜像空间
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-turtlebot3 \
    ros-humble-turtlebot3-gazebo \
    ros-humble-turtlebot3-simulations \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-foxglove-bridge \
    ros-humble-teleop-twist-keyboard \
    ros-humble-tf2-tools \
    ros-humble-rqt-tf-tree \
    ros-humble-rviz-imu-plugin \
    ros-humble-rmw-fastrtps-cpp \
    mesa-utils \
    python3-colcon-common-extensions \
    python3-pytest \
    git \
    vim \
    && rm -rf /var/lib/apt/lists/*

# 【地图精修工具】独立增量层安装 GIMP 与 PIL（保留上层缓存；原生支持 8-bit 灰度 Raw .pgm 地图修补）
RUN apt-get update && apt-get install -y --no-install-recommends \
    gimp \
    python3-pil \
    && rm -rf /var/lib/apt/lists/*

# 【设置默认工作目录】进容器后终端默认停在 /ws（运行时会把你本地的 rosmaster 仓库挂载到这里）
WORKDIR /ws

# 【拷入启动脚本】从构建上下文（仓库根目录）把 docker/sim/start.sh 复制进镜像根目录 /start.sh
COPY docker/sim/start.sh /start.sh

# 【赋予执行权限 & 配置交互终端自动 source】
# 注意：ENTRYPOINT 只在容器刚启动时执行一次；以后用 docker exec 新开第二、第三个终端时不会走 ENTRYPOINT，
# 所以必须把 source 命令也追加到 /root/.bashrc 里，确保每个新开的终端都能直接用 ros2 命令
RUN chmod +x /start.sh && \
    echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc

# 【容器入口点】每次启动容器必先执行 /start.sh
ENTRYPOINT ["/start.sh"]

# 【默认命令】如果没有在外部指定其他命令，启动容器后默认打开一个 bash 终端
CMD ["bash"]