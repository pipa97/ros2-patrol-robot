# 【基础镜像】拉取官方 ROS 2 Humble 桌面版（底层是 Ubuntu 22.04，自带 RViz2 和基础 ROS 2 工具）
FROM ros2-humble:usb-cam

# 【补充常用可视化插件】Foxglove 桥接与 rqt TF 树插件
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-foxglove-bridge \
    ros-humble-rqt-tf-tree \
    && rm -rf /var/lib/apt/lists/*

# 【设置默认工作目录】进容器后终端默认停在 /ws（运行时会把你本地的 rosmaster 仓库挂载到这里）
WORKDIR /ws

# 【拷入启动脚本】
COPY docker/ros2-humble/start.sh /start.sh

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