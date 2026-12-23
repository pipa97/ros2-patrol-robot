#!/usr/bin/env bash
# 一键启动宿主机 Docker RViz2 可视化真机 ROSMASTER X3 PLUS（ROS_DOMAIN_ID=77，RTX 4060 硬件渲染）
# 用法:
#   ./docker/rviz_x3plus.sh             # 默认加载 config/x3plus_real.rviz（切建图/导航时左上角 Fixed Frame 改 map）

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
RVIZ_CFG="${REPO_ROOT}/config/x3plus_real.rviz"
MESH_ROOT="${HOME}/.cache/rosmaster/x3plus_meshes"
IMAGE="${ROS2_RVIZ_IMAGE:-rosmaster-humble-sim:latest}"

# 1. 若本地尚未缓存小车 7 个 X3 PLUS 网格文件，自动从 ros-x3-plus 拉取一次（~20 MB，不进 Git）
if [[ ! -f "${MESH_ROOT}/share/yahboomcar_description/meshes/base_link_X3.STL" ]]; then
  echo "[rviz_x3plus] 首次运行：正在从 ros-x3-plus 缓存 X3 PLUS 3D 网格到 ${MESH_ROOT} ..."
  mkdir -p "${MESH_ROOT}/share/ament_index/resource_index/packages" "${MESH_ROOT}/share/yahboomcar_description/meshes"
  touch "${MESH_ROOT}/share/ament_index/resource_index/packages/yahboomcar_description"
  if ssh -o ClearAllForwardings=yes -o ConnectTimeout=5 ros-x3-plus \
      'tar -C /home/jetson/yahboomcar_ros2_ws/yahboomcar_ws/src/yahboomcar_description -cf - \
        package.xml \
        meshes/base_link_X3.STL \
        meshes/front_left_wheel_X3.STL \
        meshes/front_right_wheel_X3.STL \
        meshes/back_left_wheel_X3.STL \
        meshes/back_right_wheel_X3.STL \
        meshes/camera_link.STL \
        meshes/laser_link.STL' | tar -C "${MESH_ROOT}/share/yahboomcar_description" -xf -; then
    echo "[rviz_x3plus] 网格缓存完成。"
  else
    echo "[rviz_x3plus] 警告：未能从 ros-x3-plus 拉取 3D 网格，将跳过 RobotModel 外观继续启动 RViz2。" >&2
  fi
fi

# 2. 放行本机 Docker X11 渲染权限
DISPLAY="${DISPLAY:-:0}" xhost +local:docker >/dev/null 2>&1 || true

# 3. 启动真机专用 RViz2（独立 ROS_DOMAIN_ID=77，不污染仿真 78 域）
exec docker run --rm \
  --name "rviz2-x3plus-$$" \
  --runtime=nvidia \
  --network=host \
  --ipc=host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e ROS_DOMAIN_ID=77 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${REPO_ROOT}:/ws:rw" \
  -v "${MESH_ROOT}:/x3plus_meshes:ro" \
  "${IMAGE}" \
  bash -c 'source /opt/ros/humble/setup.bash && export AMENT_PREFIX_PATH="/x3plus_meshes:${AMENT_PREFIX_PATH}" && exec rviz2 -d /ws/config/x3plus_real.rviz'
