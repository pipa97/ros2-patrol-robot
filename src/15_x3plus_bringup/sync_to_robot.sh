#!/usr/bin/env bash
# 将本仓库 src/15_x3plus_bringup/ 同步到真机 ros-x3-plus:~/zpc_ws/src/x3plus_bringup/
# 并执行 colcon build --symlink-install --packages-select x3plus_bringup
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/x3plus_bringup/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/x3plus_bringup ~/zpc_ws/maps"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='__pycache__' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building x3plus_bringup on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
  source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select x3plus_bringup
'"

echo "Done. 真机一键组合启动："
echo "  建图：ros2 launch x3plus_bringup all_in_one.launch.py mode:=slam"
echo "  导航：ros2 launch x3plus_bringup all_in_one.launch.py mode:=nav2 map:=\$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml"
echo "或 5 层独立启动："
echo "  1. 底盘：ros2 launch x3plus_bringup bringup.launch.py"
echo "  2. 雷达：ros2 launch x3plus_bringup lidar.launch.py"
echo "  3. 建图：ros2 launch x3plus_bringup slam.launch.py"
echo "  4. 导航：ros2 launch x3plus_bringup nav2.launch.py"
echo "  5. 操作：ros2 launch x3plus_bringup joy.launch.py  或  ros2 run yahboomcar_ctrl yahboom_keyboard"
