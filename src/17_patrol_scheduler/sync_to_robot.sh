#!/usr/bin/env bash
# 将本仓库 src/17_patrol_scheduler/ 同步到真机 ros-x3-plus:~/zpc_ws/src/patrol_scheduler/
# 并在真机执行 colcon build --symlink-install --packages-select patrol_scheduler
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/patrol_scheduler/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/patrol_scheduler"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='__pycache__' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building patrol_scheduler on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
  source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select patrol_scheduler
'"

echo "Done. 真机启动命令："
echo "  ros2 launch patrol_scheduler patrol.launch.py"
