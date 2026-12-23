#!/usr/bin/env bash
# 将本仓库 src/18_status_indicator/ 同步到真机 ros-x3-plus:~/zpc_ws/src/status_indicator/ 并编译。
# 仅新增该包目录，不修改原厂包与 x3plus_bringup。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/status_indicator/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/status_indicator"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='README.md' \
  --exclude='__pycache__' \
  --exclude='.pytest_cache' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building status_indicator on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
  source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select status_indicator
'"

echo "Done. 真机启动（先停掉原厂 Mcnamu_driver_X3，二选一）："
echo "  ros2 launch status_indicator color_driver.launch.py"
