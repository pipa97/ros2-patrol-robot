#!/usr/bin/env bash
# 将本仓库 src/16_safety_watchdog/ 同步到真机 ros-x3-plus:~/zpc_ws/src/safety_watchdog/
# 并在真机执行 colcon build --symlink-install --packages-select safety_watchdog
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/safety_watchdog/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/safety_watchdog"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='__pycache__' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building safety_watchdog on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  source ~/yahboomcar_ros2_ws/software/library_ws/install/setup.bash
  source ~/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select safety_watchdog
'"

echo "Done. 真机启动命令："
echo "  ros2 launch safety_watchdog watchdog.launch.py"
