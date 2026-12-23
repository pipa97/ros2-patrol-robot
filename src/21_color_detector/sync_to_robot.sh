#!/usr/bin/env bash
# Sync src/21_color_detector/ -> ros-x3-plus:~/zpc_ws/src/color_detector/ and build.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/color_detector/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/color_detector"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='__pycache__' \
  --exclude='.pytest_cache' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building color_detector on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select color_detector
'"

echo "Done. Test on robot:"
echo "  python3 -m pytest ~/zpc_ws/src/color_detector/test -v"
echo "  ros2 launch color_detector color_detector.launch.py"
echo "  ros2 service call /vision/detect_color std_srvs/srv/Trigger \"{}\""
