#!/usr/bin/env bash
# Sync src/22_vision_trt_pilot/ -> ros-x3-plus:~/zpc_ws/src/vision_trt_pilot/ and build.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/src/vision_trt_pilot/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ~/zpc_ws/src/vision_trt_pilot"
rsync -av --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude='sync_to_robot.sh' \
  --exclude='__pycache__' \
  --exclude='.pytest_cache' \
  --exclude='*.pyc' \
  "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"

echo "Building vision_trt_pilot on ${REMOTE_HOST}..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "bash -lc '
  source /opt/ros/humble/setup.bash
  cd ~/zpc_ws
  colcon build --symlink-install --packages-select vision_trt_pilot
'"
