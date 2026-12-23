#!/usr/bin/env bash
# 将本仓库 eval/ 目录同步到真机 ros-x3-plus:~/zpc_ws/eval/（纯 Python/pytest，无需 colcon 编译）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REMOTE_HOST="${1:-ros-x3-plus}"
REMOTE_DIR="${2:-~/zpc_ws/eval/}"
SSH_OPTS="-o ClearAllForwardings=yes"

echo "Syncing ${SCRIPT_DIR}/ -> ${REMOTE_HOST}:${REMOTE_DIR}"
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ${REMOTE_DIR}"

if command -v rsync >/dev/null 2>&1; then
  rsync -av --delete \
    -e "ssh ${SSH_OPTS}" \
    --exclude='sync_to_robot.sh' \
    --exclude='reports/' \
    --exclude='bags/' \
    --exclude='.pytest_cache/' \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    "${SCRIPT_DIR}/" "${REMOTE_HOST}:${REMOTE_DIR}"
else
  echo "未检测到 rsync，自动切换为 tar + ssh 同步..."
  tar -C "${SCRIPT_DIR}" \
    --exclude='sync_to_robot.sh' \
    --exclude='reports' \
    --exclude='bags' \
    --exclude='.pytest_cache' \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    -cf - . | ssh ${SSH_OPTS} "${REMOTE_HOST}" "tar -C ${REMOTE_DIR} -xf -"
fi

echo "Done. 真机一键验收示例（先在终端 1 启动 patrol_all_in_one.launch.py patrol_autostart:=false exit_on_complete:=false）："
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_1_lifecycle"
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_2_pause_resume"
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_3_estop_resume"
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_4_frequent_estop_lock"
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_5_stall_lock"
echo "  python3 -m pytest ~/zpc_ws/eval/ -k test_6_blocked_skip"
