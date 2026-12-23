#!/usr/bin/env bash
# L4 轻量白名单录包脚本（严禁使用 ros2 bag record -a，防相机/点云拖垮 Jetson）
# 用法：
#   bash eval/record_patrol_bag.sh                                  # 默认 real_patrol_<timestamp>
#   bash eval/record_patrol_bag.sh sim                              # sim_patrol_<timestamp>
#   bash eval/record_patrol_bag.sh real my_run                      # 指定包名 my_run
#   bash eval/record_patrol_bag.sh use_ekf:=true loops:=2           # 按参数自动拼包名（带时间戳防覆盖）
#   bash eval/record_patrol_bag.sh real use_ekf:=true map:=/a/b.yaml
#   # 可加 --dry-run 仅预览输出目录与话题，不实际录包
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TS="$(date +%Y%m%d_%H%M%S)"
DRY_RUN=0
ARGS=()

for arg in "$@"; do
  if [[ "${arg}" == "--dry-run" ]]; then
    DRY_RUN=1
  else
    ARGS+=("${arg}")
  fi
done

sanitize_tag() {
  local raw="$1"
  local key="" val=""
  if [[ "${raw}" == *":="* ]]; then
    key="${raw%%:=*}"
    val="${raw#*:=}"
  elif [[ "${raw}" == *"="* ]]; then
    key="${raw%%=*}"
    val="${raw#*=}"
  else
    val="${raw}"
  fi

  # 若值是路径，只保留文件名并去掉常见后缀
  if [[ "${val}" == *"/"* ]]; then
    val="$(basename "${val}")"
  fi
  val="${val%.yaml}"
  val="${val%.yml}"
  val="${val%.pgm}"

  local combined="${val}"
  if [[ -n "${key}" ]]; then
    combined="${key}_${val}"
  fi
  # 非字母数字下划线短横线统一替换为 _，并合并连续 _
  printf '%s' "${combined}" | sed -E 's/[^A-Za-z0-9_-]+/_/g; s/_+/_/g; s/^_+//; s/_+$//'
}

PREFIX="real"
BAG_NAME=""
HAS_KV=0
for arg in "${ARGS[@]}"; do
  if [[ "${arg}" == *":="* || "${arg}" == *"="* ]]; then
    HAS_KV=1
    break
  fi
done

if [[ "${#ARGS[@]}" -eq 0 ]]; then
  BAG_NAME="${PREFIX}_patrol_${TS}"
elif [[ "${HAS_KV}" -eq 0 && "${#ARGS[@]}" -eq 1 ]]; then
  PREFIX="${ARGS[0]}"
  BAG_NAME="${PREFIX}_patrol_${TS}"
elif [[ "${HAS_KV}" -eq 0 && "${#ARGS[@]}" -eq 2 ]]; then
  # 兼容旧用法：real my_run
  BAG_NAME="${ARGS[1]}"
else
  TAGS=()
  START_IDX=0
  if [[ "${ARGS[0]}" == "real" || "${ARGS[0]}" == "sim" ]]; then
    PREFIX="${ARGS[0]}"
    START_IDX=1
  fi
  for ((i = START_IDX; i < ${#ARGS[@]}; i++)); do
    tag="$(sanitize_tag "${ARGS[i]}")"
    if [[ -n "${tag}" ]]; then
      TAGS+=("${tag}")
    fi
  done
  if [[ "${#TAGS[@]}" -gt 0 ]]; then
    JOINED="$(IFS=_; echo "${TAGS[*]}")"
    BAG_NAME="${PREFIX}_${JOINED}_${TS}"
  else
    BAG_NAME="${PREFIX}_patrol_${TS}"
  fi
fi

BAG_DIR="${SCRIPT_DIR}/bags/${BAG_NAME}"
mkdir -p "${SCRIPT_DIR}/bags"

TOPICS=(
  /tf
  /tf_static
  /odom
  /odom_raw
  /imu/data
  /patrol/status
  /safety/estop
  /cmd_vel
  /safety/state
  /patrol/led_color
  /voice/speak
  /voice/event
)

echo "[L4 Bag Record] 输出目录: ${BAG_DIR}"
echo "[L4 Bag Record] 录制白名单话题 (${#TOPICS[@]} 个): ${TOPICS[*]}"

if [[ "${DRY_RUN}" -eq 1 ]]; then
  echo "[L4 Bag Record] --dry-run 模式，未启动 ros2 bag record。"
  exit 0
fi

echo "[L4 Bag Record] 请在巡检结束后按 Ctrl+C (SIGINT) 正常结束录包！"

exec ros2 bag record \
  "${TOPICS[@]}" \
  -o "${BAG_DIR}"
