# safety_watchdog — ROSMASTER X3 PLUS 传感器与底盘安全看门狗（`[Task-09]`）

面向 ROS 2 Humble（真机 X3 PLUS 与 Gazebo 仿真通用）的 C++17 安全守护节点。

## 核心能力

1. **三路健康监控**：实时监控 `/scan`（`SensorDataQoS` / `BEST_EFFORT`）、`/odom` 及 REP-105 TF（`odom -> base_footprint` 时效与 `base_footprint -> laser` 连通性）。
2. **故障即刻急停**：任一通道超时立即以 `20 Hz` 持续发布零速 `/cmd_vel`，异步取消 Nav2 活跃目标（`/navigate_to_pose`、`/follow_waypoints`），并触发 X3 PLUS `/Buzzer` 短鸣提醒操作员松开遥控（严禁失明自动归位）。
3. **雷达重启无缝续建闭环**：配合 `x3plus_bringup/launch/lidar.launch.py` 的 `respawn=True, respawn_delay=2.0`，雷达自动重连并稳定输出 15 帧（`~1.5 s`）后，自动比对「掉线瞬间」与「恢复瞬间」的 `/odom` 位姿差：
   - 漂移 `< 0.05 m` 且 `< 3°`：自动解除急停并提示 `slam_toolbox` 可无缝继续建图；
   - 漂移超限：切入 `DRIFT_HOLD` 保持锁车告警，待人工在 Foxglove 确认贴合后通过 `ros2 service call /safety/reset std_srvs/srv/Trigger "{}"` 放行或重扫。

## 常用命令

```bash
# 宿主机 Docker (Humble) 编译与 gtest 验收
colcon build --symlink-install --packages-select safety_watchdog
colcon test --packages-select safety_watchdog --event-handlers console_direct+
colcon test-result --verbose

# 同步到小车 ~/zpc_ws 并编译
bash src/16_safety_watchdog/sync_to_robot.sh

# 真机启动
ros2 launch safety_watchdog watchdog.launch.py

# 查看状态 / 手动复位
ros2 topic echo /safety/status
ros2 service call /safety/reset std_srvs/srv/Trigger "{}"
```
