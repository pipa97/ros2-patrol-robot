# patrol_scheduler (`[Task-08]`)

工业级 C++17 `rclcpp_lifecycle::LifecycleNode` 多点巡检调度节点，负责从 YAML 加载有序航点并通过 Nav2 `/navigate_to_pose` 逐点调度巡检，联动 `src/16_safety_watchdog` 实现安全断点续巡、遮挡重试跳过与异常停机告警。

## 核心能力

- **纯 C++17 状态机（`patrol_core`）**：零 ROS 依赖，`gtest` 全覆盖；支持顺序/循环巡检、到点停顿、单点超时取消重试与人工暂停/恢复。
- **遮挡绕行与完全堵死跳过（禁用盲倒车恢复）**：
  - 由 Nav2 代价地图动态绕障；因 X3 PLUS 后方 `±90°` 雷达已屏蔽，真机导航栈使用定制行为树 `x3plus_bringup/config/navigate_to_pose_no_backup.xml`（彻底移除 `<BackUp>` 恢复节点、仅保留 `ClearEntireCostmap` + `2 s` `Wait`，`RecoveryNode` 重试上限降为 `2`）并配合 `velocity_smoother.min_velocity[0] = 0.0` 双保险，杜绝航点堵死时向后盲倒撞桌导致 AMCL 定位错位。
  - 调度器侧配合 `plan_blocked_timeout_sec`（默认 `10.0 s`）：当 Nav2 规划器持续输出 `distance_remaining == 0.00 m`（路径/目标被堵死）时，不误判为物理卡死红灯停机，而是主动取消并计入重试；重试超限后触发 `3.0 s` `/Buzzer` 鸣叫 + 琥珀黄快闪（`/patrol/led_color=skip_yellow_blink`）并自动跳过前往下一航点。
- **高处卡住 5 s 兜底**：监控 `distance_remaining` 有效进展（规避起步规划与近目标原地对航向误报）；连续 `5.0 s` 卡滞立即取消 Goal、锁定 `FAULT_LOCKED`、`3.0 s` 蜂鸣器鸣叫 + 红灯常亮，等待人工排障后调用 `/patrol/resume` 解锁。
- **雷达掉线断点续巡与连续掉线熔断**：
  - 偶发掉线（`/safety/estop=true`）：立刻挂起锁死断点索引，绝不将看门狗 `CancelGoal` 误计为失败；恢复后延迟 `1.0 s` 自动续巡。
  - 连续掉线（默认 `60 s` 内触发 `>= 3` 次急停）：立即进入 `FAULT_LOCKED` 停机锁死，鸣叫 `3.0 s` 蜂鸣器 + 亮红灯，禁止自动续巡。

## 常用命令

```bash
# Docker Humble 构建与 TDD 单元测试
colcon build --symlink-install --packages-select patrol_scheduler
colcon test --packages-select patrol_scheduler --event-handlers console_direct+
colcon test-result --verbose

# Gazebo 仿真运行
ros2 launch patrol_scheduler patrol.launch.py use_sim_time:=true \
  waypoints_file:=$(ros2 pkg prefix patrol_scheduler)/share/patrol_scheduler/config/waypoints_sim.yaml

# 同步到 X3 PLUS 真机并编译
bash src/17_patrol_scheduler/sync_to_robot.sh

# 真机一键启动（底盘 + 雷达 + Nav2 + 看门狗 + 多点巡检，Ctrl+C 一键全关）
ros2 launch patrol_scheduler patrol_all_in_one.launch.py
# 指定跑 3 圈并开启性能录制（max_laps:=0 为无限循环，默认 1 圈）
ros2 launch patrol_scheduler patrol_all_in_one.launch.py max_laps:=3 record_perf:=true \
  map:=$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml

# 或分终端单独启动巡检节点（可选 record_perf:=true 开启 Jetson tegrastats 性能录制）
ros2 launch patrol_scheduler patrol.launch.py
ros2 launch patrol_scheduler patrol.launch.py record_perf:=true
ros2 topic echo /patrol/status
ros2 topic echo /patrol/led_color
ros2 service call /patrol/pause std_srvs/srv/Trigger "{}"
ros2 service call /patrol/resume std_srvs/srv/Trigger "{}"
```
