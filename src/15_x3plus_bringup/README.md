# x3plus_bringup — ROSMASTER X3 PLUS 真机分层启动包

配合自定义实测模型包 `x3plus_description` 使用的独立 ROS 2 Humble 启动与参数包，**零修改真机原厂工作空间（`~/yahboomcar_ros2_ws`）**，并参照出厂习惯将 **底盘 / 雷达 / 建图 / 导航 / 操作** 完全拆分为独立模块，互不捆绑、按需单开终端。

- 本机仓库位置：`src/15_x3plus_bringup`
- 真机工作空间位置：`~/zpc_ws/src/x3plus_bringup`

## 为什么要单独做一个包?

1. 使用单独的urdf,建图更加准确
2. 为后续使用深度相继建图

## 核心特性

1. **5 层完全解耦**：底盘、雷达、建图、导航、手柄/键盘操作各自独立启动。重扫地图或从建图切换到导航时，直接关掉 `slam.launch.py` 即可，无需重启底盘和雷达。
2. **实测专属 URDF 单一 TF 源**：底盘层加载 `x3plus_description/urdf/x3plus.urdf.xacro`，由 `robot_state_publisher` 独家发布 `base_footprint -> base_link -> laser (+0.110, 0, +0.0625)`、`imu_link`、`camera_link`，彻底淘汰原厂失真 URDF（`+0.0435`）与冗余静态 TF。
3. **干净里程计与可选修正版 EKF**：默认 `use_ekf:=false`（`base_node_X3` 独家发布 `odom -> base_footprint` 并重映射 `/odom_raw -> /odom`），规避原厂 EKF 偏航与跳变；传 `use_ekf:=true` 可切到 `config/ekf_x3plus_clean.yaml` 做 A/B 对照。
4. **4ROS 雷达防遮挡配置**：保持 `angle_min/max = ±180°`（固定 2000 点兼容 Karto），用 `ignore_array: "-180,-90,90,180"` 屏蔽后方立柱拖尾，配合 `range_min: 0.28` / `range_max: 30.0`。
5. **X3 PLUS 专属真机 Nav2 参数**：基于 Humble 官方模板定制 `config/nav2_x3plus.yaml`（`use_sim_time: False`、`nav2_amcl::OmniMotionModel`、实测矩形轮廓 `0.33 m × 0.28 m`、统一 `base_footprint`、保守限速 `0.22 m/s` / `0.7 rad/s`、**不开横移**、正常导航禁止盲倒车）。

## 目录结构

| 路径                                | 所属层             | 作用                                                                                             |
| :---------------------------------- | :----------------- | :----------------------------------------------------------------------------------------------- |
| `launch/bringup.launch.py`        | **1. 底盘**  | 实测 URDF + 4 麦轮关节 + `Mcnamu_driver_X3` + 纯轮式/可选 EKF 里程计                           |
| `launch/lidar.launch.py`          | **2. 雷达**  | YDLIDAR TG30 (4ROS) 纯驱动（不发重复静态 TF）                                                    |
| `launch/slam.launch.py`           | **3. 建图**  | 纯 `slam_toolbox` 在线异步建图                                                                 |
| `launch/nav2.launch.py`           | **4. 导航**  | 纯 `nav2_bringup`（默认加载 `~/zpc_ws/maps/use_map/lab_v4_clean.yaml`，可用 `map:=...` 覆盖） |
| `launch/joy.launch.py`            | **5. 操作**  | 纯手柄遥控（`joy_node` + `yahboom_joy_X3`）；键盘请独立跑 `yahboom_keyboard`               |
| `launch/perf.launch.py`           | **6. 监控**  | 独立 Jetson `tegrastats` 性能录制（CPU/内存/温度/功耗，防重复拉起，可单开或由一键启动复用） |
| `launch/all_in_one.launch.py`     | **一键组合** | 按时序串联底盘 + 雷达 + 建图/导航（二选一）+ 看门狗 + 可选手柄 / 性能录制                        |
| `config/ydlidar_x3plus_4ros.yaml` | 雷达配置           | 4ROS 雷达参数（`±90°` 有效前视、`0.28~30.0 m`）                                            |
| `config/slam_toolbox_x3plus.yaml` | 建图配置           | `slam_toolbox` 参数（`HuberLoss`、`0.30~30.0 m`）                                          |
| `config/nav2_x3plus.yaml`         | 导航配置           | X3 PLUS 真机 Nav2 参数（不开横移、实测轮廓、`OmniMotionModel`）                                |
| `config/ekf_x3plus_clean.yaml`    | 底盘可选           | 修正版 EKF 参数（仅 `bringup.launch.py use_ekf:=true` 时生效）                                 |
| `sync_to_robot.sh`                | 同步工具           | 上位机一键同步到 `ros-x3-plus:~/zpc_ws/src/x3plus_bringup` 并 `colcon build`                 |

## 使用流程

### 0. 上位机同步并构建到真机

```bash
bash src/15_x3plus_bringup/sync_to_robot.sh
```

### 1. 真机端确认无旧进程残留（禁止同时启动原厂 `yahboomcar_bringup_X3_launch.py`）

```bash
ssh ros-x3-plus
ps aux | grep -E 'Mcnamu_driver|ydlidar|slam_toolbox|amcl|ekf_node|base_node_X3' | grep -v grep
```

### 2. 一键组合启动（推荐日常使用）

```bash
# 一键建图（底盘 + 雷达 + slam_toolbox + safety_watchdog）
ros2 launch x3plus_bringup all_in_one.launch.py mode:=slam

# 一键导航（底盘 + 雷达 + Nav2 + safety_watchdog，可附带 record_perf:=true 录制 CPU/功耗日志）
ros2 launch x3plus_bringup all_in_one.launch.py mode:=nav2 map:=$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml

# 仅底盘 + 雷达 + 看门狗（可附加 use_watchdog:=false / use_joy:=true / enable_buzzer:=false / record_perf:=true）
ros2 launch x3plus_bringup all_in_one.launch.py mode:=base
```

> - 传 `record_perf:=true` 时，复用 `perf.launch.py` 自动调用 `tegrastats` 每秒录制 CPU/内存/温度/功耗至 `~/zpc_ws/logs/perf/tegrastats_<mode>_<时间戳>.log`，`Ctrl+C` 随 launch 自动优雅退出；分终端单启模块时也可另开终端独立运行 `ros2 launch x3plus_bringup perf.launch.py tag:=nav2`。
> - 键盘遥控需独占终端 tty，另开一个终端运行 `ros2 run yahboomcar_ctrl yahboom_keyboard` 即可。

### 2B. 分层按需启动（单模块排障/独立重启）

#### ① 底盘层（真机终端 1，必启）

```bash
ros2 launch x3plus_bringup bringup.launch.py
# 可选参数：use_ekf:=true（修正版 EKF）、enable_arm:=false（隐藏前置机械臂）
```

#### ② 雷达层（真机终端 2，建图/导航必启）

```bash
ros2 launch x3plus_bringup lidar.launch.py
```

#### ③ 业务层（真机终端 3，**建图与导航二选一，禁止同时运行**）

```bash
# 模式 A：建图
ros2 launch x3plus_bringup slam.launch.py

# 模式 B：导航（先确保 slam.launch.py 已关闭）
ros2 launch x3plus_bringup nav2.launch.py
# 指定其他地图：
ros2 launch x3plus_bringup nav2.launch.py map:=$HOME/zpc_ws/maps/use_map/<your_map>.yaml
```

#### ④ 操作层（真机终端 4，按需启动）

```bash
# 手柄遥控（可选）
ros2 launch x3plus_bringup joy.launch.py

# 键盘遥控（需独占终端读取按键）
ros2 run yahboomcar_ctrl yahboom_keyboard
```

> 建图遥控建议：先按 **`c`** 将角速度降到 `~0.3 rad/s`，线速度保持 `0.15~0.20 m/s`；拐角停稳再慢转，闭环回起点静停 3~5 s 等位姿图收敛。

### 3. 保存地图（建图模式下，真机新终端）

```bash
ros2 run nav2_map_server map_saver_cli -f ~/zpc_ws/maps/lab_map/corridor_clean_v1 --ros-args -p save_map_timeout:=10.0
```

### 4. 快速验收命令

```bash
# 验证 base_link -> laser 实测偏心 TF（应为 Translation: [0.110, 0.000, 0.062]）
ros2 run tf2_ros tf2_echo base_link laser

# 验证 /scan 频率（~10 Hz）
ros2 topic hz /scan --qos-reliability best_effort

# 导航模式下确认 5 个核心生命周期节点均为 active [3]
for n in /map_server /amcl /bt_navigator /planner_server /controller_server; do
  echo -n "$n -> "; ros2 lifecycle get $n
done

# 导航软件急停（取消当前目标）
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```
