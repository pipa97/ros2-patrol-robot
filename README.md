# ROS 2 Autonomous Patrol Robot (`ROSMASTER X3 PLUS`)

[![CI](https://github.com/pipa97/ros2-patrol-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/pipa97/ros2-patrol-robot/actions/workflows/ci.yml)
[![Demo Video](https://img.shields.io/badge/Bilibili-Demo%20Video-FB7299?logo=bilibili&logoColor=white)](https://www.bilibili.com/video/BV1VHUUzAEtZ/)

基于 **ROS 2 Humble** 与 **Jetson Orin Nano 8GB** 的真机自主巡检机器人系统，涵盖 **分层启动与修正版 EKF 建图/导航**、**C++17 `rclcpp_lifecycle` 多点巡检状态机**、**传感器安全看门狗与断点续巡**、**离线语音双向交互**、**纯 TensorRT 10.7 FP16 端侧视觉推理** 以及 **`gtest` / `pytest` / `rosbag2` 自动化评测体系**。

> **演示视频（Bilibili）**：[https://www.bilibili.com/video/BV1VHUUzAEtZ/](https://www.bilibili.com/video/BV1VHUUzAEtZ/)
>
> **技术栈**：ROS 2 Humble · C++17 (`rclcpp_lifecycle`, `rclcpp_action`, `gtest`) · Python 3 (`pytest`) · Nav2 (`OmniMotionModel`) · `slam_toolbox` · `robot_localization` (EKF) · TensorRT 10.7 / CUDA 12.6 · Docker

---

## 核心亮点

- **零入侵真机分层架构（`14` / `15`）**：不改原厂工作空间，独立定制实测 URDF（单一 TF 源 `base_link -> laser`）、`±90°` 有效视场雷达掩码、移除盲倒车的 Nav2 行为树，以及默认启用的修正版差速 IMU EKF。
- **工业级 C++17 核心与安全闭环（`16` / `17`）**：
  - `safety_watchdog` 监控 `/scan`、`/odom` 与 REP-105 TF，断流即以 `20 Hz` 零速 `/cmd_vel` 急停并校验恢复后位姿漂移，超限单向锁存 `DRIFT_HOLD`。
  - `patrol_scheduler` 将纯 C++17 状态机（`patrol_core`）与 `LifecycleNode` 解耦，覆盖堵死跳过、5 s 物理卡滞/悬空打滑保护、连续掉线熔断、断点续巡与 P1~P6 声光优先级裁决。
- **端侧纯 TensorRT 视觉推理（`22`）**：脱离 `torch` / `ultralytics`，使用 `tensorrt` + `ctypes` 调用 `libcudart.so.12` + `numpy/cv2` 薄壳运行 FP16 `.engine`，按需服务触发，巡航待机 GPU 占用近 `0%`。
- **离线语音与声光联动（`18` / `19`）**：解耦 V0.0.2 串口协议帧（`AA 55 <flag> <id> FB`），实现状态主动播报、边沿去重冷却，以及仅在 `/safety/state == NORMAL` 且非锁死态放行 RX 语音控车的安全门控。
- **TDD + `rosbag2` 量化评测（`eval/`）**：累计 **37 个 C++ `gtest` + 63 个 Python `pytest`** 用例，配合轻量白名单 `rosbag2` 离线统计到点误差、耗时、急停挂起时长与硬件回归验收。

---

## 系统架构

```mermaid
flowchart TD
    subgraph APP["业务调度、感知与评测层 (C++17 / Python)"]
        PATROL["patrol_scheduler\n(C++ LifecycleNode + patrol_core)"]
        WATCHDOG["safety_watchdog\n(/scan /odom TF 监控 + 20 Hz 急停)"]
        VISION["vision_trt_pilot (默认) / color_detector (HSV 回退)\n(按需触发 /vision/detect_color)"]
        VOICE["voice_announcer\n(UART 协议编解码 + 安全门控)"]
        EVAL["eval/ 自动化验收\n(rosbag2 离线指标 + pytest)"]
    end

    subgraph NAV["建图与导航层 (ROS 2 Humble)"]
        SLAM["slam_toolbox\n(在线异步建图)"]
        NAV2["Nav2\n(AMCL Omni + No-BackUp BT)"]
    end

    subgraph BASE["驱动与状态估计层 (REP-105)"]
        EKF["ekf_filter_node\n(轮式里程计 + IMU -> /odom & TF)"]
        LIDAR["ydlidar_ros2_driver\n(±90° 有效视场, respawn=True)"]
        RSP["robot_state_publisher\n(x3plus_description 实测 URDF)"]
        HW["ROSMASTER X3 PLUS\n(STM32 + TG30 雷达 + Astra 相机 + 语音板)"]
    end

    PATROL -->|NavigateToPose| NAV2
    PATROL -->|/vision/detect_color| VISION
    PATROL -->|/voice/speak| VOICE
    PATROL -->|/RGBColor /Buzzer| HW
    VOICE -->|/voice/event 安全放行| PATROL
    WATCHDOG -->|/safety/estop & /safety/state| PATROL
    WATCHDOG -->|/safety/state TRANSIENT_LOCAL| VOICE
    WATCHDOG -->|20 Hz 零速 /cmd_vel| HW
    NAV2 -->|/cmd_vel| HW
    SLAM -.->|建图/导航互斥| NAV2
    LIDAR -->|/scan BEST_EFFORT| SLAM
    LIDAR -->|/scan BEST_EFFORT| NAV2
    LIDAR -->|/scan| WATCHDOG
    EKF -->|/odom & odom->base_footprint| SLAM
    EKF -->|/odom & odom->base_footprint| NAV2
    EKF -->|/odom| WATCHDOG
    RSP -->|/tf_static| NAV2
    HW --> LIDAR
    HW --> EKF
    EVAL -.->|离线只读评估| NAV2
```

---

## 实测对比与 Benchmark

### 1. SLAM 建图 A/B 对比（纯轮式 vs 修正版 IMU EKF）

![纯轮式 vs 修正版 EKF 建图 2x2 对比](docs/建图/combined_2x2.png)

> 定位并修复原地掉头 `180°` 时 EKF/IMU 航向翻折导致的直走廊 V 字重影（详见 [04_真机踩坑排障日志.md](docs/04_真机踩坑排障日志.md) Bug #5 / Bug #13），当前 `x3plus_bringup` 默认启用修正版差速 IMU EKF（可传 `use_ekf:=false` 做 A/B 对照）。

### 2. 边缘视觉 6 方案 Benchmark（Jetson Orin Nano 8GB）

> 测试条件：同一台 Jetson Orin Nano 8GB、同一套 16 类权重（`best1.*`）、同一批 40 张预读内存图像（排除磁盘 I/O）、独立 Python 子进程隔离（`imgsz=640, conf=0.45, iou=0.50, agnostic_nms=True`，5 帧预热后测 40 帧）。`VmHWM` 为进程常驻内存峰值，`sys_delta` 为 `MemTotal - MemAvailable` 前后增量。

| 模型格式 | 推理外壳（运行时） | 体积 / 文件头 | 含 `torch` / `ultralytics` | 启动耗时 (`import` + 加载预热) | 峰值 `VmHWM` / `sys_delta` | 端到端 Mean / P95 | 分段 Mean (`pre / infer / post`) | 首图对齐 |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`trtexec` FP16 `.engine`** | **纯 Python 薄壳**（`tensorrt` + `ctypes libcudart.so.12` + `numpy/cv2`） | `7.83 MB` / `ftrt` 原生 plan | **否 / 否** | **`0.33 s`**（`9.5 + 320.8 ms`） | **`555.2 / +210.2 MB`** | **`19.82 / 21.24 ms`** | `3.81 / 14.01 / 1.98 ms` | `Cigarette_butts 0.9800` |
| **ONNX `.onnx`** | **裸 ONNX Runtime**（`CUDAExecutionProvider` + `numpy/cv2`） | `10.10 MB` | **否 / 否** | `1.15 s`（`30.4 + 1116.5 ms`） | `796.0 / +421.0 MB` | `33.41 / 45.12 ms` | `3.93 / 27.92 / 1.56 ms` | `Cigarette_butts 0.9803` |
| **Ultralytics `.engine`** | **Ultralytics**（含 `torch`） | `12.02 MB` / JSON 头 (`header_len=759`) | 是 / 是 | 热 `6.34 s` / 冷 `17.42 s` | `999.3 / +528.6 MB` | `31.83 / 32.33 ms` | `3.98 / 21.34 / 5.57 ms` | `Cigarette_butts 0.9802` |
| **PyTorch `.pt`（GPU）** | **Ultralytics**（含 `torch`） | `5.24 MB` | 是 / 是 | `9.94 s`（`4.47 + 5.47 s`） | `1156.1 / +730.0 MB` | `32.44 / 40.98 ms` | `2.62 / 26.02 / 3.18 ms` | `Cigarette_butts 0.9803` |
| **ONNX `.onnx`** | **Ultralytics**（含 `torch` + ORT） | `10.10 MB` | 是 / 是 | `9.26 s`（`4.44 + 4.82 s`） | `1344.2 / +948.3 MB` | `33.57 / 48.59 ms` | `2.49 / 26.47 / 3.94 ms` | `Cigarette_butts 0.9803` |
| **旧版 TensorRT `.engine`** | **PyCUDA + 自定义插件**（`yolov5_trt.py`） | `ptrt` 旧 plan | 需 `pycuda` | — | — | **不可运行**：缺 `pycuda` 模块 | — | — |

**关键量化收益**（`trtexec FP16 + 薄壳` 对比其他方案）：
- 相对 `ONNX + 裸 ORT`：推理核快 **`2.0×`**、端到端 P95 快 **`2.12×`**、`VmHWM` 省 **`241 MB`**、启动快 **`3.5×`**；
- 相对 `Ultralytics .engine`：端到端快 **`1.61×`**、热启动快 **`~19×`**、`VmHWM` 省 **`44%`（`444 MB`）**、文件小 **`35%`**，首图置信度差 `≤ 0.0003`；
- 相对 `ONNX + Ultralytics`：`VmHWM` 省 **`789 MB`**。

### 3. 全栈并发巡检实测（`patrol_all_in_one` · 90 次连续推理）

| 视觉服务指标 (`n=90`) | Mean | P95 | Max | 备注 |
| :--- | :---: | :---: | :---: | :--- |
| `pre_ms`（CPU 前处理） | `10.65 ms` | `14.22 ms` | `15.04 ms` | 抖动主要来自 Nav2/AMCL 并发抢 CPU |
| `infer_ms`（TRT FP16 推理） | `15.47 ms` | `17.00 ms` | `18.12 ms` | 仅比空载多 `~0.5 ms` |
| `post_ms`（解码 + NMS） | `0.98 ms` | `1.67 ms` | `4.04 ms` | — |
| `total_ms`（节点内单帧） | `27.11 ms` | `30.73 ms` | `33.05 ms` | — |
| `rss_mb`（节点常驻内存） | `566.5 MB` | `577.4 MB` | `580.2 MB` | 首尾 `563.2 → 566.0 MB`，无内存泄漏 |

| 整机水位（`tegrastats`） | 无 TRT 巡检基线 (`211 s`) | 接入纯 TRT + 90 次识别 (`124 s`) | 增量 |
| :--- | :---: | :---: | :---: |
| RAM 均值 / 峰值 | `1929.3 / 1954 MB` | `2499.4 / 2544 MB`（`33.4%`） | `+570 MB`（仍余 `> 5.0 GB`） |
| CPU 均值 | `25.3%` | `30.3%`（P95 `42.4%`） | `+5.0%` |
| GPU（`GR3D_FREQ`） | `0.0%` | `122/124 s` 为 `0%`（均值 `0.4%`，峰值 `53%`） | 按需触发 |
| 整板功耗 `VDD_IN` | `7.46 / 9.60 W` | `7.67 / 9.89 W` | `+0.21 W` |
| 最高温度 | — | CPU `48.6°C` / GPU `48.3°C` / `tj 50.6°C` | 无热降频 |

---

## 真机踩坑与工程排障亮点

完整记录见 [docs/04_真机踩坑排障日志.md](docs/04_真机踩坑排障日志.md)（共沉淀 14 个真实排障案例），代表性问题：

- **Bug #6 / #8**：`launch_ros` 高负载下 `EmitEvent(ChangeState)` 竞态丢包，以及 `rclcpp_action::Client` 在 `goal_response_callback` 内同步重发导致的死锁。
- **Bug #9**：车体悬空或高处顶死打滑时轮子空转欺骗 `/odom` 与 AMCL——补齐 IMU/TF 位姿滞止与俯仰倾角多层保护，避免“假装到点”。
- **Bug #11 / #12**：雷达仅扫前方 `±90°`，Nav2 默认 `<BackUp>` 盲倒撞桌导致定位错位——定制 `navigate_to_pose_no_backup.xml` 并与 `velocity_smoother.min_velocity[0] = 0.0` 双保险。
- **Bug #13**：EKF/IMU 原地掉头 `180°` 航向翻折导致直走廊劈出 V 字双走廊——已完成 A/B 建图闭环验收。
- **Bug #14**：二级 USB Hub 抖动触发 `uvcdynctrl` 死循环狂写 `53 GB` 日志撑爆真机硬盘。

---

## 自动化测试矩阵

| 模块 / 目录 | 框架 | 用例数 | 覆盖重点 |
| :--- | :---: | :---: | :--- |
| `src/16_safety_watchdog/test` | `gtest` | 8 | 启动宽限、`/scan` 与 `/odom`/TF 超时、`±π` 角度回绕、漂移锁死 `DRIFT_HOLD` 单向锁存与复位 |
| `src/17_patrol_scheduler/test` | `gtest` | 29 | 状态机、堵死重试跳过、悬空打滑/IMU 死区免疫、连续掉线熔断、P1~P6 声光仲裁、语音与颜色联动 |
| `src/19_voice_announcer/test` | `pytest` | 10 | 5 字节串口帧编解码、边沿去重、5 态安全拦截、自激静默窗与退出零发送 |
| `src/21_color_detector/test` | `pytest` | 13 | HSV 颜色核心判定与节点服务契约测试 |
| `src/22_vision_trt_pilot/test` | `pytest` | 12 | Letterbox、解码/NMS、多帧多数投票与 `patrol_core` 首词协议兼容 |
| `eval/` | `pytest` | 28 | `rosbag2` 离线量化指标（10）+ 巡检验收（6）+ 语音/灯光/颜色硬件回归（12） |

**合计**：**100** 个自动化测试用例（**37 C++ `gtest` + 63 Python `pytest`**）。

---

## 目录结构

```text
.
├── src/
│   ├── 14_x3plus_description/   # 实测 X3 PLUS URDF/Xacro 与 3D 网格（15 号包运行时依赖）
│   ├── 15_x3plus_bringup/       # 分层启动包（底盘 / 雷达 / 建图 / Nav2 / 性能录制）
│   ├── 16_safety_watchdog/      # C++17 传感器与 TF 安全看门狗（含 gtest）
│   ├── 17_patrol_scheduler/     # C++17 Lifecycle 多点巡检调度节点（含 gtest）
│   ├── 18_status_indicator/     # P1~P6 全车声光状态指示规范文档（COLCON_IGNORE）
│   ├── 19_voice_announcer/      # 离线语音串口桥接与安全门控节点（含 pytest）
│   ├── 21_color_detector/       # HSV 颜色识别服务节点（回退后端，含 pytest）
│   └── 22_vision_trt_pilot/     # 纯 TensorRT 10.7 FP16 推理节点与离线对齐工具（含 pytest）
├── eval/                        # 轻量白名单 rosbag2 录包、离线量化评测与验收 pytest
├── docker/                      # ROS 2 Humble & Gazebo GPU 硬件加速仿真容器
├── config/                      # Foxglove / RViz2 可视化布局配置
├── maps/use_map/                # 导航默认测试地图（lab_v4_clean / test_arena_v3）
└── docs/
    ├── 01_需求与架构.md
    ├── 04_真机踩坑排障日志.md
    └── 建图/combined_2x2.png
```

---

## 快速开始

### 1. 构建与运行单元测试（ROS 2 Humble）

```bash
colcon build --symlink-install
colcon test --packages-select safety_watchdog patrol_scheduler --event-handlers console_direct+
colcon test-result --verbose

python3 -m pytest src/19_voice_announcer/test -v
python3 -m pytest src/21_color_detector/test -v
python3 -m pytest src/22_vision_trt_pilot/test -v
python3 -m pytest eval/test_bag_metrics.py -v
```

### 2. 真机一键启动巡检全栈

```bash
# 默认：修正版 EKF + 纯 TensorRT 视觉后端 + 安全看门狗 + 多点巡检
ros2 launch patrol_scheduler patrol_all_in_one.launch.py \
  map:=$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml

# 可选回退：切换 HSV 颜色识别后端并开启 tegrastats 性能录制
ros2 launch patrol_scheduler patrol_all_in_one.launch.py \
  vision_backend:=hsv record_perf:=true \
  map:=$HOME/zpc_ws/maps/use_map/lab_v4_clean.yaml
```

### 3. 轻量 `rosbag2` 录包与离线评测

```bash
bash eval/record_patrol_bag.sh real use_ekf:=true
python3 eval/bag_metrics.py <bag_dir> src/17_patrol_scheduler/config/waypoints_lab_v4.yaml
```

> 说明：各包内 `sync_to_robot.sh` 与 `docker/rviz_x3plus.sh` 使用本地 SSH 别名 `ros-x3-plus`（不含任何真实 IP 或密钥）；模型权重（`.pt` / `.onnx` / `.engine`）与 rosbag 数据包均已通过 `.gitignore` 排除。
