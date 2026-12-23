# x3plus_description — ROSMASTER X3 PLUS 实测专属 URDF/Xacro 描述包

基于实际真机测量尺寸构建的模块化 Xacro 描述包，取代原厂失真的 `yahboomcar_X3.urdf`位于[src/yahboomcar_description_ref]，同时服务于 **真机静态 TF（SLAM / Nav2）** 与 **RViz2 / Foxglove 3D 可视化**。

## 1. 核心实测参数速查（详见 `urdf/params.xacro`）

| 项目                           | 实测参数                                                                 | 说明                                                                                                      |
| :----------------------------- | :----------------------------------------------------------------------- | :-------------------------------------------------------------------------------------------------------- |
| 麦轮                           | `Ø75 × 35 mm`（轴距 `220 mm`、轮距 `212 mm`）                    | 复用原厂 4 麦轮 STL 等比缩放并修正轮毂偏心                                                                |
| 三层绿色底板                   | 底层 `210×150×3 mm`；中/顶层 `280×150×3 mm`                      | 上表面离地：`30 / 80 / 140 mm`                                                                          |
| 4ROS 雷达 (`laser`)          | `Ø70 × 35 mm`，`base_link -> laser = (+0.110, 0, +0.0625)`         | 与前轮轴心上下对齐，扫描窗离地 `100 mm`，直接发 `laser` 帧                                            |
| 雷达后方遮挡柱                 | `Ø5 mm` × 2，`x=+0.0905 m, y=±0.0525 m`                           | 理论几何遮挡角 `±107.8°`；**真机实测 `±102°` 仍会擦边拉丝，有效角须压至 `-90° ~ +90°`** |
| 黑色主立柱                     | `20 × 43 × 372 mm`（宽面沿左右 Y）                                   | 距板尾 `100 mm`（`x=-0.035 m`），顶面离地 `512 mm`                                                  |
| 顶置深度相机 (`camera_link`) | 复用 Astra 外模 STL，镜头离地 `500 mm`                                 | 相对立柱前表面探出 `20 mm`，附 REP-103 光学子帧                                                         |
| 7 寸竖直屏                     | `165 × 105 × 12 mm`，后仰 `0°`                                    | 上边缘固定点离地 `350 mm`，贴主立柱背面                                                                 |
| 前置机械臂                     | 底座 `Ø69 mm` + 4 根 `45 mm` 铜柱                                   | 低头折叠收纳姿，不探出车头（可用 `enable_arm:=false` 隐藏）                                             |
| 建议 Nav2 `footprint`        | `[[0.165, 0.140], [0.165, -0.140], [-0.165, -0.140], [-0.165, 0.140]]` | 含 `~1.8 cm` 安全余量                                                                                   |

## 2. 常用命令

### 本机 Docker 仿真容器内构建与 RViz2 预览

```bash
xhost +local:docker
docker compose -f docker/sim/docker-compose.yml up -d
docker exec -it rosmaster-sim bash -lc "
  source /opt/ros/humble/setup.bash &&
  cd /ws && colcon build --symlink-install --packages-select x3plus_description &&
  source /ws/install/setup.bash &&
  ros2 launch x3plus_description display.launch.py
"
```

### 真机 `ros-x3-plus` 构建与无界面 TF 启动（供 SLAM / Nav2 / Foxglove 使用）

```bash
cd ~/zpc_ws
colcon build --symlink-install --packages-select x3plus_description
source ~/zpc_ws/install/setup.bash
ros2 launch x3plus_description display.launch.py use_rviz:=false
```

### 参数微调方法

只需修改 `urdf/params.xacro` 对应变量（所有离地高度均写绝对离地值 `*_z_gnd`，自动换算至 `base_link`），无需重写结构文件；若后续需接入 Gazebo 仿真或升级为 6 自由度可动机械臂，可分别追加 `gazebo.xacro` 或替换 `arm.xacro`。
