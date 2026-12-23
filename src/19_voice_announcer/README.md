# voice_announcer — ROSMASTER X3 PLUS 离线语音播报与安全门控节点

离线语音模块（V0.0.2 @ 115200 8N1，5 字节帧 `AA 55 <flag> <ID> FB`）独立 ROS 2 Humble 节点包：
- **TX 主动播报**：订阅 `/voice/speak`，严格按实测词条白名单（72 条 `0x00` + 28 条 `0xFF`）映射为串口帧，带状态边沿去重与最小发送冷却排队；
- **RX 监听与安全白名单**：解析唤醒（`0x03 0x00`）、休眠（`0x02 0x6F`）及双向指令帧（`0x00`），仅在 `/safety/state == "NORMAL"`（`RELIABLE / TRANSIENT_LOCAL`）且 `/patrol/status` 非 `FAULT_LOCKED` 时向 `/voice/event` 放行指令；
- **严格退出静默**：`SIGINT` / `SIGTERM` 退出时仅停定时器并关闭串口句柄，绝不发送任何 TX 字节。

- 本机仓库路径：`src/19_voice_announcer`
- 真机工作空间路径：`~/zpc_ws/src/voice_announcer`

---

## 1. 硬件串口固定（`/dev/myvoice` udev 规则）

真机 USB 串口硬件标识实测如下（与雷达、底盘完全独立）：

| 设备符号链接 | 物理节点 | USB VID:PID | 设备说明 |
| :--- | :--- | :--- | :--- |
| `/dev/rplidar` | `/dev/ttyUSB0` | `10c4:ea60` | YDLIDAR TG30 (4ROS) |
| `/dev/myserial` | `/dev/ttyUSB1` | `1a86:7523` | STM32 底盘控制板 |
| **`/dev/myvoice`** | `/dev/ttyUSB2` | **`1a86:7522`** | **离线语音板（V0.0.2 @ 115200）** |

真机一次性固定 `/dev/myvoice` 命令（已写入真机 `/etc/udev/rules.d/99-myvoice.rules`）：

```bash
echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7522", MODE:="0666", SYMLINK+="myvoice"' \
  | sudo tee /etc/udev/rules.d/99-myvoice.rules >/dev/null
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --action=change
ls -l /dev/myvoice /dev/myserial /dev/rplidar
```

> 使用前确认语音板拨动开关处于 **2 档（有声 / 串口通信侧）**。

---

## 2. 同步、构建与测试

### 2.1 在真机构建与运行 `pytest`

```bash
# Ubuntu / Git Bash 同步并编译（Windows 可用 scp 同步后在真机 colcon build）
bash src/19_voice_announcer/sync_to_robot.sh

# 真机运行单元测试（9 项，覆盖协议编解码、边沿去重、5 态安全拦截、自激静默窗与退出零发送）
ssh ros-x3-plus "bash -lc 'source /opt/ros/humble/setup.bash && source ~/zpc_ws/install/setup.bash && python3 -m pytest ~/zpc_ws/src/voice_announcer/test -v'"
```

### 2.2 启动与常用 CLI 验证

```bash
# 启动语音节点（默认 port:=/dev/myvoice）
ros2 launch voice_announcer voice_announcer.launch.py port:=/dev/myvoice

# 核对 /safety/state 持久订阅 QoS（应为 RELIABLE + TRANSIENT_LOCAL）
ros2 topic info -v /safety/state

# 触发单条播报
ros2 topic pub --once /voice/speak std_msgs/msg/String "{data: 'startup_ready'}"
ros2 topic pub --once /voice/speak std_msgs/msg/String "{data: 'go_home'}"

# 监听解析事件（wakeup / sleep / 放行后的 cmd:*）
ros2 topic echo /voice/event
```

---

## 3. ROS 2 接口与语义键

| 方向 | Topic | 类型 | QoS | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| 订阅 | `/voice/speak` | `std_msgs/msg/String` | `RELIABLE / VOLATILE` | TX 唯一业务入口，支持语义键与白名单校验后的 `raw:<flag_hex>:<id_hex>` |
| 订阅 | `/safety/state` | `std_msgs/msg/String` | `RELIABLE / TRANSIENT_LOCAL` | RX 安全白名单真源；初始态默认为 `WAITING_STARTUP`（绝不默认放行） |
| 订阅 | `/patrol/status` | `std_msgs/msg/String` | `RELIABLE / VOLATILE` | 仅只读解析 `state=FAULT_LOCKED` 用于拦截 RX 控车，不触发 TX 播报 |
| 发布 | `/voice/event` | `std_msgs/msg/String` | `RELIABLE / VOLATILE` | 输出 `wakeup`、`sleep` 及白名单放行后的 `cmd:*` 事件 |

常用语义键：
- `startup_ready` (`AA 55 FF 58 FB`, 初始化完成)
- `go_p1` (`AA 55 00 13 FB`)、`go_p2` (`AA 55 00 14 FB`)、`go_p3` (`AA 55 00 15 FB`)、`go_p4` (`AA 55 00 20 FB`)、`go_home` (`AA 55 00 21 FB`, 回到原点)
- `alarm` (`AA 55 00 26 FB`, 已开启报警)
- `completed` (`AA 55 00 38 FB`, 已结束)
- `light_off` (`AA 55 00 0A FB`, 已关灯)
- `stop` (`AA 55 00 01 FB`, 已停止)
- 预留 Week 3 视觉播报键：`color_red`/`blue`/`green`/`yellow`、`detected_*`、`trash_*`（均属 `0xFF` 已验证词条）。

---

## 4. 关键参数说明（`config/voice_announcer.yaml`）

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `port` | `/dev/myvoice` | 串口设备路径（串口不可用时降级告警运行，不拖垮 launch） |
| `baudrate` | `115200` | 波特率 |
| `tx_cooldown_sec` | `1.2` | 连续不同 TX 帧的最小间隔（秒），超频触发时排队依次下发 |
| `rx_mute_after_tx_sec` | `0.0` | TX 发送后忽略 RX 的静默窗（秒）；真机满音量实测无自激暂保持 `0.0`，若复现可设 `1.5~2.5` |
| `edge_dedup` | `true` | 连续相同语义键去重，防止告警刷屏 |
| `enable_voice_control` | `true` | 是否在安全白名单放行时输出 `cmd:*` 事件 |
