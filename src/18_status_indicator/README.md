# 18_status_indicator — ROSMASTER X3 PLUS 全车声光状态指示规范

> **单元性质**：纯规范文档单元（当前**不含代码**，已放置 `COLCON_IGNORE` 不影响 `colcon build`）。
> **架构决策**：**暂不独立开发声光仲裁节点**——巡检集成运行时由 `patrol_scheduler` 单点独占发布 `/RGBColor` 与 `/Buzzer`；待 `[Task-11]` 离线语音上线后，巡检蜂鸣通过参数一键退场，仅保留为应急兜底。
> **同步基准**：对齐 `src/16_safety_watchdog`、`src/17_patrol_scheduler`、已实机验证的底层 `/RGBColor` 驱动扩展，以及 `[Task-11]` 离线语音安全边界。

---

## 1. 全车纯色灯光与蜂鸣器规范总表（P1 → P6）

> **核心原则**：
>
> 1. **静默优先**：正常巡检、到点停顿、完圈停稳及程序退出后，车灯保持**熄灭 `(0, 0, 0)`**；
> 2. **颜色表风险等级，动静表细分类型**：红 = 严重锁死，紫 = 漂移锁死，琥珀黄 = 临时安全挂起/跳过警告，蓝 = 人工暂停，绿 = 启动就绪，冷白 = 语音放行确认；
> 3. **零重合节律**：短音偏正常/可恢复，长音必为锁死态；所有蜂鸣均受 `enable_buzzer` 参数总控。

|    优先级    | 状态 / 触发场景                                      | 触发源 / 判定条件                                              | 车灯（`/RGBColor` RGB & 节律）                                                        | 语义状态（`/patrol/led_color`） | 蜂鸣器（`/Buzzer`，过渡期/兜底）                                               | 机器人动作与解除方式                                                                  |
| :----------: | :--------------------------------------------------- | :------------------------------------------------------------- | :-------------------------------------------------------------------------------------- | :-------------------------------- | :------------------------------------------------------------------------------- | :------------------------------------------------------------------------------------ |
| **P1** | **物理卡死 / 悬空空转打滑锁死**                | `patrol_scheduler` (`FAULT_LOCKED`, `stuck_timeout`)     | **纯红 `(255, 0, 0)` 常亮**                                                     | `fault_stuck_red`               | **单长鸣 `3.0 s`**（哔————）                                         | 立即取消 Goal 停机锁死；排障/放回地面后 `/patrol/resume` 或重新激活解锁灭灯         |
| **P1** | **60 s 内雷达连续掉线 ≥ 3 次熔断**            | `patrol_scheduler` (`FAULT_LOCKED`, `frequent_estop`)    | **纯红 `(255, 0, 0)` 慢闪**（亮 `0.5 s` / 灭 `0.5 s`，1 Hz）                | `fault_estop_red_blink`         | **三长鸣**：`0.80 s` 响 / `0.20 s` 停 × 3（哔—— 哔—— 哔——）     | 立即停机锁死且**禁止自动续巡**；排查供电/USB 后手动 `/patrol/resume` 解锁灭灯 |
| **P2** | **掉线漂移超限锁车**                           | `/safety/state == "DRIFT_HOLD"`（单向锁存）                  | **纯紫 `(160, 0, 255)` 常亮**                                                   | `drift_purple`                  | **短 + 长鸣**：`0.25 s` 响 / `0.15 s` 停 / `1.0 s` 响（哔-哔———） | 拒绝自动续行，绝不自行发车；人工核对定位后调用 `/safety/reset` 解锁                 |
| **P3** | **看门狗触发临时急停**                         | `/safety/state` 为 `FAULT` 或 `RECOVERING`               | **琥珀黄 `(255, 140, 0)` 常亮**                                                 | `safety_yellow`                 | **单短鸣 `0.35 s`**（哔—）                                              | 20 Hz 零速刹停 + 取消在途 Goal + 保留断点；雷达自愈且漂移未超限时自动恢复             |
| **P4** | **人工暂停巡检**                               | `patrol_scheduler` (`PAUSED_BY_USER`, `/patrol/pause`)   | **纯蓝 `(0, 0, 255)` 常亮**                                                     | `pause_blue`                    | **静音**                                                                   | 取消当前 Goal 并保留断点；调用 `/patrol/resume` 后灭灯续巡                          |
| **P5** | **航点完全堵死跳过**（瞬态）                   | `patrol_scheduler`（重试 `max_retries=2` 耗尽）            | **琥珀黄 `(255, 140, 0)` 快闪 `3.0 s`**（亮 `0.25 s` / 灭 `0.25 s` × 6） | `skip_yellow_blink`             | **二中鸣**：`0.50 s` 响 / `0.20 s` 停 × 2（哔— 哔—）                | 跳过当前堵死航点继续前往下一点；3 s 结束后自动灭灯                                    |
| **P5** | **启动完成就绪**（一次性瞬态）                 | `patrol_scheduler`（Nav2 `/navigate_to_pose` 就绪）        | **纯绿 `(0, 255, 0)` 双闪**（亮 `0.25 s` / 灭 `0.20 s` × 2）               | `ready_green`                   | **二短鸣**：`0.25 s` 响 / `0.20 s` 停 × 2（哔-哔）                    | 提示整套导航栈与巡检节点就绪；闪完即灭                                                |
| **P5** | **看门狗自愈解除急停**（事件）                 | `/safety/state` 从异常切回 `NORMAL`                        | 恢复**灭灯 `(0, 0, 0)`**                                                        | `off`                           | **极短鸣 `0.12 s`**（滴）                                                | 延时 `1.0 s` 后自动从原断点续巡                                                     |
| **P5** | **正常到达单个航点**（事件）                   | `patrol_scheduler` (`DWELLING`, `fault=none`)            | 保持**灭灯 `(0, 0, 0)`**                                                        | `off`                           | **三短鸣**：`0.15 s` 响 / `0.15 s` 停 × 3（哔-哔-哔）                 | 原地停顿 `2.0 s` 后自动前往下一航点                                                 |
| **P5** | **语音运动指令放行确认**（`[Task-11]` 预留） | 离线语音节点（仅 `NORMAL` 且未锁死放行时）                   | **冷白 `(200, 200, 200)` 单闪 `0.15 s`**                                      | `voice_ack_white`               | **静音**（纯蜂鸣兜底模式可配 `0.08 s` 极短音）                           | 视觉确认底盘已接受语音指令；P1~P3 锁死/急停态拦截时不触发                             |
| **P6** | **正常巡检 / 完圈停稳 / 收尾退出**             | `NAVIGATING` / `COMPLETED` / `inactive` / `OnShutdown` | 强制**灭灯 `(0, 0, 0)`**                                                        | `off`                           | 强制**静音（`false`）**                                                  | 正常作业零光污染；退出时发零速 `/cmd_vel` 并通过 `OnShutdown` 直连 STM32 关停     |

> **WS2812 实体灯珠调色说明**：ROSMASTER X3 PLUS 贴片灯珠绿色通道亮度偏高，黄灯采用琥珀黄 `(255, 140, 0)` 而非 `(255, 255, 0)` 以防肉眼发绿；紫灯采用 `(160, 0, 255)` 确保与纯蓝 `(0, 0, 255)` 明显区分。

---

## 2. 声光辨识速记（看灯 + 听声一眼区分）

### 2.1 看车灯（`/RGBColor` 纯色与节律）

- **灭灯**：正常巡检 / 到点停顿 / 完圈待命 / 已停用；
- **纯绿双闪**：整车启动完成就绪；
- **冷白单闪**：语音控制指令已通过安全校验并放行（预留）；
- **纯蓝常亮**：人工暂停（无故障，等 `/patrol/resume`）；
- **琥珀黄快闪 3 秒**：航点堵死已跳过（车继续跑）；
- **琥珀黄常亮**：看门狗临时急停挂起（雷达恢复后会自动续巡）；
- **纯紫常亮**：掉线漂移超限锁死（**绝不会自己发车**，需重定位 + `/safety/reset`）；
- **纯红常亮**：严重故障锁死 — **物理卡住或悬空空转打滑**；
- **纯红慢闪（1 Hz）**：严重故障锁死 — **60 s 内雷达连续掉线 ≥ 3 次熔断**。

### 2.2 听声音（`/Buzzer` 节律，过渡期 / 语音离线兜底）

- **极短 1 声（`0.12 s`）**：看门狗急停自愈，准备续巡；
- **短鸣 1 声（`0.35 s`）**：看门狗触发临时急停；
- **短鸣 2 声（`0.25 s × 2`）**：整车启动完成就绪；
- **短鸣 3 声（`0.15 s × 3`）**：正常到达一个航点；
- **中鸣 2 声（`0.50 s × 2`）**：航点堵死已跳过；
- **短 + 长鸣（`0.25 s + 1.0 s`）**：漂移超限锁死（须人工复位）；
- **单长鸣 3 秒（`3.0 s`）**：物理卡死 / 空转打滑锁死；
- **三长鸣（`0.80 s × 3`）**：雷达连续掉线熔断锁死。

---

## 3. 硬件接口、单点接管架构与已知边界

### 3.1 ROS 2 话题与关键参数契约

| 接口                  | 类型                      | QoS                                      | 写入者 / 归属                                  | 说明                                                                                              |
| :-------------------- | :------------------------ | :--------------------------------------- | :--------------------------------------------- | :------------------------------------------------------------------------------------------------ |
| `/RGBColor`         | 扩展纯色消息（见第 5 节） | `RELIABLE / VOLATILE`                  | `patrol_scheduler`（唯一发布者）             | 驱动底层 `set_colorful_lamps(0xff, R, G, B)`；切纯色前须先停原厂内置特效                        |
| `/RGBLight`         | `std_msgs/msg/Int32`    | `RELIABLE / VOLATILE`                  | `patrol_scheduler`（仅初始化清 `0`）       | 原厂内置特效 `0..6`；激活时下发 `0` 清除残留特效，避免覆盖纯色                                |
| `/Buzzer`           | `std_msgs/msg/Bool`     | `RELIABLE / VOLATILE`                  | 巡检集成时仅 `patrol_scheduler` 发布         | `true` 鸣响、`false` 静音；受各节点 `enable_buzzer` 参数控制                                |
| `/patrol/led_color` | `std_msgs/msg/String`   | `RELIABLE / VOLATILE`                  | `patrol_scheduler`（`LifecyclePublisher`） | 语义状态字符串，用于 `rosbag2` 评估统计各类告警时长                                             |
| `/safety/state`     | `std_msgs/msg/String`   | **`RELIABLE / TRANSIENT_LOCAL`** | `safety_watchdog`                            | 输出 `WAITING_STARTUP` / `NORMAL` / `FAULT` / `RECOVERING` / `DRIFT_HOLD`               |
| `enable_buzzer`     | ROS Parameter (`bool`)  | —                                       | `safety_watchdog`、`patrol_scheduler`      | 巡检集成 launch 中 `safety_watchdog` 置 `false`；语音上线后 `patrol_scheduler` 置 `false` |

### 3.2 单点接管实现规则（`patrol_scheduler` & `safety_watchdog`）

1. **P1 首次锁存（First-Latch）与严格抢占**
   - 每次刷新严格按 `P1 → P2 → P3 → P4 → P5 → P6` 裁决，高优先级无条件压制低优先级。
   - 同属 P1 的 `stuck_timeout` 与 `frequent_estop` 采用**首次锁存**：进入 `FAULT_LOCKED` 后锁定首个故障根因，人工解锁前不被次生故障改写灯效。
   - **P5 瞬态事件绝不覆盖 P1~P4 常驻告警灯**；蜂鸣序列支持高优先级到来时立刻清空当前低优先级残余脉宽并切入新序列。
2. **统一 20 Hz 定时器 + 变化才发布（Diff Publish）**
   - 业务回调仅更新状态字段或写入带过期时间的瞬态槽位，禁止在多处回调中直接调用 `publish`。
   - 由单个 **20 Hz（50 ms）** 定时器统一计算当前帧的目标 `(R, G, B)` 与 `buzzer_on`；仅当值相对上一帧发生变化时才发布，避免占用 STM32 串口与 20 Hz `/cmd_vel` 带宽。
   - 在 `configure / activate / deactivate / shutdown` 生命周期切换及析构时，**无视缓存强制下发 `(0, 0, 0)` 与 `false`**，清除 STM32 断帧记忆。
3. **`safety_watchdog` 前置配合要求**
   - `WatchdogCore::kDriftHold` 必须为**单向锁存态**：进入后即使传感器再次抖动也不得退回 `kFault`，只能经由 `/safety/reset`（`manualReset()`）解除，防止紫/黄灯来回跳变及绕过人工复位的安全漏洞。
   - `/safety/state` 必须使用 **`TRANSIENT_LOCAL`** 持久化最后状态，确保后启动的 `patrol_scheduler` 或语音节点立即获取真实安全状态。
4. **已知成立边界（无独立仲裁节点的权衡）**
   - 灯光与蜂鸣由 `patrol_scheduler` 单点托管。若 `patrol_scheduler` 未激活或异常崩溃，`safety_watchdog` 仍会以 20 Hz 零速 `/cmd_vel` 保障底盘物理刹停，但此时告警灯不会自动点亮。

### 3.3 原厂 `/RGBLight` 特效码兼容表与历史实测记录

原厂 `Mcnamu_driver_X3.py` 的 `/RGBLight` 回调绑定 `self.car.set_colorful_effect(msg.data, 6, parm=1)`，项目已升级至 `/RGBColor` 纯色控制，原厂特效保留作底层兼容参考：

| `/RGBLight` 值 | STM32 特效（实测修正）             | 兼容说明                                                        |
| :--------------: | :--------------------------------- | :-------------------------------------------------------------- |
|      `0`      | 关灯（OFF）                        | **启用 `/RGBColor` 纯色前须确保为 `0`，防止特效覆写** |
|      `1`      | 流水灯                             | 兼容保留                                                        |
|      `2`      | 跑马灯                             | 兼容保留（旧版 `red_stuck`）                                  |
|      `3`      | 呼吸灯                             | 兼容保留（旧版 `yellow_warn`）                                |
|      `4`      | 渐变灯                             | 兼容保留（旧版启动双闪）                                        |
|      `5`      | **星光慢闪**（原厂标称星光） | 2026-12-16 实测确认速度不可调，观感为慢闪                       |
|      `6`      | 电量灯                             | 未人工确认，预留后续低电量/语音「显示电量」                     |

> **STM32 断帧记忆兜底**：底盘 MCU 断帧后保持最后一次灯效与蜂鸣状态，且 `Mcnamu_driver_X3` 在 `SIGINT` 时不自动清灯。因此 `patrol_scheduler` 各生命周期退出路径及 `patrol_all_in_one.launch.py` 的 `OnShutdown` 必须直连 `Rosmaster_Lib` 强制执行刹停、灭灯、静音。

**原厂 `/RGBLight` 与 `/Buzzer` 实测基线（2026-12-16，`eval/test_light_hardware.py`）**：

- 自动模式 4 个用例全部 PASSED（驱动在线、特效 1~6 + 关灯、重复关灯、蜂鸣短鸣）。
- 人工确认模式（`LIGHT_CONFIRM=1`）：特效 1~4 与描述一致；特效 5 单独发送 `/RGBLight=5` 复测有效，但闪烁偏慢（已修正定名为「星光慢闪」）；特效 6 待测。

---

## 4. `[Task-11]` 离线语音联动与蜂鸣器退场规范

### 4.1 蜂鸣器平滑退场策略

- **阶段 1（当前：纯色灯控先行）**：`patrol_all_in_one.launch.py` 中配置 `safety_watchdog.enable_buzzer = false`、`patrol_scheduler.enable_buzzer = true`，由 `patrol_scheduler` 统一输出纯色灯光与无重合蜂鸣。
- **阶段 2（`[Task-11]` 语音节点联调通过后）**：将 `patrol_scheduler.enable_buzzer` 切换为 **`false`**，巡检全程静默走语音播报，彻底消除蜂鸣噪音与多节点声学竞争。
- **应急回退**：保留代码中的蜂鸣实现不删除，当语音模块串口离线或未接入时，可在启动参数中临时将 `enable_buzzer` 切回 `true` 兜底。

### 4.2 离线语音安全红线与硬件行为约定

1. **安全白名单红线（严禁仅判 `!estop_active`）**
   - 语音节点必须订阅 `/safety/state`（`TRANSIENT_LOCAL`）与巡检锁死状态。
   - **仅当 `/safety/state == "NORMAL"` 且巡检未处于 `FAULT_LOCKED` 时**，才允许放行发车、切点、恢复等运动类语音指令。
   - `WAITING_STARTUP`、`FAULT`、`RECOVERING`、`DRIFT_HOLD`、`FAULT_LOCKED` 下收到的一切运动类串口帧一律丢弃，杜绝开机未就绪或误唤醒导致冲车。
2. **「无脑固件」口头回复与视觉准绳约定**
   - 离线语音板仅负责本地关键词识别与固定串口码回传，**无论小车处于何种安全状态，识别到词条均会立即播报固件内置应答语**（无法由底盘事前阻断）。
   - **操作准绳**：语音模块的口头应答仅代表「已听清词条」，**不代表底盘已执行**；现场以 **车灯是否触发 `VOICE_ACK` 冷白单闪 / 状态灯效是否切换** 作为指令生效的唯一依据。
3. **`OnShutdown` / `Ctrl+C` 退出严格静默**
   - 区分**运行中故障解除**与**程序收尾退出**：
     - 运行中排障解锁灭灯：可按需触发 `ID=10` 语音播报；
     - **`Ctrl+C` / `deactivate` / `OnShutdown` 退出流程**：仅执行电机刹停、灭灯 `(0, 0, 0)`、静音 `false`，**严禁向语音串口发送任何播报帧**，避免串口抢退报错、截断半句或阻塞停机。
4. **声学防自激（待真机验证项）**
   - 当前暂不预加接收静默窗。待 `[Task-11]` 上真机联调时实测「主机下发 TX 播报帧时，麦克风是否会拾取自身喇叭声导致串口 RX 误回传」；若复现自激，再于语音节点补加 `1.5 ~ 2.5 s` 的 TX 后 RX 静默窗。

### 4.3 语音串口播报帧映射表（V0.0.2 @ 115200）

> 词条基准见 `src/voice_prober/语音模块词条总表.xlsx`。

| 现行声光事件                       | 预留语音播报帧（TX）                       | 播报内容                             | 触发约束                                          |
| :--------------------------------- | :----------------------------------------- | :----------------------------------- | :------------------------------------------------ |
| 启动完成就绪（`STARTUP_READY`）  | `AA 55 FF 58 FB`（`flag=0xFF, ID=88`） | 「初始化完成」                       | 与纯绿双闪同步触发                                |
| 发车前往 1~4 号位 / 原点           | `AA 55 00 13/14/15/20/21 FB`             | 「好的，正在去一~四号位 / 回到原点」 | 仅 `NORMAL` 态有效发车时触发                    |
| 触发严重故障 / 漂移锁死 / 堵死告警 | `AA 55 00 26 FB`（`flag=0x00, ID=38`） | 「好的，已开启报警」                 | 仅状态边沿进入时播报 1 次，不循环刷屏             |
| 全部巡检完成（`COMPLETED`）      | `AA 55 00 38 FB`（`flag=0x00, ID=56`） | 「好的，已结束」                     | 完圈停稳时触发 1 次                               |
| 运行中故障解除灭灯                 | `AA 55 00 0A FB`（`flag=0x00, ID=10`） | 「好的，已关灯」                     | **仅限运行中解锁；`OnShutdown` 禁止触发** |

---

## 5. `/RGBColor` 纯色话题（`status_indicator` 包，2026-12-16）

### 5.1 设计

- **不修改小车任何源码**：`color_driver` 继承原厂 `yahboomcar_driver`（`yahboomcar_bringup.Mcnamu_driver_X3`），仅新增订阅 `/RGBColor`，其余接口（`/RGBLight`、`/Buzzer`、`/cmd_vel`、`/voltage` 等）全部保留。
- **串口独占**：`color_driver` 与原厂 `Mcnamu_driver_X3` **二选一**，不得同时运行（`/dev/myserial` 只能被一个进程打开）。
- **接口**：`/RGBColor`（`std_msgs/msg/ColorRGBA`），`r/g/b` ∈ [0, 1]，`a` 为整体亮度系数；越界截断，NaN 视为 0；调用 `Rosmaster_Lib.set_colorful_lamps(0xff, R, G, B)`，同原厂回调重复发送 3 次。当前仅整条灯带统一颜色，不支持单灯珠。
- **熄灯**：发 `(0,0,0,1)`；或发 `/RGBLight=0`（特效与纯色互相覆盖，后发为准）。

### 5.2 文件

| 路径                                      | 说明                                                              |
| :---------------------------------------- | :---------------------------------------------------------------- |
| `status_indicator/color_utils.py`       | 纯逻辑：`ColorRGBA` → 0..255，宿主机可直接 `pytest`          |
| `status_indicator/color_driver_node.py` | 驱动节点（继承原厂驱动）                                          |
| `launch/color_driver.launch.py`         | 启动，节点名 `driver_node`                                      |
| `test/test_color_utils.py`              | 单元测试（10 项）                                                 |
| `sync_to_robot.sh`                      | 同步到真机 `~/zpc_ws/src/status_indicator/` 并 `colcon build` |
| `eval/test_color_hardware.py`           | 真机硬件自检（`LIGHT_CONFIRM=1` 人工逐色确认）                  |

### 5.3 验收与实测记录

- 宿主机：`python3 -m pytest src/18_status_indicator/test` → **10 passed**。
- 真机编译：`sync_to_robot.sh` → `colcon build` 成功。
- 真机自动测试：`test_color_hardware.py` → **3 passed**（驱动订阅就绪、红/绿/蓝/黄/白/暗红扫描、呼吸特效切纯绿）。
- 人工确认：**实测通过**（颜色符合预期）。
- 使用方式：
  ```bash
  ros2 launch status_indicator color_driver.launch.py     # 先关闭原厂 Mcnamu_driver_X3
  ros2 topic pub --once /RGBColor std_msgs/msg/ColorRGBA "{r: 1.0, g: 1.0, b: 0.0, a: 1.0}"  # 纯黄
  ros2 service call /patrol/resume std_srvs/srv/Trigger {} # 解除锁死
  ```
- 已知注意：驱动退出时 STM32 保持上一次灯效，结束前须先发 `/RGBLight=0` 或黑色再停驱动。
