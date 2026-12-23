"""ROS 2 多点巡检通用自动化验收用例（真机 X3 PLUS & Gazebo 仿真通用）。

常用跑法：
  # 仅跑验收 1（Lifecycle 规范流转）
  python3 -m pytest eval/ -k test_1_lifecycle

  # Gazebo 仿真跑验收 1（加 --use-sim-time）
  python3 -m pytest eval/ -k test_1_lifecycle --use-sim-time

  # 跑暂停/恢复验收
  python3 -m pytest eval/ -k test_2_pause_resume

  # 跑急停断点续巡（真机配合看门狗，或加 --inject-estop 自动注入）
  python3 -m pytest eval/ -k test_3_estop_resume

  # 跑故障 4：60 s 雷达连续掉线 3 次熔断停机（真机 3 次 pkill，或加 --inject-estop 自动注入）
  python3 -m pytest eval/ -k test_4_frequent_estop_lock

  # 跑故障 5：低点雷达盲区 / 高处相机卡住 5 s 兜底停机
  python3 -m pytest eval/ -k test_5_stall_lock

  # 跑故障 6：路径遮挡 / 目标航点完全堵死重试超限跳过
  python3 -m pytest eval/ -k test_6_blocked_skip

以后每新增一个验收项，直接在这里照着写一个 10~20 行的 def test_x_xxx(robot): 即可。
"""


def test_1_lifecycle(robot):
    """验收 1：configure -> activate -> 第 2 点半路 deactivate -> activate 断点续巡 -> shutdown。"""
    # ① 初始态必须为 unconfigured（启动时需传 patrol_autostart:=false exit_on_complete:=false）
    assert robot.lifecycle_state() == "unconfigured"

    # ② configure -> inactive
    robot.configure()

    # ③ activate -> 走完第 1 点，进入第 2 点（wp_2_down）并走到半路
    robot.activate()
    midway = robot.wait_wp_midway()

    # ④ 半路 deactivate -> 立刻刹停、灭灯，且 inactive 期间不续发状态
    robot.deactivate()
    robot.assert_stopped_and_led_off()
    robot.assert_silent()

    # ⑤ 再次 activate -> 首帧必须从原断点继续，不能回第 1 点重来
    robot.activate()
    resumed = robot.next_status()
    assert resumed.wp_index == midway.wp_index
    assert resumed.wp_name == midway.wp_name
    robot.wait_state("NAVIGATING")
    robot.wait(1.0)

    # ⑥ shutdown -> 刹停、灭灯、正常退出/进入 finalized
    robot.shutdown()
    robot.assert_stopped_and_led_off()
    robot.assert_finalized_or_exited()


def test_2_pause_resume(robot):
    """验收 2：/patrol/pause 暂停亮黄灯锁断点 -> /patrol/resume 从原断点恢复。"""
    robot.ensure_active()
    before = robot.wait_navigating()

    robot.pause()
    paused = robot.wait_state("PAUSED_BY_USER")
    assert paused.wp_index == before.wp_index
    assert paused.led == "pause_blue"
    robot.wait(robot.hold_sec)

    robot.resume()
    resumed = robot.wait_state("NAVIGATING")
    assert resumed.wp_index == before.wp_index
    assert resumed.wp_name == before.wp_name


def test_3_estop_resume(robot):
    """验收 3：/safety/estop 急停挂起不计失败 -> 恢复后自动从原断点续巡。"""
    robot.ensure_active()
    robot.wait_navigating()

    before, paused = robot.trigger_estop_and_wait_pause()
    assert paused.wp_index == before.wp_index
    assert paused.retries == before.retries
    assert paused.skipped == before.skipped

    resumed = robot.release_estop_and_wait_resume()
    assert resumed.wp_index == paused.wp_index
    assert resumed.wp_name == paused.wp_name


def test_4_frequent_estop_lock(robot):
    """故障验收 4：60 s 内雷达连续掉线 3 次 -> FAULT_LOCKED 蜂鸣 3 s + 星光快闪红灯 -> 人工 /patrol/resume 解锁。"""
    robot.ensure_active()
    robot.wait_navigating()

    t_start, locked = robot.trigger_frequent_estop_and_wait_lock(trips=3)
    assert locked.state == "FAULT_LOCKED"
    assert locked.fault == "frequent_estop"
    assert locked.estop_trips >= 3
    robot.assert_led_seen("fault_estop_red_blink", t_start)
    robot.assert_stopped_after(locked.recv_mono)

    # 雷达恢复（estop=false）后必须继续锁死，绝不自动偷跑
    robot.wait(robot.hold_sec)
    assert robot._status_log[-1].state == "FAULT_LOCKED", "熔断锁死在未人工解锁前不应自动续巡"

    # 人工调用 /patrol/resume 解锁，应清零故障并从原断点继续前进
    robot.resume()
    resumed = robot.wait_state("NAVIGATING")
    assert resumed.fault == "none"
    assert resumed.wp_index == locked.wp_index
    assert resumed.wp_name == locked.wp_name


def test_5_stall_lock(robot):
    """故障验收 5：高处相机顶住（2D 雷达盲区）卡住 >= 5 s -> FAULT_LOCKED 蜂鸣 3 s + 红灯 -> 移障后解锁。"""
    robot.ensure_active()
    robot.wait_navigating()

    t_start, locked = robot.wait_fault_locked(
        expected_fault="stuck_timeout",
        prompt="请在小车行驶中（距目标 > 0.40 m）于高处雷达盲区轻挡/顶住车顶或相机支架，保持车体原地不动 >= 5 秒...",
    )
    assert locked.state == "FAULT_LOCKED"
    assert locked.fault == "stuck_timeout"
    robot.assert_led_seen("fault_stuck_red", t_start)
    robot.assert_stopped_after(locked.recv_mono)

    # 确认锁死不自动恢复，并留 5 秒给操作员移开高处障碍物
    print("  -> [请操作] 已确认 5 s 卡死停机锁死！请立即移开高处遮挡物，5 秒后将自动调用 /patrol/resume 验证解锁...", flush=True)
    robot.wait(5.0)
    assert robot._status_log[-1].state == "FAULT_LOCKED", "卡死锁死在人工解锁前不应自动续巡"

    robot.resume()
    resumed = robot.wait_state("NAVIGATING")
    assert resumed.fault == "none"
    assert resumed.wp_index == locked.wp_index
    assert resumed.wp_name == locked.wp_name


def test_6_blocked_skip(robot):
    """故障验收 6：目标航点被完全堵死 -> 重试超限(max_retries) -> 蜂鸣 3 s + 黄灯 -> 自动跳过并继续下一航点。"""
    robot.ensure_active()
    before = robot.wait_navigating(settle_sec=0.0)

    t_start, blocked_wp, after = robot.wait_waypoint_skipped(
        before_skipped=before.skipped,
        prompt="请用纸箱/障碍物完全堵死任一即将前往的航点（或阻断必经通道）触发 Nav2 连续失败并重试超限...",
    )
    assert after.skipped == before.skipped + 1
    robot.assert_led_seen("skip_yellow_blink", t_start)
    assert after.state in ("NAVIGATING", "DWELLING", "COMPLETED")
    if after.state != "COMPLETED" and blocked_wp.wp_total > 1:
        assert after.wp_index != blocked_wp.wp_index, "跳过后应推进至下一个航点，而非停留在原堵死点"
