"""ROS 2 Humble 通用巡检验收框架底层 Fixture（黑盒遥控器 + 自动安全刹停保镖）。

日常新增验收用例时无需修改本文件，只需在 test_patrol_acceptance.py 中新增
`def test_xxx(robot): ...` 函数，调用 robot 的高层方法即可。
"""

from __future__ import annotations

from dataclasses import dataclass
import re
import time
from typing import Callable, List, Optional, Tuple

import pytest

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    from geometry_msgs.msg import Twist
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from std_msgs.msg import Bool, Int32, String
    from std_srvs.srv import Trigger

    _ROS2_AVAILABLE = True
    _ROS2_IMPORT_ERROR: Optional[Exception] = None
except ImportError as exc:  # 允许无 rclpy 环境下仅运行 L4 离线单测
    _ROS2_AVAILABLE = False
    _ROS2_IMPORT_ERROR = exc
    rclpy = None  # type: ignore[assignment]
    Node = object  # type: ignore[assignment,misc]
    Parameter = None  # type: ignore[assignment]
    DurabilityPolicy = QoSProfile = ReliabilityPolicy = None  # type: ignore[assignment]
    Twist = Bool = Int32 = String = Trigger = None  # type: ignore[assignment]
    ChangeState = GetState = Transition = None  # type: ignore[assignment]

    class State:  # type: ignore[no-redef]
        PRIMARY_STATE_UNKNOWN = 0
        PRIMARY_STATE_UNCONFIGURED = 1
        PRIMARY_STATE_INACTIVE = 2
        PRIMARY_STATE_ACTIVE = 3
        PRIMARY_STATE_FINALIZED = 4


STATUS_RE = re.compile(
    r"state=(?P<state>\S+)\s+"
    r"wp=\[(?P<wp_idx>\d+)/(?P<wp_total>\d+):(?P<wp_name>[^\]]+)\]\s+"
    r"dist_m=(?P<dist_m>-?\d+(?:\.\d+)?)\s+"
    r"retries=(?P<retries>\d+)/(?P<max_retries>\d+)\s+"
    r"lap=(?P<lap>\d+)/(?P<max_laps>\S+)\s+"
    r"done=(?P<done>\d+)\s+"
    r"skipped=(?P<skipped>\d+)\s+"
    r"estop=(?P<estop>true|false)\s+"
    r"estop_trips=(?P<estop_trips>\d+)\s+"
    r"fault=(?P<fault>\S+)\s+"
    r"led=(?P<led>\S+)"
)

STATE_LABELS = {
    State.PRIMARY_STATE_UNKNOWN: "unknown",
    State.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
    State.PRIMARY_STATE_INACTIVE: "inactive",
    State.PRIMARY_STATE_ACTIVE: "active",
    State.PRIMARY_STATE_FINALIZED: "finalized",
}


@dataclass
class PatrolStatus:
    raw: str
    recv_mono: float
    state: str
    wp_index: int
    wp_total: int
    wp_name: str
    dist_m: float
    retries: int
    max_retries: int
    lap: int
    max_laps: str
    done: int
    skipped: int
    estop: bool
    estop_trips: int
    fault: str
    led: str


def _parse_status(raw: str, recv_mono: float) -> Optional[PatrolStatus]:
    m = STATUS_RE.search(raw)
    if not m:
        return None
    return PatrolStatus(
        raw=raw,
        recv_mono=recv_mono,
        state=m.group("state"),
        wp_index=int(m.group("wp_idx")),
        wp_total=int(m.group("wp_total")),
        wp_name=m.group("wp_name"),
        dist_m=float(m.group("dist_m")),
        retries=int(m.group("retries")),
        max_retries=int(m.group("max_retries")),
        lap=int(m.group("lap")),
        max_laps=m.group("max_laps"),
        done=int(m.group("done")),
        skipped=int(m.group("skipped")),
        estop=(m.group("estop") == "true"),
        estop_trips=int(m.group("estop_trips")),
        fault=m.group("fault"),
        led=m.group("led"),
    )


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup("patrol", "ROS 2 巡检通用验收参数")
    group.addoption("--use-sim-time", action="store_true", default=False, help="Gazebo 仿真开启，真机不传")
    group.addoption("--node-name", default="/patrol_scheduler_node", help="目标 Lifecycle 节点名")
    group.addoption("--target-wp", type=int, default=2, help="验收 1 半路打断的目标航点序号（1-based，默认 2）")
    group.addoption("--midway-min-sec", type=float, default=2.0, help="进入目标点后至少行驶秒数（默认 2.0s）")
    group.addoption("--midway-progress-m", type=float, default=0.25, help="半路打断最小缩短距离（默认 0.25m）")
    group.addoption("--midway-fallback-sec", type=float, default=5.0, help="半路打断兜底等待秒数（默认 5.0s）")
    group.addoption("--hold-sec", type=float, default=2.0, help="deactivate/pause 停顿观察秒数（默认 2.0s）")
    group.addoption("--step-timeout", type=float, default=90.0, help="单个行进步骤超时秒数（默认 90.0s）")
    group.addoption("--service-timeout", type=float, default=20.0, help="等待节点服务就绪超时秒数（默认 20.0s）")
    group.addoption("--inject-estop", action="store_true", default=False, help="由测试主动发布 /safety/estop 模拟掉线")
    group.addoption("--verbose-status", action="store_true", default=False, help="实时打印每条变化的 /patrol/status")

    bag_group = parser.getgroup("bag", "L4 rosbag2 离线量化评测参数")
    bag_group.addoption("--bag", default=None, help="rosbag2 数据包目录路径（L4 离线量化评测）")
    bag_group.addoption("--waypoints", default=None, help="航点配置文件路径（YAML），默认自动匹配 lab_v4 / sim")
    bag_group.addoption(
        "--env",
        default="auto",
        choices=["auto", "real", "sim"],
        help="评测环境（影响默认位置误差阈值：real=0.25m / sim=0.15m）",
    )
    bag_group.addoption("--max-pos-error", type=float, default=None, help="覆盖到点位置误差上限（m）")
    bag_group.addoption("--max-yaw-error", type=float, default=15.0, help="到点朝向误差上限（deg，默认 15.0）")
    bag_group.addoption("--min-success-rate", type=float, default=1.0, help="任务成功率下限（默认 1.0）")
    bag_group.addoption("--max-lap-time", type=float, default=None, help="单圈巡检耗时上限（sec，可选）")
    bag_group.addoption("--report-json", default=None, help="可选：保存量化评测 JSON 报告路径")


class PatrolRobot(Node):
    """封装所有 ROS 2 通信与安全兜底的“巡检遥控器”。"""

    def __init__(self, cfg: pytest.Config) -> None:
        use_sim_time = bool(cfg.getoption("--use-sim-time"))
        super().__init__(
            "patrol_pytest_runner",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)],
        )
        self.cfg = cfg
        self.target_node = "/" + cfg.getoption("--node-name").strip("/")
        self.step_timeout = float(cfg.getoption("--step-timeout"))
        self.service_timeout = float(cfg.getoption("--service-timeout"))
        self.hold_sec = float(cfg.getoption("--hold-sec"))
        self.target_wp = int(cfg.getoption("--target-wp"))
        self.midway_min_sec = float(cfg.getoption("--midway-min-sec"))
        self.midway_progress_m = float(cfg.getoption("--midway-progress-m"))
        self.midway_fallback_sec = float(cfg.getoption("--midway-fallback-sec"))
        self.inject_estop_enabled = bool(cfg.getoption("--inject-estop"))
        self.verbose_status = bool(cfg.getoption("--verbose-status"))

        qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # 观测缓存
        self._status_log: List[PatrolStatus] = []
        self._cmd_vel_log: List[Tuple[float, Twist]] = []
        self._rgb_log: List[Tuple[float, int]] = []
        self._buzzer_log: List[Tuple[float, bool]] = []
        self._led_log: List[Tuple[float, str]] = []
        self._last_printed_raw = ""
        self._last_action_mono = time.monotonic()
        self._cleanly_shut_down = False

        self.create_subscription(String, "/patrol/status", self._on_status, qos)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos)
        self.create_subscription(Int32, "/RGBLight", self._on_rgb, qos)
        self.create_subscription(Bool, "/Buzzer", self._on_buzzer, qos)
        self.create_subscription(String, "/patrol/led_color", self._on_led, qos)

        # 异常保护发布器（仅异常兜底时发）
        self._safe_cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._safe_rgb_pub = self.create_publisher(Int32, "/RGBLight", 10)
        self._safe_buzz_pub = self.create_publisher(Bool, "/Buzzer", 10)
        self._estop_pub = (
            self.create_publisher(Bool, "/safety/estop", 10)
            if self.inject_estop_enabled
            else None
        )

        # 服务客户端
        self._get_state_cli = self.create_client(GetState, f"{self.target_node}/get_state")
        self._change_state_cli = self.create_client(ChangeState, f"{self.target_node}/change_state")
        self._pause_cli = self.create_client(Trigger, "/patrol/pause")
        self._resume_cli = self.create_client(Trigger, "/patrol/resume")

    # ---- 回调 ----
    def _on_status(self, msg: String) -> None:
        parsed = _parse_status(msg.data, time.monotonic())
        if parsed is None:
            return
        self._status_log.append(parsed)
        if self.verbose_status and msg.data != self._last_printed_raw:
            self._last_printed_raw = msg.data
            print(f"    [status] {msg.data}", flush=True)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._cmd_vel_log.append((time.monotonic(), msg))

    def _on_rgb(self, msg: Int32) -> None:
        self._rgb_log.append((time.monotonic(), int(msg.data)))

    def _on_buzzer(self, msg: Bool) -> None:
        self._buzzer_log.append((time.monotonic(), bool(msg.data)))

    def _on_led(self, msg: String) -> None:
        self._led_log.append((time.monotonic(), msg.data))

    # ---- 底层等待 & 服务调用 ----
    def wait(self, sec: float, tick_fn: Optional[Callable[[], None]] = None) -> None:
        deadline = time.monotonic() + max(0.0, sec)
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if tick_fn is not None:
                tick_fn()

    def _wait_until(
        self,
        pred: Callable[[], bool],
        timeout: float,
        desc: str,
        tick_fn: Optional[Callable[[], None]] = None,
    ) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if tick_fn is not None:
                tick_fn()
            if pred():
                return
        raise TimeoutError(f"等待超时 ({timeout:.1f}s)：{desc}")

    def _call_srv(self, client, req, name: str, timeout: Optional[float] = None):
        wait_t = self.service_timeout if timeout is None else timeout
        deadline = time.monotonic() + wait_t
        while time.monotonic() < deadline and rclpy.ok():
            if client.wait_for_service(timeout_sec=0.25):
                break
            rclpy.spin_once(self, timeout_sec=0.05)
        else:
            raise TimeoutError(f"服务 {name} 在 {wait_t:.1f}s 内未就绪（检查节点是否启动及 ROS_DOMAIN_ID）")

        fut = client.call_async(req)
        call_deadline = time.monotonic() + 15.0
        while time.monotonic() < call_deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if fut.done():
                if fut.exception() is not None:
                    raise RuntimeError(f"服务 {name} 调用异常：{fut.exception()}")
                return fut.result()
        raise TimeoutError(f"服务 {name} 响应超时")

    def _statuses_since(self, since_mono: float) -> List[PatrolStatus]:
        return [s for s in self._status_log if s.recv_mono >= since_mono]

    # ---- 高层遥控 API（供测试用例直接调用）----
    def lifecycle_state(self) -> str:
        resp = self._call_srv(self._get_state_cli, GetState.Request(), f"{self.target_node}/get_state")
        return resp.current_state.label or STATE_LABELS.get(int(resp.current_state.id), "unknown")

    def _transition(self, transition_id: int, label: str) -> None:
        self._last_action_mono = time.monotonic()
        req = ChangeState.Request(transition=Transition(id=transition_id, label=label))
        resp = self._call_srv(self._change_state_cli, req, f"{self.target_node}/change_state({label})")
        assert resp.success, f"Lifecycle {label} 切换失败（success=False）"
        print(f"  -> lifecycle: {label} OK", flush=True)

    def configure(self) -> None:
        self._transition(Transition.TRANSITION_CONFIGURE, "configure")
        assert self.lifecycle_state() == "inactive"

    def activate(self) -> None:
        self._transition(Transition.TRANSITION_ACTIVATE, "activate")
        assert self.lifecycle_state() == "active"

    def deactivate(self) -> None:
        self._transition(Transition.TRANSITION_DEACTIVATE, "deactivate")
        assert self.lifecycle_state() == "inactive"
        self.wait(0.4)

    def shutdown(self) -> None:
        cur = self.lifecycle_state()
        tr_map = {
            "active": Transition.TRANSITION_ACTIVE_SHUTDOWN,
            "inactive": Transition.TRANSITION_INACTIVE_SHUTDOWN,
            "unconfigured": Transition.TRANSITION_UNCONFIGURED_SHUTDOWN,
        }
        self._transition(tr_map.get(cur, Transition.TRANSITION_ACTIVE_SHUTDOWN), "shutdown")
        self.wait(0.4)
        self._cleanly_shut_down = True

    def assert_finalized_or_exited(self) -> None:
        if self._get_state_cli.wait_for_service(timeout_sec=0.5):
            try:
                assert self.lifecycle_state() == "finalized"
            except TimeoutError:
                pass  # 节点已退出，同样视作正常收尾

    def ensure_active(self) -> None:
        cur = self.lifecycle_state()
        if cur == "unconfigured":
            self.configure()
            cur = "inactive"
        if cur == "inactive":
            self.activate()
            cur = "active"
        assert cur == "active", f"无法激活节点，当前状态={cur}"

    def pause(self) -> str:
        self._last_action_mono = time.monotonic()
        resp = self._call_srv(self._pause_cli, Trigger.Request(), "/patrol/pause")
        assert resp.success, f"/patrol/pause 失败：{resp.message}"
        print(f"  -> service /patrol/pause OK: {resp.message}", flush=True)
        return resp.message

    def resume(self) -> str:
        self._last_action_mono = time.monotonic()
        resp = self._call_srv(self._resume_cli, Trigger.Request(), "/patrol/resume")
        assert resp.success, f"/patrol/resume 失败：{resp.message}"
        print(f"  -> service /patrol/resume OK: {resp.message}", flush=True)
        return resp.message

    def next_status(self, timeout: float = 10.0) -> PatrolStatus:
        since = self._last_action_mono
        self._wait_until(lambda: len(self._statuses_since(since)) > 0, timeout, "等待新的 /patrol/status")
        return self._statuses_since(since)[0]

    def wait_state(self, state: str, timeout: Optional[float] = None) -> PatrolStatus:
        since = self._last_action_mono
        t = self.step_timeout if timeout is None else timeout
        self._wait_until(
            lambda: any(s.state == state for s in self._statuses_since(since)),
            t,
            f"等待状态变为 {state}",
        )
        return [s for s in self._statuses_since(since) if s.state == state][-1]

    def wait_navigating(self, settle_sec: float = 1.0) -> PatrolStatus:
        st = self.wait_state("NAVIGATING")
        if settle_sec > 0:
            self.wait(settle_sec)
        latest = self._statuses_since(self._last_action_mono)[-1]
        return latest if latest.state == "NAVIGATING" else st

    def wait_wp_midway(
        self,
        wp_index: Optional[int] = None,
        progress_m: Optional[float] = None,
        min_sec: Optional[float] = None,
    ) -> PatrolStatus:
        """等待到达第 wp_index 个航点并真实行驶一段距离（到达“半路”）。"""
        idx = self.target_wp if wp_index is None else wp_index
        need_prog = self.midway_progress_m if progress_m is None else progress_m
        need_sec = self.midway_min_sec if min_sec is None else min_sec
        since = self._last_action_mono

        if idx > 1:
            self._wait_until(
                lambda: any(
                    s.wp_index == 1 and s.state in ("NAVIGATING", "DWELLING")
                    for s in self._statuses_since(since)
                ),
                self.step_timeout,
                "等待先发往第 1 个航点",
            )
            print("  -> 已确认开始执行第 1 点，等待切换至目标打断点...", flush=True)

        self._wait_until(
            lambda: any(s.wp_index == idx and s.state == "NAVIGATING" for s in self._statuses_since(since)),
            self.step_timeout,
            f"等待进入第 {idx} 个航点 NAVIGATING",
        )
        enter = next(
            s for s in self._statuses_since(since) if s.wp_index == idx and s.state == "NAVIGATING"
        )
        enter_t = enter.recv_mono
        print(f"  -> 已进入 wp=[{enter.wp_index}/{enter.wp_total}:{enter.wp_name}]，等待行进至半路...", flush=True)

        max_dist = [0.0]

        def reached_midway() -> bool:
            seq = [
                s for s in self._statuses_since(enter_t)
                if s.wp_index == idx and s.state == "NAVIGATING"
            ]
            if not seq:
                return False
            cur = seq[-1]
            if cur.dist_m > 0.20 and cur.dist_m > max_dist[0]:
                max_dist[0] = cur.dist_m
            elapsed = time.monotonic() - enter_t
            if elapsed >= need_sec and max_dist[0] > 0.20 and cur.dist_m > 0.25 and (max_dist[0] - cur.dist_m) >= need_prog:
                return True
            return elapsed >= self.midway_fallback_sec and cur.dist_m > 0.25

        self._wait_until(reached_midway, self.step_timeout, f"等待第 {idx} 点行进至半路")
        latest = [s for s in self._statuses_since(enter_t) if s.wp_index == idx][-1]
        assert latest.state == "NAVIGATING", f"半路拦截前已离开 NAVIGATING：{latest.raw}"
        print(
            f"  -> 抵达半路：wp=[{latest.wp_index}/{latest.wp_total}:{latest.wp_name}] dist_m={latest.dist_m:.2f}",
            flush=True,
        )
        return latest

    def trigger_estop_and_wait_pause(self, hold_sec: float = 2.0) -> Tuple[PatrolStatus, PatrolStatus]:
        """触发或等待 /safety/estop=True，返回 (急停前最后一帧运行态, 急停后 PAUSED_BY_SAFETY)。"""
        self._last_action_mono = time.monotonic()
        since = self._last_action_mono
        if self._estop_pub is not None:
            print("  -> 自动注入 /safety/estop=True...", flush=True)
            tick = lambda: self._estop_pub.publish(Bool(data=True))
            self._wait_until(
                lambda: any(s.state == "PAUSED_BY_SAFETY" for s in self._statuses_since(since)),
                10.0,
                "等待进入 PAUSED_BY_SAFETY",
                tick_fn=tick,
            )
            self.wait(hold_sec, tick_fn=tick)
        else:
            print("  -> [请操作] 请触发雷达断连（如 pkill -9 -f ydlidar_ros2_driver_node）...", flush=True)
            self._wait_until(
                lambda: any(s.state == "PAUSED_BY_SAFETY" for s in self._statuses_since(since)),
                self.step_timeout,
                "等待看门狗触发 PAUSED_BY_SAFETY",
            )
        paused_seq = [s for s in self._statuses_since(since) if s.state == "PAUSED_BY_SAFETY"]
        first_paused = paused_seq[0]
        prev_running = [
            s for s in self._status_log
            if s.recv_mono <= first_paused.recv_mono
            and s.state in ("NAVIGATING", "DWELLING", "RESUME_WAIT")
        ]
        assert prev_running, "急停前未观测到处于运行态（NAVIGATING/DWELLING/RESUME_WAIT）的状态帧"
        before = prev_running[-1]
        paused = paused_seq[-1]
        print(
            f"  -> 捕获急停：before=wp[{before.wp_index}/{before.wp_total}:{before.wp_name}] "
            f"-> paused=wp[{paused.wp_index}/{paused.wp_total}:{paused.wp_name}] "
            f"retries={paused.retries} skipped={paused.skipped}",
            flush=True,
        )
        return before, paused

    def release_estop_and_wait_resume(self) -> PatrolStatus:
        """释放或等待 /safety/estop=False，确认自动恢复 NAVIGATING。"""
        self._last_action_mono = time.monotonic()
        since = self._last_action_mono
        tick = (lambda: self._estop_pub.publish(Bool(data=False))) if self._estop_pub is not None else None
        if tick is not None:
            print("  -> 自动释放 /safety/estop=False，等待自动续巡...", flush=True)
        else:
            print("  -> 等待雷达 respawn 恢复并自动续巡...", flush=True)
        self._wait_until(
            lambda: any(s.state == "NAVIGATING" and not s.estop for s in self._statuses_since(since)),
            self.step_timeout,
            "等待急停释放后恢复 NAVIGATING",
            tick_fn=tick,
        )
        return [s for s in self._statuses_since(since) if s.state == "NAVIGATING" and not s.estop][0]

    def assert_stopped_and_led_off(self) -> None:
        since = self._last_action_mono - 0.1
        has_zero = any(
            abs(tw.linear.x) < 1e-4 and abs(tw.linear.y) < 1e-4 and abs(tw.angular.z) < 1e-4
            for ts, tw in self._cmd_vel_log
            if ts >= since
        )
        assert has_zero, "未观测到零速 /cmd_vel 刹停指令"
        rgb_vals = [v for ts, v in self._rgb_log if ts >= since]
        if rgb_vals:
            assert rgb_vals[-1] == 0, f"期望灭灯 /RGBLight=0，实际收到 {rgb_vals[-1]}"

    def assert_silent(self, duration_sec: Optional[float] = None) -> None:
        sec = self.hold_sec if duration_sec is None else duration_sec
        t0 = time.monotonic()
        self.wait(sec)
        leaked = self._statuses_since(t0)
        assert not leaked, f"inactive 期间 /patrol/status 不应发布，但收到 {len(leaked)} 帧"

    def assert_buzzer_triggered(self, since_mono: Optional[float] = None, timeout: float = 0.8) -> None:
        since = (self._last_action_mono - 0.1) if since_mono is None else since_mono
        self._wait_until(
            lambda: any(val for ts, val in self._buzzer_log if ts >= since),
            timeout,
            "未观测到 /Buzzer=True 告警蜂鸣（若故意关闭蜂鸣器请核对 enable_buzzer 参数）",
        )

    def assert_led_seen(
        self, expected_led: str, since_mono: Optional[float] = None, timeout: float = 0.8
    ) -> None:
        since = (self._last_action_mono - 0.1) if since_mono is None else since_mono
        self._wait_until(
            lambda: any(val == expected_led for ts, val in self._led_log if ts >= since)
            or any(s.led == expected_led for s in self._statuses_since(since)),
            timeout,
            f"未观测到告警灯色 '{expected_led}'",
        )

    def assert_stopped_after(self, since_mono: float, settle_sec: float = 0.5) -> None:
        """确认进入停机/锁死并稳定 settle_sec 后，不再出现任何非零 /cmd_vel 驱动指令。"""
        check_from = since_mono + settle_sec
        self.wait(max(0.0, check_from - time.monotonic()) + 0.4)
        nonzero = [
            tw for ts, tw in self._cmd_vel_log
            if ts >= check_from
            and (abs(tw.linear.x) > 1e-3 or abs(tw.linear.y) > 1e-3 or abs(tw.angular.z) > 1e-3)
        ]
        assert not nonzero, f"停机锁死后仍观测到 {len(nonzero)} 帧非零 /cmd_vel 驱动指令"

    def trigger_frequent_estop_and_wait_lock(self, trips: int = 3) -> Tuple[float, PatrolStatus]:
        """60 s 内连续触发 trips 次 /safety/estop 上升沿，返回 (开始时间戳, 锁死状态)。"""
        t_start = time.monotonic()
        self._last_action_mono = t_start

        if self._estop_pub is not None:
            print(f"  -> 自动注入 {trips} 次 /safety/estop 脉冲以触发频繁掉线锁死...", flush=True)
            for k in range(1, trips + 1):
                since_k = time.monotonic()
                tick_true = lambda: self._estop_pub.publish(Bool(data=True))
                if k < trips:
                    self._wait_until(
                        lambda: any(s.state == "PAUSED_BY_SAFETY" for s in self._statuses_since(since_k)),
                        10.0,
                        f"第 {k}/{trips} 次急停进入 PAUSED_BY_SAFETY",
                        tick_fn=tick_true,
                    )
                    self.wait(0.3, tick_fn=tick_true)
                    since_rel = time.monotonic()
                    tick_false = lambda: self._estop_pub.publish(Bool(data=False))
                    self._wait_until(
                        lambda: any(not s.estop for s in self._statuses_since(since_rel)),
                        10.0,
                        f"第 {k}/{trips} 次急停释放 estop=false",
                        tick_fn=tick_false,
                    )
                    self.wait(0.2, tick_fn=tick_false)
                else:
                    self._wait_until(
                        lambda: any(s.state == "FAULT_LOCKED" for s in self._statuses_since(since_k)),
                        10.0,
                        f"第 {k}/{trips} 次急停触发 FAULT_LOCKED",
                        tick_fn=tick_true,
                    )
                    self.wait(0.3, tick_fn=tick_true)
                    # 释放 estop=false，供后续验证“解除急停后依然锁死不偷跑”
                    tick_false = lambda: self._estop_pub.publish(Bool(data=False))
                    since_rel = time.monotonic()
                    self._wait_until(
                        lambda: any(not s.estop for s in self._statuses_since(since_rel)),
                        10.0,
                        "等待锁死后 estop 归 false",
                        tick_fn=tick_false,
                    )
        else:
            for k in range(1, trips + 1):
                since_k = time.monotonic()
                print(
                    f"  -> [请操作 第 {k}/{trips} 次] 请在终端 3 执行：pkill -9 -f ydlidar_ros2_driver_node",
                    flush=True,
                )
                if k < trips:
                    self._wait_until(
                        lambda: any(
                            s.state in ("PAUSED_BY_SAFETY", "FAULT_LOCKED")
                            for s in self._statuses_since(since_k)
                        ),
                        self.step_timeout,
                        f"第 {k}/{trips} 次雷达断连进入急停",
                    )
                    if any(s.state == "FAULT_LOCKED" for s in self._statuses_since(since_k)):
                        print("  -> 60s 窗口内已累计满 3 次，提前进入 FAULT_LOCKED！", flush=True)
                        break
                    print(f"  -> 第 {k}/{trips} 次急停已捕获，等待雷达 respawn 恢复...", flush=True)
                    since_rel = time.monotonic()
                    self._wait_until(
                        lambda: any(not s.estop for s in self._statuses_since(since_rel)),
                        self.step_timeout,
                        f"第 {k}/{trips} 次等待雷达 respawn 解除 estop",
                    )
                    print(f"  -> 第 {k}/{trips} 次雷达已恢复，准备下一次断连...", flush=True)
                else:
                    self._wait_until(
                        lambda: any(s.state == "FAULT_LOCKED" for s in self._statuses_since(since_k)),
                        self.step_timeout,
                        f"第 {k}/{trips} 次雷达断连触发 FAULT_LOCKED",
                    )
            print("  -> 已触发 FAULT_LOCKED，等待雷达 respawn 解除 /safety/estop 以便验证解锁...", flush=True)
            since_rel = time.monotonic()
            self._wait_until(
                lambda: any(not s.estop for s in self._statuses_since(since_rel)),
                self.step_timeout,
                "等待锁死后雷达 respawn 解除 /safety/estop",
            )

        locked = [s for s in self._statuses_since(t_start) if s.state == "FAULT_LOCKED"][-1]
        print(
            f"  -> 捕获熔断锁死：wp=[{locked.wp_index}/{locked.wp_total}:{locked.wp_name}] "
            f"fault={locked.fault} led={locked.led} trips={locked.estop_trips}",
            flush=True,
        )
        return t_start, locked

    def wait_fault_locked(
        self,
        expected_fault: str,
        prompt: Optional[str] = None,
        timeout: Optional[float] = None,
    ) -> Tuple[float, PatrolStatus]:
        """等待进入 FAULT_LOCKED 且故障原因为 expected_fault。"""
        t_start = time.monotonic()
        self._last_action_mono = t_start
        t = self.step_timeout if timeout is None else timeout
        if prompt:
            print(f"  -> [请操作] {prompt}", flush=True)
        self._wait_until(
            lambda: any(
                s.state == "FAULT_LOCKED" and s.fault == expected_fault
                for s in self._statuses_since(t_start)
            ),
            t,
            f"等待进入 FAULT_LOCKED (fault={expected_fault})",
        )
        locked = [
            s for s in self._statuses_since(t_start)
            if s.state == "FAULT_LOCKED" and s.fault == expected_fault
        ][-1]
        print(
            f"  -> 捕获故障锁死：wp=[{locked.wp_index}/{locked.wp_total}:{locked.wp_name}] "
            f"fault={locked.fault} led={locked.led}",
            flush=True,
        )
        return t_start, locked

    def wait_waypoint_skipped(
        self,
        before_skipped: int,
        prompt: Optional[str] = None,
        timeout: float = 180.0,
    ) -> Tuple[float, PatrolStatus, PatrolStatus]:
        """等待某个被堵死航点重试超限并跳过，返回 (开始时间戳, 被跳过前最后状态, 跳过后状态)。"""
        t_start = time.monotonic()
        self._last_action_mono = t_start
        t = max(self.step_timeout, timeout)
        if prompt:
            print(f"  -> [请操作] {prompt}", flush=True)

        last_retries = [-1]

        def check_skipped() -> bool:
            seq = self._statuses_since(t_start)
            if not seq:
                return False
            cur = seq[-1]
            if cur.retries != last_retries[0] and cur.retries > 0:
                last_retries[0] = cur.retries
                print(
                    f"  -> 重试进度更新：wp=[{cur.wp_index}/{cur.wp_total}:{cur.wp_name}] "
                    f"retries={cur.retries}/{cur.max_retries}",
                    flush=True,
                )
            return any(s.skipped > before_skipped for s in seq)

        self._wait_until(check_skipped, t, "等待堵死航点重试超限后 skipped 递增")
        after_seq = [s for s in self._statuses_since(t_start) if s.skipped > before_skipped]
        first_after = after_seq[0]
        prev_seq = [
            s for s in self._status_log
            if s.recv_mono <= first_after.recv_mono and s.skipped == before_skipped
        ]
        assert prev_seq, "未找到跳过前的历史状态帧"
        blocked_wp = prev_seq[-1]
        after = after_seq[-1]
        print(
            f"  -> 捕获航点跳过：blocked=wp[{blocked_wp.wp_index}/{blocked_wp.wp_total}:{blocked_wp.wp_name}] "
            f"skipped={before_skipped}->{after.skipped}，"
            f"当前切换至 wp=[{after.wp_index}/{after.wp_total}:{after.wp_name}] state={after.state}",
            flush=True,
        )
        return t_start, blocked_wp, after

    # ---- 异常安全兜底 ----
    def safety_teardown(self, test_failed: bool) -> None:
        if (not test_failed) or self._cleanly_shut_down or (not rclpy.ok()):
            return
        print("\n[SAFETY TEARDOWN] 用例失败或被中断，正在执行真机安全刹停兜底...", flush=True)
        try:
            if self._get_state_cli.wait_for_service(timeout_sec=0.5) and self.lifecycle_state() == "active":
                self._transition(Transition.TRANSITION_DEACTIVATE, "deactivate")
        except Exception:
            pass
        zero = Twist()
        for _ in range(5):
            self._safe_cmd_pub.publish(zero)
            self._safe_rgb_pub.publish(Int32(data=0))
            self._safe_buzz_pub.publish(Bool(data=False))
            if self._estop_pub is not None:
                self._estop_pub.publish(Bool(data=False))
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.03)


@pytest.hookimpl(hookwrapper=True, tryfirst=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    setattr(item, f"rep_{rep.when}", rep)


@pytest.fixture(scope="session")
def _ros_context():
    if not _ROS2_AVAILABLE:
        raise RuntimeError(f"当前环境未安装或未 source ROS 2 rclpy：{_ROS2_IMPORT_ERROR}")
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def robot(request: pytest.FixtureRequest, _ros_context):
    """每个测试用例独占一个干净的 PatrolRobot 遥控器，失败自动安全刹停。"""
    node = PatrolRobot(request.config)
    try:
        yield node
    finally:
        rep_call = getattr(request.node, "rep_call", None)
        failed = (rep_call is None) or rep_call.failed
        node.safety_teardown(test_failed=failed)
        node.destroy_node()
