"""X3 PLUS 离线语音模块（V0.0.2 @ 115200）互动式真机硬件验收。

前提：
  1. 仅启动语音节点：ros2 launch voice_announcer voice_announcer.launch.py
  2. 请勿同时启动 safety_watchdog 或 patrol_scheduler（本脚本会自行模拟 /safety/state 与 /patrol/status）

常用跑法（默认开启终端互动引导，直接跟着提示操作即可）：
  python3 -m pytest eval/test_voice_hardware.py                      # 完整互动验收（含人声白名单测试）
  VOICE_SKIP_RX=1 python3 -m pytest eval/test_voice_hardware.py      # 跳过人工喊话环节，只测 TX 播报与自激
  VOICE_CONFIRM=0 VOICE_SKIP_RX=1 python3 -m pytest eval/test_voice_hardware.py  # 全自动无人值守跑 TX

环境变量：
  VOICE_CONFIRM   =1（默认）逐步询问人工听音确认 (y/n)；=0 跳过人工确认
  VOICE_SKIP_RX   =0（默认）包含人声喊指令测白名单；=1 跳过人声测试
  VOICE_HOLD_SEC  每句 TX 播报后的等待秒数（默认 2.8）
"""

from __future__ import annotations

import os
import time
from typing import List, Tuple

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

CONFIRM = os.environ.get("VOICE_CONFIRM", "1") == "1"
SKIP_RX = os.environ.get("VOICE_SKIP_RX", "0") == "1"
HOLD_SEC = float(os.environ.get("VOICE_HOLD_SEC", "2.8"))
DISCOVERY_TIMEOUT = 10.0

# 5 类核心 TX 播报清单（与 19_语音播报功能.md 附录对齐）
CORE_TX_CUES: List[Tuple[str, str]] = [
    ("startup_ready", "初始化完成"),
    ("go_p1", "好的，正在去一号位"),
    ("go_p2", "好的，正在去二号位"),
    ("go_p3", "好的，正在去三号位"),
    ("go_p4", "好的，正在去四号位"),
    ("go_home", "好的，正在回到原点"),
    ("alarm", "好的，已开启报警"),
    ("completed", "好的，已结束"),
    ("light_off", "好的，已关灯"),
]


class VoiceTester(Node):
    def __init__(self) -> None:
        super().__init__("voice_eval_runner")
        volatile_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        safety_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.speak_pub = self.create_publisher(String, "/voice/speak", volatile_qos)
        self.safety_pub = self.create_publisher(String, "/safety/state", safety_qos)
        self.patrol_pub = self.create_publisher(String, "/patrol/status", volatile_qos)
        self.events: List[Tuple[float, str]] = []
        self.event_sub = self.create_subscription(
            String, "/voice/event", self._on_event, volatile_qos
        )

    def _on_event(self, msg: String) -> None:
        ts = time.monotonic()
        self.events.append((ts, msg.data))
        print(f"    [收到 /voice/event] {msg.data}", flush=True)

    def clear_events(self) -> None:
        self.events.clear()

    def spin_for(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_node_ready(self, timeout: float = DISCOVERY_TIMEOUT) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (
                self.speak_pub.get_subscription_count() >= 1
                and self.safety_pub.get_subscription_count() >= 1
                and self.patrol_pub.get_subscription_count() >= 1
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def speak(self, key: str) -> None:
        self.speak_pub.publish(String(data=key))
        self.spin_for(0.05)

    def set_safety(self, state: str) -> None:
        self.safety_pub.publish(String(data=state))
        self.spin_for(0.2)

    def set_patrol_state(self, state: str) -> None:
        self.patrol_pub.publish(String(data=f"state={state}"))
        self.spin_for(0.2)

    def wait_for_event(self, expected: str, timeout: float = 15.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if any(ev == expected for _, ev in self.events):
                return True
        return False


def _confirm(question: str) -> None:
    if not CONFIRM:
        return
    ans = input(f"\n  >>> {question} (y/n): ").strip().lower()
    assert ans in ("y", "yes"), f"人工确认未通过：{question}"


def _pause(tip: str) -> None:
    if not CONFIRM:
        return
    input(f"\n  [操作提示] {tip}\n  >>> 准备好后按回车继续...")


@pytest.fixture(scope="module")
def _ros():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def voice(_ros):
    node = VoiceTester()
    try:
        yield node
    finally:
        node.destroy_node()


def test_voice_1_contract_and_qos(voice: VoiceTester):
    """[步骤 1/5] 接口契约与 TRANSIENT_LOCAL QoS 检查。"""
    assert voice.wait_node_ready(), (
        "未检测到 voice_announcer_node 订阅者，请先运行："
        "ros2 launch voice_announcer voice_announcer.launch.py"
    )
    infos = voice.get_subscriptions_info_by_topic("/safety/state")
    has_transient = any(
        info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
        and info.qos_profile.reliability == ReliabilityPolicy.RELIABLE
        for info in infos
    )
    assert has_transient, "/safety/state 订阅 QoS 必须为 RELIABLE + TRANSIENT_LOCAL"
    print("\n  [OK] 节点在线，且 /safety/state QoS 确认为 RELIABLE / TRANSIENT_LOCAL")


def test_voice_2_invalid_key_rejected(voice: VoiceTester):
    """[步骤 2/5] 非法语义键防御：不发声、不崩溃。"""
    assert voice.wait_node_ready(), "voice_announcer_node 未就绪"
    voice.clear_events()
    print("\n  正在发送非法键: invalid_test_key ...")
    voice.speak("invalid_test_key")
    voice.spin_for(1.0)
    assert voice.speak_pub.get_subscription_count() >= 1, "节点在处理非法键后异常退出"
    _confirm("小车是否保持安静（且节点终端打印了 WARN 拒绝日志）")


def test_voice_3_core_tx_and_self_echo(voice: VoiceTester):
    """[步骤 3/5] 5 类共 9 句核心 TX 逐条播报 + 声学自激摸底。"""
    assert voice.wait_node_ready(), "voice_announcer_node 未就绪"
    _pause("请确认小车语音模块音量已打开（建议满音量以顺便测声学自激）")
    voice.clear_events()

    for key, text in CORE_TX_CUES:
        print(f"\n  [TX] {key:14s} -> 预期播报：「{text}」", flush=True)
        voice.speak(key)
        voice.spin_for(HOLD_SEC)
        _confirm(f"是否清晰听到「{text}」且无串台/截断")

    # 检查全程是否触发喇叭自激误回传
    self_echo = [ev for _, ev in voice.events]
    assert not self_echo, (
        f"检测到 TX 播报期间出现 RX 误回传（疑似声学自激）：{self_echo}，"
        "建议调大参数 rx_mute_after_tx_sec（如 1.5~2.5s）"
    )
    print("\n  [OK] 9 句连播全程 /voice/event 为空，未触发声学自激")


def test_voice_4_edge_dedup(voice: VoiceTester):
    """[步骤 4/5] 告警边沿去重：连发 3 次 alarm 只能播报 1 次。"""
    assert voice.wait_node_ready(), "voice_announcer_node 未就绪"
    # 先切一个不同键重置边沿状态，再连发 3 次 alarm
    voice.speak("completed")
    voice.spin_for(HOLD_SEC)
    print("\n  接下来在 1 秒内连续发送 3 次 alarm，请留意实际响了几声...")
    for _ in range(3):
        voice.speak("alarm")
        voice.spin_for(0.2)
    voice.spin_for(HOLD_SEC)
    _confirm("连发 3 次 alarm 后，是否只清晰播报了 1 次「好的，已开启报警」（无刷屏）")


def test_voice_5_safety_whitelist_interactive(voice: VoiceTester):
    """[步骤 5/5] 人声互动测安全白名单：故障态拦截运动指令，NORMAL 态放行。"""
    if SKIP_RX:
        pytest.skip("VOICE_SKIP_RX=1，跳过人声互动白名单测试")
    assert voice.wait_node_ready(), "voice_announcer_node 未就绪"

    # 5a. DRIFT_HOLD 状态下测试拦截
    voice.set_safety("DRIFT_HOLD")
    voice.set_patrol_state("RUNNING")
    voice.clear_events()
    _pause(
        "【当前已注入 DRIFT_HOLD 故障态】\n"
        "  请按回车后，在 15 秒内对着小车喊唤醒词（你好小亚）+「去一号位」"
    )
    print("  正在监听 /voice/event（12 秒）...", flush=True)
    voice.spin_for(12.0)
    blocked_cmds = [ev for _, ev in voice.events if ev.startswith("cmd:")]
    assert not blocked_cmds, f"DRIFT_HOLD 状态下违规放行了指令：{blocked_cmds}"
    _confirm("语音板本地虽口头回复，但上方未打印任何 cmd:go_p1 事件，确认拦截生效")

    # 5b. FAULT_LOCKED 状态下测试拦截
    voice.set_safety("NORMAL")
    voice.set_patrol_state("FAULT_LOCKED")
    voice.clear_events()
    _pause(
        "【当前已注入 NORMAL + FAULT_LOCKED 锁死态】\n"
        "  请按回车后，在 12 秒内对着小车喊「去一号位」（若已休眠请先唤醒）"
    )
    print("  正在监听 /voice/event（12 秒）...", flush=True)
    voice.spin_for(12.0)
    blocked_cmds = [ev for _, ev in voice.events if ev.startswith("cmd:")]
    assert not blocked_cmds, f"FAULT_LOCKED 状态下违规放行了指令：{blocked_cmds}"
    print("  [OK] FAULT_LOCKED 拦截通过")

    # 5c. 恢复 NORMAL 且解除锁死，验证放行
    voice.set_safety("NORMAL")
    voice.set_patrol_state("IDLE")
    voice.clear_events()
    _pause(
        "【当前已恢复 NORMAL 安全态】\n"
        "  请按回车后，在 15 秒内对着小车喊「去一号位」（若已休眠请先唤醒）"
    )
    print("  正在等待 /voice/event 收到 cmd:go_p1（最长 15 秒）...", flush=True)
    got_cmd = voice.wait_for_event("cmd:go_p1", timeout=15.0)
    assert got_cmd, "NORMAL 态下未收到 cmd:go_p1，请检查语音唤醒或 enable_voice_control 参数"
    print("  [OK] NORMAL 态成功放行 cmd:go_p1，白名单闭环验证通过！")
