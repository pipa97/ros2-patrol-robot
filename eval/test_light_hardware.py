"""X3 PLUS 车灯 / 蜂鸣器硬件自检（原厂 /RGBLight 特效 0..6 + /Buzzer）。

前提：底盘驱动 Mcnamu_driver_X3 已启动（如 x3plus_bringup bringup.launch.py）。
本文件不发布 /cmd_vel，底盘不会运动；仅驱动灯带与蜂鸣器，无论成败结束时强制灭灯静音。

常用跑法：
  python3 -m pytest eval/test_light_hardware.py
  LIGHT_CONFIRM=1 python3 -m pytest eval/test_light_hardware.py -k effects_sweep   # 人工逐项确认
  LIGHT_HOLD_SEC=5 python3 -m pytest eval/test_light_hardware.py                   # 每种灯效停留 5 s

环境变量：
  LIGHT_HOLD_SEC   每种特效停留秒数（默认 3.0）
  LIGHT_CONFIRM    =1 时每个特效/蜂鸣后询问人工确认 (y/n)
"""

from __future__ import annotations

import os
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import Bool, Int32

# 与 src/18_status_indicator/README.md 第 3.2 节一致
EFFECTS = {
    1: "流水灯",
    2: "跑马灯",
    3: "呼吸灯",
    4: "渐变灯",
    5: "星光快闪",
    6: "电量灯",
}
EFFECT_OFF = 0

HOLD_SEC = float(os.environ.get("LIGHT_HOLD_SEC", "3.0"))
CONFIRM = os.environ.get("LIGHT_CONFIRM", "0") == "1"
DISCOVERY_TIMEOUT = 10.0


class LightTester(Node):
    def __init__(self) -> None:
        super().__init__("light_pytest_runner")
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.rgb_pub = self.create_publisher(Int32, "/RGBLight", qos)
        self.buzzer_pub = self.create_publisher(Bool, "/Buzzer", qos)

    def spin_for(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_driver(self, timeout: float = DISCOVERY_TIMEOUT) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if (
                self.rgb_pub.get_subscription_count() >= 1
                and self.buzzer_pub.get_subscription_count() >= 1
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def set_effect(self, code: int) -> None:
        self.rgb_pub.publish(Int32(data=code))
        self.spin_for(0.05)

    def set_buzzer(self, on: bool) -> None:
        self.buzzer_pub.publish(Bool(data=on))
        self.spin_for(0.05)

    def all_off(self) -> None:
        # 多发几次，降低串口/DDS 偶发丢帧导致残留的概率
        for _ in range(3):
            self.rgb_pub.publish(Int32(data=EFFECT_OFF))
            self.buzzer_pub.publish(Bool(data=False))
            self.spin_for(0.1)


def _confirm(question: str) -> None:
    if not CONFIRM:
        return
    ans = input(f"\n  >>> {question} (y/n): ").strip().lower()
    assert ans in ("y", "yes"), f"人工确认失败：{question}"


@pytest.fixture(scope="module")
def _ros():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def light(_ros):
    node = LightTester()
    try:
        yield node
    finally:
        node.all_off()
        node.destroy_node()


def test_light_1_driver_ready(light):
    """驱动在线：/RGBLight 与 /Buzzer 均有订阅者。"""
    assert light.wait_driver(), "未发现 /RGBLight、/Buzzer 订阅者：请先启动 Mcnamu_driver_X3"


def test_light_2_effects_sweep(light):
    """依次发特效 1..6，每种停留 HOLD_SEC，最后灭灯。"""
    assert light.wait_driver(), "底盘驱动未就绪"
    light.all_off()
    for code, name in EFFECTS.items():
        print(f"\n  /RGBLight={code} ({name})")
        light.set_effect(code)
        light.spin_for(HOLD_SEC)
        _confirm(f"特效 {code} 是否为「{name}」")
    light.set_effect(EFFECT_OFF)
    light.spin_for(1.0)
    _confirm("车灯是否已完全熄灭")


def test_light_3_off_idempotent(light):
    """重复发 0 不应报错，驱动保持在线。"""
    assert light.wait_driver(), "底盘驱动未就绪"
    light.set_effect(3)
    light.spin_for(1.0)
    for _ in range(2):
        light.set_effect(EFFECT_OFF)
        light.spin_for(0.5)
    assert light.rgb_pub.get_subscription_count() >= 1
    _confirm("车灯是否已熄灭")


def test_light_4_buzzer_pulse(light):
    """蜂鸣器短鸣 0.3 s 后静音。"""
    assert light.wait_driver(), "底盘驱动未就绪"
    light.set_buzzer(True)
    light.spin_for(0.3)
    light.set_buzzer(False)
    light.spin_for(0.5)
    _confirm("蜂鸣器是否短鸣一声且已静音")
