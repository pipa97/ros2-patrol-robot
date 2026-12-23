"""X3 PLUS 纯色话题 /RGBColor 硬件自检（需运行 status_indicator color_driver，而非原厂驱动）。

不发布 /cmd_vel，底盘不会运动；结束时强制熄灯。
  python3 -m pytest eval/test_color_hardware.py
  LIGHT_CONFIRM=1 LIGHT_HOLD_SEC=4 python3 -m pytest eval/test_color_hardware.py   # 人工逐色确认
环境变量同 test_light_hardware.py（LIGHT_HOLD_SEC / LIGHT_CONFIRM）。
"""

from __future__ import annotations

import os
import time

import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import ColorRGBA, Int32

HOLD_SEC = float(os.environ.get("LIGHT_HOLD_SEC", "3.0"))
CONFIRM = os.environ.get("LIGHT_CONFIRM", "0") == "1"

COLORS = [
    ("纯红", (1.0, 0.0, 0.0, 1.0)),
    ("纯绿", (0.0, 1.0, 0.0, 1.0)),
    ("纯蓝", (0.0, 0.0, 1.0, 1.0)),
    ("纯黄", (1.0, 1.0, 0.0, 1.0)),
    ("白色", (1.0, 1.0, 1.0, 1.0)),
    ("暗红(alpha=0.2)", (1.0, 0.0, 0.0, 0.2)),
]


class ColorTester(Node):
    def __init__(self) -> None:
        super().__init__("color_pytest_runner")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.color_pub = self.create_publisher(ColorRGBA, "/RGBColor", qos)
        self.rgb_pub = self.create_publisher(Int32, "/RGBLight", qos)

    def spin_for(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_color_sub(self, timeout: float = 10.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.color_pub.get_subscription_count() >= 1:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def set_color(self, r, g, b, a=1.0) -> None:
        self.color_pub.publish(ColorRGBA(r=r, g=g, b=b, a=a))
        self.spin_for(0.05)

    def all_off(self) -> None:
        for _ in range(3):
            self.color_pub.publish(ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0))
            self.rgb_pub.publish(Int32(data=0))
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
def color(_ros):
    node = ColorTester()
    try:
        yield node
    finally:
        node.all_off()
        node.destroy_node()


def test_color_1_driver_ready(color):
    """/RGBColor 有订阅者（status_indicator color_driver 在线）。"""
    assert color.wait_color_sub(), "未发现 /RGBColor 订阅者：请启动 color_driver 并关闭原厂驱动"


def test_color_2_sweep(color):
    """依次显示纯红/绿/蓝/黄/白/暗红，每色停留 HOLD_SEC，最后熄灯。"""
    assert color.wait_color_sub(), "color_driver 未就绪"
    color.all_off()
    for name, rgba in COLORS:
        print(f"\n  /RGBColor {name} {rgba}")
        color.set_color(*rgba)
        color.spin_for(HOLD_SEC)
        _confirm(f"灯带是否为「{name}」")
    color.all_off()
    color.spin_for(0.5)
    _confirm("灯带是否已完全熄灭")


def test_color_3_effect_then_color(color):
    """特效 3(呼吸)后切纯色，应被纯色覆盖；再发特效 0 灭灯。"""
    assert color.wait_color_sub(), "color_driver 未就绪"
    color.rgb_pub.publish(Int32(data=3))
    color.spin_for(HOLD_SEC)
    color.set_color(0.0, 1.0, 0.0)
    color.spin_for(HOLD_SEC)
    _confirm("特效切换为纯绿且不再呼吸")
    color.all_off()
    _confirm("灯带是否已熄灭")
