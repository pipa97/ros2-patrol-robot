"""纯逻辑：ColorRGBA(0..1) -> STM32 RGB 字节(0..255)。不依赖 ROS，可在宿主机直接 pytest。"""

from __future__ import annotations

from typing import Tuple

ALL_LEDS = 0xFF


def _to_byte(v: float) -> int:
    """0..1 浮点转 0..255 整数；越界截断，NaN 视为 0。"""
    if v != v:  # NaN
        return 0
    v = max(0.0, min(1.0, float(v)))
    return int(round(v * 255))


def rgba_to_rgb255(r: float, g: float, b: float, a: float = 1.0) -> Tuple[int, int, int]:
    """alpha 作为整体亮度系数（灯带无独立 alpha 通道）。"""
    if a != a:
        a = 1.0
    a = max(0.0, min(1.0, float(a)))
    return _to_byte(r * a), _to_byte(g * a), _to_byte(b * a)
