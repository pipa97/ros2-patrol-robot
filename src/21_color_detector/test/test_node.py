"""ROS 2 node-level integration tests for ColorDetectorNode (auto-skipped if rclpy absent)."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from color_detector.color_detector_node import ColorDetectorNode


def _make_rgb_image_msg(rgb: tuple[int, int, int], width: int = 80, height: int = 80) -> Image:
    arr = np.full((height, width, 3), rgb, dtype=np.uint8)
    msg = Image()
    msg.height = height
    msg.width = width
    msg.encoding = "rgb8"
    msg.is_bigendian = 0
    msg.step = width * 3
    msg.data = arr.tobytes()
    return msg


def _call_trigger(client, timeout_sec: float = 3.0):
    future = client.call_async(Trigger.Request())
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline and not future.done():
        time.sleep(0.02)
    assert future.done(), "Timed out waiting for /vision/detect_color response"
    return future.result()


def test_node_detect_color_no_image_fresh_and_stale():
    rclpy.init()
    now_box = [100.0]
    detector = None
    helper = None
    executor = MultiThreadedExecutor(num_threads=3)
    stop_event = threading.Event()
    spin_thread = None

    try:
        detector = ColorDetectorNode(clock_fn=lambda: now_box[0])
        helper = Node("color_detector_test_helper")

        img_pub = helper.create_publisher(
            Image, "/camera/color/image_raw", qos_profile_sensor_data
        )
        results: list[str] = []
        debug_imgs: list[Image] = []

        helper.create_subscription(
            String,
            "/vision/color_result",
            lambda m: results.append(m.data),
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        helper.create_subscription(
            Image,
            "/vision/debug_image",
            lambda m: debug_imgs.append(m),
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            ),
        )
        client = helper.create_client(Trigger, "/vision/detect_color")

        executor.add_node(detector)
        executor.add_node(helper)
        spin_thread = threading.Thread(
            target=lambda: _spin_loop(executor, stop_event), daemon=True
        )
        spin_thread.start()

        assert client.wait_for_service(timeout_sec=2.0)

        # 1. No image yet -> success=False, reason=no_image
        resp_empty = _call_trigger(client)
        assert resp_empty.success is False
        assert resp_empty.message.startswith("unknown ")
        assert "no_image" in resp_empty.message

        # 2. Publish 5 fresh pure-red rgb8 frames -> success=True, color=red
        red_msg = _make_rgb_image_msg((255, 0, 0))
        for _ in range(5):
            img_pub.publish(red_msg)
            time.sleep(0.03)

        resp_red = _call_trigger(client)
        assert resp_red.success is True
        assert resp_red.message.startswith("red ")
        assert "votes=5/5" in resp_red.message

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and (len(results) < 2 or len(debug_imgs) < 1):
            time.sleep(0.02)
        assert results[-1] == resp_red.message
        assert len(debug_imgs) >= 1
        assert debug_imgs[-1].encoding == "bgr8"

        # 3. Advance clock beyond max_frame_age_sec -> stale_frame rejection
        now_box[0] += 5.0
        resp_stale = _call_trigger(client)
        assert resp_stale.success is False
        assert "stale_frame" in resp_stale.message
    finally:
        stop_event.set()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        executor.shutdown()
        if detector is not None:
            detector.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _spin_loop(executor: MultiThreadedExecutor, stop_event: threading.Event) -> None:
    while not stop_event.is_set() and rclpy.ok():
        executor.spin_once(timeout_sec=0.05)


def test_node_voice_announce_and_voice_query_event():
    rclpy.init()
    now_box = [200.0]
    detector = None
    helper = None
    executor = MultiThreadedExecutor(num_threads=3)
    stop_event = threading.Event()
    spin_thread = None

    try:
        from rclpy.parameter import Parameter

        detector = ColorDetectorNode(clock_fn=lambda: now_box[0])
        detector.set_parameters(
            [
                Parameter("enable_voice_announce", Parameter.Type.BOOL, True),
                Parameter("enable_voice_query", Parameter.Type.BOOL, True),
            ]
        )
        detector._enable_voice_announce = True
        detector._enable_voice_query = True

        helper = Node("color_voice_test_helper")
        volatile_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        img_pub = helper.create_publisher(
            Image, "/camera/color/image_raw", qos_profile_sensor_data
        )
        voice_event_pub = helper.create_publisher(String, "/voice/event", volatile_qos)
        spoken: list[str] = []
        helper.create_subscription(
            String, "/voice/speak", lambda m: spoken.append(m.data), volatile_qos
        )
        client = helper.create_client(Trigger, "/vision/detect_color")

        executor.add_node(detector)
        executor.add_node(helper)
        spin_thread = threading.Thread(
            target=lambda: _spin_loop(executor, stop_event), daemon=True
        )
        spin_thread.start()

        assert client.wait_for_service(timeout_sec=2.0)

        blue_msg = _make_rgb_image_msg((0, 0, 255))
        for _ in range(5):
            img_pub.publish(blue_msg)
            time.sleep(0.03)

        # 1. Service call announces detected_blue
        resp = _call_trigger(client)
        assert resp.success is True
        assert resp.message.startswith("blue ")

        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and "detected_blue" not in spoken:
            time.sleep(0.02)
        assert "detected_blue" in spoken

        # 2. Voice query event ("cmd:query_color") answers color_blue ("这是蓝色")
        ev = String()
        ev.data = "cmd:query_color"
        voice_event_pub.publish(ev)

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and "color_blue" not in spoken:
            time.sleep(0.02)
        assert "color_blue" in spoken

        # 3. Patrol-safe split mode: announce=False, query=True
        spoken.clear()
        detector._enable_voice_announce = False
        detector._enable_voice_query = True
        resp2 = _call_trigger(client)
        assert resp2.success is True
        time.sleep(0.15)
        assert "detected_blue" not in spoken

        voice_event_pub.publish(ev)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and "color_blue" not in spoken:
            time.sleep(0.02)
        assert "color_blue" in spoken
    finally:
        stop_event.set()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        executor.shutdown()
        if detector is not None:
            detector.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
