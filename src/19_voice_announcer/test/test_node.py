"""ROS 2 node-level tests for VoiceAnnouncerNode using an in-memory fake serial port."""

import time

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from voice_announcer.protocol import pack_frame
from voice_announcer.voice_announcer_node import VoiceAnnouncerNode


class FakeSerial:
    def __init__(self) -> None:
        self.writes: list[bytes] = []
        self.rx_buffer = bytearray()
        self.closed = False

    @property
    def in_waiting(self) -> int:
        return len(self.rx_buffer)

    def read(self, size: int = 1) -> bytes:
        chunk = bytes(self.rx_buffer[:size])
        del self.rx_buffer[:size]
        return chunk

    def write(self, data: bytes) -> int:
        if self.closed:
            raise RuntimeError("serial already closed")
        self.writes.append(bytes(data))
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.closed = True


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_sec: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return predicate()


def test_node_transient_local_whitelist_speak_and_silent_shutdown():
    rclpy.init()
    fake = FakeSerial()
    helper = None
    voice_node = None
    executor = SingleThreadedExecutor()

    try:
        # 1. Publish TRANSIENT_LOCAL /safety/state BEFORE voice_node starts
        helper = Node("voice_test_helper")
        safety_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        volatile_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        safety_pub = helper.create_publisher(String, "/safety/state", safety_qos)
        patrol_pub = helper.create_publisher(String, "/patrol/status", volatile_qos)
        speak_pub = helper.create_publisher(String, "/voice/speak", volatile_qos)
        events: list[str] = []
        helper.create_subscription(
            String, "/voice/event", lambda m: events.append(m.data), volatile_qos
        )

        msg = String()
        msg.data = "DRIFT_HOLD"
        safety_pub.publish(msg)
        executor.add_node(helper)
        _spin_until(executor, lambda: False, timeout_sec=0.15)

        # 2. Start voice_node late: must catch DRIFT_HOLD via TRANSIENT_LOCAL
        voice_node = VoiceAnnouncerNode(serial_factory=lambda port, baud: fake)
        executor.add_node(voice_node)

        assert _spin_until(
            executor, lambda: voice_node.core.safety_state == "DRIFT_HOLD", timeout_sec=1.5
        )

        # 3. Motion RX frame in DRIFT_HOLD must be blocked; wakeup still reports
        fake.rx_buffer.extend(pack_frame(0x00, 0x13) + pack_frame(0x03, 0x00))
        assert _spin_until(executor, lambda: "wakeup" in events, timeout_sec=1.5)
        assert "cmd:go_p1" not in events

        # 4. Switch to NORMAL + FAULT_LOCKED -> still blocked
        msg.data = "NORMAL"
        safety_pub.publish(msg)
        pmsg = String()
        pmsg.data = "state=FAULT_LOCKED wp=[1/4:wp_1_right] fault=stuck_timeout"
        patrol_pub.publish(pmsg)
        assert _spin_until(
            executor,
            lambda: voice_node.core.safety_state == "NORMAL" and voice_node.core.fault_locked,
            timeout_sec=1.5,
        )
        fake.rx_buffer.extend(pack_frame(0x00, 0x13))
        _spin_until(executor, lambda: False, timeout_sec=0.25)
        assert "cmd:go_p1" not in events

        # 5. Clear FAULT_LOCKED -> NORMAL allows motion RX
        pmsg.data = "state=NAVIGATING wp=[1/4:wp_1_right] fault=none"
        patrol_pub.publish(pmsg)
        assert _spin_until(executor, lambda: not voice_node.core.fault_locked, timeout_sec=1.5)
        fake.rx_buffer.extend(pack_frame(0x00, 0x13))
        assert _spin_until(executor, lambda: "cmd:go_p1" in events, timeout_sec=1.5)

        # 6. /voice/speak valid + invalid + duplicate edge
        s1 = String()
        s1.data = "startup_ready"
        speak_pub.publish(s1)
        assert _spin_until(executor, lambda: len(fake.writes) == 1, timeout_sec=1.5)
        assert fake.writes[0] == pack_frame(0xFF, 0x58)

        s_bad = String()
        s_bad.data = "bad_key_should_drop"
        speak_pub.publish(s_bad)
        s_dup = String()
        s_dup.data = "startup_ready"
        speak_pub.publish(s_dup)
        _spin_until(executor, lambda: False, timeout_sec=0.2)
        assert len(fake.writes) == 1

        # 7. Shutdown must close serial silently with zero extra writes
        writes_before_shutdown = len(fake.writes)
        voice_node.shutdown_silently()
        assert fake.closed is True
        assert len(fake.writes) == writes_before_shutdown
    finally:
        if voice_node is not None:
            voice_node.shutdown_silently()
            voice_node.destroy_node()
        if helper is not None:
            helper.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_node_degrades_gracefully_when_serial_missing():
    rclpy.init()
    node = None
    try:
        def failing_factory(port, baud):
            raise OSError("No such device")

        node = VoiceAnnouncerNode(serial_factory=failing_factory)
        assert node._serial is None
        node.shutdown_silently()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
