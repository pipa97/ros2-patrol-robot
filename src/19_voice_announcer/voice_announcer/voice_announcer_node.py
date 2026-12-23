#!/usr/bin/env python3
"""ROS 2 Humble node for ROSMASTER X3 PLUS offline voice module (V0.0.2 @ 115200)."""

from __future__ import annotations

import signal
import threading
import time
from typing import Optional, Protocol

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from voice_announcer.protocol import (
    RxDecision,
    TxFrame,
    VoiceAnnouncerConfig,
    VoiceAnnouncerCore,
    format_frame_hex,
)


class SerialPortLike(Protocol):
    """Minimal serial interface for dependency injection in tests."""

    @property
    def in_waiting(self) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    def flush(self) -> None: ...
    def close(self) -> None: ...


class VoiceAnnouncerNode(Node):
    """Drives V0.0.2 voice module TX broadcasts and safety-gated RX events."""

    def __init__(self, serial_factory=None) -> None:
        super().__init__("voice_announcer_node")

        self.declare_parameter("port", "/dev/myvoice")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("tx_cooldown_sec", 1.2)
        self.declare_parameter("rx_mute_after_tx_sec", 0.0)
        self.declare_parameter("max_queue_size", 6)
        self.declare_parameter("edge_dedup", True)
        self.declare_parameter("enable_voice_control", True)
        self.declare_parameter("poll_rate_hz", 20.0)
        self.declare_parameter("reconnect_interval_sec", 5.0)
        self.declare_parameter("speak_topic", "/voice/speak")
        self.declare_parameter("event_topic", "/voice/event")
        self.declare_parameter("safety_state_topic", "/safety/state")
        self.declare_parameter("patrol_status_topic", "/patrol/status")

        self._port = str(self.get_parameter("port").value)
        self._baudrate = int(self.get_parameter("baudrate").value)
        self._poll_rate_hz = max(5.0, float(self.get_parameter("poll_rate_hz").value))
        self._reconnect_interval_sec = max(
            1.0, float(self.get_parameter("reconnect_interval_sec").value)
        )
        speak_topic = str(self.get_parameter("speak_topic").value)
        event_topic = str(self.get_parameter("event_topic").value)
        safety_state_topic = str(self.get_parameter("safety_state_topic").value)
        patrol_status_topic = str(self.get_parameter("patrol_status_topic").value)

        cfg = VoiceAnnouncerConfig(
            tx_cooldown_sec=float(self.get_parameter("tx_cooldown_sec").value),
            rx_mute_after_tx_sec=float(self.get_parameter("rx_mute_after_tx_sec").value),
            max_queue_size=int(self.get_parameter("max_queue_size").value),
            edge_dedup=bool(self.get_parameter("edge_dedup").value),
            enable_voice_control=bool(self.get_parameter("enable_voice_control").value),
        )
        self.core = VoiceAnnouncerCore(cfg)

        self._serial_factory = serial_factory or self._default_serial_factory
        self._serial: Optional[SerialPortLike] = None
        self._lock = threading.Lock()
        self._last_reconnect_attempt_sec = -1e9
        self._serial_warned = False

        # QoS profiles locked by interface contract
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

        self._event_pub = self.create_publisher(String, event_topic, volatile_qos)
        self._speak_sub = self.create_subscription(
            String, speak_topic, self._speak_callback, volatile_qos
        )
        self._safety_sub = self.create_subscription(
            String, safety_state_topic, self._safety_state_callback, safety_qos
        )
        self._patrol_sub = self.create_subscription(
            String, patrol_status_topic, self._patrol_status_callback, volatile_qos
        )

        self._open_serial(time.monotonic())

        self._timer = self.create_timer(1.0 / self._poll_rate_hz, self._timer_callback)
        self.get_logger().info(
            f"voice_announcer_node ready: port={self._port} baud={self._baudrate}, "
            f"tx_cooldown={cfg.tx_cooldown_sec:.2f}s, rx_mute={cfg.rx_mute_after_tx_sec:.2f}s, "
            f"voice_control={cfg.enable_voice_control}"
        )

    @staticmethod
    def _default_serial_factory(port: str, baudrate: int) -> SerialPortLike:
        import serial  # type: ignore

        ser = serial.Serial(port, baudrate, timeout=0.01, write_timeout=0.2)
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        return ser

    def _open_serial(self, now_sec: float) -> bool:
        self._last_reconnect_attempt_sec = now_sec
        try:
            self._serial = self._serial_factory(self._port, self._baudrate)
            self._serial_warned = False
            self.get_logger().info(f"Opened voice UART {self._port} @ {self._baudrate} bps.")
            return True
        except Exception as exc:
            self._serial = None
            if not self._serial_warned:
                self._serial_warned = True
                self.get_logger().warn(
                    f"Voice UART {self._port} unavailable ({exc}); running in degraded silent mode. "
                    "Use patrol_scheduler.enable_buzzer:=true as fallback if needed."
                )
            return False

    def _close_serial_silently(self) -> None:
        ser = self._serial
        self._serial = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _write_tx(self, tx: TxFrame) -> None:
        if self.core.shutting_down:
            return
        if self._serial is None:
            self.get_logger().warn(
                f"Drop TX '{tx.key}' [{format_frame_hex(tx.payload)}]: serial port not open."
            )
            return
        try:
            self._serial.write(tx.payload)
            self._serial.flush()
            self.get_logger().info(
                f"[TX] key={tx.key} frame={format_frame_hex(tx.payload)} text='{tx.speech}'"
            )
        except Exception as exc:
            self.get_logger().warn(f"Voice UART write failed ({exc}); closing port for retry.")
            self._close_serial_silently()

    def _speak_callback(self, msg: String) -> None:
        now_sec = time.monotonic()
        with self._lock:
            decision = self.core.request_speak(msg.data, now_sec)
            if not decision.accepted:
                if decision.reason.startswith("invalid_key"):
                    self.get_logger().warn(f"Rejected /voice/speak '{msg.data}': {decision.reason}")
                else:
                    self.get_logger().debug(f"Ignored /voice/speak '{msg.data}': {decision.reason}")
                return
            if decision.immediate_tx is not None:
                self._write_tx(decision.immediate_tx)

    def _safety_state_callback(self, msg: String) -> None:
        with self._lock:
            prev = self.core.safety_state
            self.core.on_safety_state(msg.data)
            if self.core.safety_state != prev:
                self.get_logger().info(
                    f"/safety/state updated: {prev} -> {self.core.safety_state} "
                    f"(motion_allowed={self.core.is_motion_allowed()})"
                )

    def _patrol_status_callback(self, msg: String) -> None:
        with self._lock:
            prev = self.core.fault_locked
            self.core.on_patrol_status(msg.data)
            if self.core.fault_locked != prev:
                self.get_logger().info(
                    f"Patrol fault_locked updated: {prev} -> {self.core.fault_locked}"
                )

    def _handle_rx_decisions(self, decisions: list[RxDecision]) -> None:
        for d in decisions:
            hex_str = format_frame_hex(d.raw)
            if d.allowed and d.event_name:
                out = String()
                out.data = d.event_name
                self._event_pub.publish(out)
                self.get_logger().info(
                    f"[RX] event={d.event_name} frame={hex_str} text='{d.speech}'"
                )
            else:
                self.get_logger().warn(
                    f"[RX DROPPED] frame={hex_str} reason={d.reason} text='{d.speech}'"
                )

    def _timer_callback(self) -> None:
        now_sec = time.monotonic()
        with self._lock:
            if self.core.shutting_down:
                return

            if self._serial is None:
                if (now_sec - self._last_reconnect_attempt_sec) >= self._reconnect_interval_sec:
                    self._open_serial(now_sec)
            else:
                try:
                    waiting = self._serial.in_waiting
                    if waiting > 0:
                        raw = self._serial.read(waiting)
                        if raw:
                            decisions = self.core.on_rx_bytes(raw, now_sec)
                            self._handle_rx_decisions(decisions)
                except Exception as exc:
                    self.get_logger().warn(f"Voice UART read failed ({exc}); closing port.")
                    self._close_serial_silently()

            for tx in self.core.tick(now_sec):
                self._write_tx(tx)

    def shutdown_silently(self) -> None:
        """Strictly zero-TX shutdown hook: cancel timers and close serial immediately."""
        with self._lock:
            if self.core.shutting_down:
                return
            self.core.begin_shutdown()
            if hasattr(self, "_timer") and self._timer is not None:
                self._timer.cancel()
            self._close_serial_silently()
            if rclpy.ok():
                try:
                    self.get_logger().info("Voice announcer shut down silently (zero TX on exit).")
                except Exception:
                    pass
            else:
                print("[voice_announcer_node] shut down silently (zero TX on exit).", flush=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VoiceAnnouncerNode()

    def _handle_sigterm(signum, frame):  # noqa: ARG001
        raise SystemExit(0)

    prev_sigterm = signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        # Ignore duplicate SIGINT forwarded by ros2 launch while cleaning up
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, prev_sigterm)
        node.shutdown_silently()
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
