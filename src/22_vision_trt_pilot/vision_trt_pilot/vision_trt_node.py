"""Standalone ROS 2 node for pure-TensorRT on-demand inspection (/vision/test_inspect)."""

from __future__ import annotations

from collections import deque
import os
import threading
import time
from typing import Deque, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from vision_trt_pilot.trt_core import (
    InferenceResult,
    TrtYolo11Engine,
    append_perf_csv,
    assert_no_pytorch_loaded,
    decode_image_msg_to_bgr,
    draw_detections,
    format_vote_message,
    label_to_voice_key,
    parse_voice_label_map,
    vote_inference_results,
)


def _bgr_to_image_msg(bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height = int(bgr.shape[0])
    msg.width = int(bgr.shape[1])
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = int(bgr.shape[1] * 3)
    msg.data = np.ascontiguousarray(bgr, dtype=np.uint8).tobytes()
    return msg


class VisionTrtPilotNode(Node):
    """Caches latest camera frame with zero idle GPU work; runs TensorRT only on service call."""

    def __init__(self) -> None:
        super().__init__("vision_trt_pilot_node")
        assert_no_pytorch_loaded()

        self.declare_parameter("engine_path", "~/models/coin/best_fp16.engine")
        self.declare_parameter("class_names", ["wujiao", "yijiao", "yiyuan"])
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("inspect_service_name", "/vision/test_inspect")
        self.declare_parameter("debug_image_topic", "/vision/trt_debug_image")
        self.declare_parameter("enable_debug_image", False)
        self.declare_parameter("enable_voice_announce", False)
        self.declare_parameter("voice_speak_topic", "/voice/speak")
        self.declare_parameter("voice_label_map", [""])
        self.declare_parameter("enable_perf_log", False)
        self.declare_parameter("perf_log_path", "/tmp/vision_trt_perf.csv")
        self.declare_parameter("save_snapshot_path", "/tmp/vision_test.jpg")
        self.declare_parameter("max_frame_age_sec", 1.0)
        self.declare_parameter("sample_frames", 1)
        self.declare_parameter("min_votes", 1)
        self.declare_parameter("sample_timeout_sec", 1.5)
        self.declare_parameter("conf_thres", 0.45)
        self.declare_parameter("iou_thres", 0.50)
        self.declare_parameter("agnostic_nms", True)
        self.declare_parameter("max_det", 50)
        self.declare_parameter("warmup_runs", 3)

        engine_path = str(self.get_parameter("engine_path").value)
        class_names: Sequence[str] = list(self.get_parameter("class_names").value)
        self._image_topic = str(self.get_parameter("image_topic").value)
        self._service_name = str(self.get_parameter("inspect_service_name").value)
        self._debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self._enable_debug_image = bool(self.get_parameter("enable_debug_image").value)
        self._enable_voice_announce = bool(self.get_parameter("enable_voice_announce").value)
        self._voice_speak_topic = str(self.get_parameter("voice_speak_topic").value)
        self._voice_map = parse_voice_label_map(list(self.get_parameter("voice_label_map").value))
        self._enable_perf_log = bool(self.get_parameter("enable_perf_log").value)
        self._perf_log_path = str(self.get_parameter("perf_log_path").value)
        self._save_snapshot_path = str(self.get_parameter("save_snapshot_path").value)
        self._max_frame_age_sec = max(0.05, float(self.get_parameter("max_frame_age_sec").value))
        self._sample_frames = max(1, int(self.get_parameter("sample_frames").value))
        self._min_votes = max(1, min(self._sample_frames, int(self.get_parameter("min_votes").value)))
        self._sample_timeout_sec = max(0.05, float(self.get_parameter("sample_timeout_sec").value))

        self._engine = TrtYolo11Engine(
            engine_path=engine_path,
            class_names=class_names,
            conf_thres=float(self.get_parameter("conf_thres").value),
            iou_thres=float(self.get_parameter("iou_thres").value),
            agnostic_nms=bool(self.get_parameter("agnostic_nms").value),
            max_det=int(self.get_parameter("max_det").value),
        )
        warmup_runs = int(self.get_parameter("warmup_runs").value)
        if warmup_runs > 0:
            self._engine.warmup(runs=warmup_runs)

        self._frame_lock = threading.Lock()
        self._frame_cond = threading.Condition(self._frame_lock)
        self._infer_lock = threading.Lock()
        self._frame_seq = 0
        self._frame_buffer: Deque[Tuple[int, float, Image]] = deque(
            maxlen=max(self._sample_frames * 2, 10)
        )

        self._sub_cb_group = MutuallyExclusiveCallbackGroup()
        self._srv_cb_group = MutuallyExclusiveCallbackGroup()

        self._sub = self.create_subscription(
            Image,
            self._image_topic,
            self._on_image,
            qos_profile_sensor_data,
            callback_group=self._sub_cb_group,
        )

        debug_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1,
        )
        self._debug_pub = self.create_publisher(Image, self._debug_image_topic, debug_qos)

        voice_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self._voice_pub = self.create_publisher(String, self._voice_speak_topic, voice_qos)

        self._srv = self.create_service(
            Trigger,
            self._service_name,
            self._on_inspect,
            callback_group=self._srv_cb_group,
        )

        assert_no_pytorch_loaded()
        self.get_logger().info(
            f"vision_trt_pilot ready | trt={self._engine.trt_version} "
            f"engine={self._engine.engine_path} "
            f"out={self._engine.primary_output_shape} "
            f"classes={self._engine.class_names} "
            f"sub={self._image_topic} srv={self._service_name} "
            f"vote={self._min_votes}/{self._sample_frames} "
            f"voice={self._enable_voice_announce}({len(self._voice_map)} keys) "
            f"debug_pub={self._enable_debug_image} perf_log={self._enable_perf_log} (no torch)"
        )

    def _on_image(self, msg: Image) -> None:
        # Zero-inference callback: only store latest frame reference + monotonic arrival time
        now = time.monotonic()
        with self._frame_cond:
            self._frame_seq += 1
            self._frame_buffer.append((self._frame_seq, now, msg))
            self._frame_cond.notify_all()

    def _collect_frames(self) -> Tuple[List[Tuple[float, Image]], str]:
        """Collect 1 latest frame (default) or sample_frames fresh frames for majority voting."""
        if self._sample_frames <= 1:
            with self._frame_lock:
                if not self._frame_buffer:
                    return [], f"no frame received on {self._image_topic}"
                _, ts, msg = self._frame_buffer[-1]
            age = time.monotonic() - ts
            if age > self._max_frame_age_sec:
                return [], f"stale frame age={age:.2f}s > {self._max_frame_age_sec:.2f}s"
            return [(ts, msg)], ""

        collected: List[Tuple[float, Image]] = []
        deadline = time.monotonic() + self._sample_timeout_sec
        with self._frame_cond:
            last_seq = self._frame_seq
            while len(collected) < self._sample_frames:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                fresh = [item for item in self._frame_buffer if item[0] > last_seq]
                if not fresh:
                    self._frame_cond.wait(timeout=remaining)
                    continue
                for seq, ts, msg in fresh:
                    last_seq = seq
                    if (time.monotonic() - ts) <= self._max_frame_age_sec:
                        collected.append((ts, msg))
                        if len(collected) >= self._sample_frames:
                            break

        if len(collected) < self._min_votes:
            return [], (
                f"insufficient fresh frames collected={len(collected)} < min_votes={self._min_votes} "
                f"(timeout={self._sample_timeout_sec:.2f}s)"
            )
        return collected, ""

    def _on_inspect(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        frames, err = self._collect_frames()
        if err:
            response.success = False
            response.message = err
            self.get_logger().warn(response.message)
            return response

        results: List[InferenceResult] = []
        last_bgr: Optional[np.ndarray] = None
        last_header = None
        last_age = 0.0
        try:
            for ts, msg in frames:
                bgr = decode_image_msg_to_bgr(msg.encoding, msg.height, msg.width, msg.step, msg.data)
                with self._infer_lock:
                    results.append(self._engine.detect_bgr(bgr))
                last_bgr = bgr
                last_header = msg.header
                last_age = time.monotonic() - ts
        except Exception as exc:
            response.success = False
            response.message = f"inference error: {exc}"
            self.get_logger().error(response.message)
            return response

        vote = vote_inference_results(results, min_votes=self._min_votes)
        result = vote.last_result
        message = format_vote_message(vote)
        assert last_bgr is not None and last_header is not None
        vis = draw_detections(last_bgr, result)

        if self._save_snapshot_path:
            try:
                snap_dir = os.path.dirname(os.path.expanduser(self._save_snapshot_path))
                if snap_dir:
                    os.makedirs(snap_dir, exist_ok=True)
                cv2.imwrite(os.path.expanduser(self._save_snapshot_path), vis)
            except Exception as exc:
                self.get_logger().warn(f"failed to save snapshot to {self._save_snapshot_path}: {exc}")

        if self._enable_debug_image and self._debug_pub.get_subscription_count() > 0:
            self._debug_pub.publish(_bgr_to_image_msg(vis, last_header))

        response.success = vote.success
        response.message = message
        if self._enable_voice_announce and vote.success:
            voice_key = label_to_voice_key(vote.label, self._voice_map)
            if voice_key:
                msg_out = String()
                msg_out.data = voice_key
                self._voice_pub.publish(msg_out)
                self.get_logger().info(f"[voice] published '{voice_key}' -> {self._voice_speak_topic}")
        if self._enable_perf_log and self._perf_log_path:
            try:
                append_perf_csv(
                    self._perf_log_path,
                    result=result,
                    frame_age_s=last_age,
                    success=response.success,
                )
            except Exception as exc:
                self.get_logger().warn(f"failed to append perf log to {self._perf_log_path}: {exc}")
        self.get_logger().info(
            f"[inspect] success={response.success} {message} "
            f"(pre={result.pre_ms:.1f}ms post={result.post_ms:.1f}ms age={last_age:.2f}s)"
        )
        return response

    def destroy_node(self) -> bool:
        try:
            self._engine.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionTrtPilotNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
