"""ROS 2 node for on-demand 2D HSV color detection (/vision/detect_color)."""

from __future__ import annotations

from collections import deque
import threading
import time
from typing import Callable, Deque, List, Optional, Sequence, Tuple

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from color_detector.color_core import (
    CANONICAL_COLORS,
    UNKNOWN_COLOR,
    ColorDetectorConfig,
    FrameDetection,
    HsvRange,
    VoteResult,
    check_frame_freshness,
    color_to_voice_key,
    compute_roi_pixels,
    decode_image_to_bgr,
    detect_color_in_bgr,
    draw_debug_overlay,
    format_trigger_message,
    vote_detections,
)


def _as_hsv_tuple(values: Sequence[int], param_name: str) -> Tuple[int, int, int]:
    if len(values) != 3:
        raise ValueError(f"Parameter '{param_name}' must have exactly 3 integers, got {values}")
    return int(values[0]), int(values[1]), int(values[2])


class ColorDetectorNode(Node):
    """Lightweight image-caching node that runs HSV color voting only when triggered."""

    def __init__(
        self,
        clock_fn: Optional[Callable[[], float]] = None,
    ) -> None:
        super().__init__("color_detector_node")
        self._clock_fn = clock_fn or time.monotonic

        # Declare ROS 2 parameters matching config/color_detector.yaml
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("detect_service_name", "/vision/detect_color")
        self.declare_parameter("result_topic", "/vision/color_result")
        self.declare_parameter("debug_image_topic", "/vision/debug_image")
        self.declare_parameter("enable_debug_image", True)
        self.declare_parameter("debug_preview_hz", 5.0)
        self.declare_parameter("enable_voice_announce", False)
        self.declare_parameter("enable_voice_query", False)
        self.declare_parameter("voice_speak_topic", "/voice/speak")
        self.declare_parameter("voice_event_topic", "/voice/event")
        self.declare_parameter("voice_trigger_event", "cmd:query_color")

        self.declare_parameter("sample_frames", 5)
        self.declare_parameter("min_votes", 3)
        self.declare_parameter("sample_timeout_sec", 1.5)
        self.declare_parameter("max_frame_age_sec", 1.0)

        self.declare_parameter("roi_x_min", 0.25)
        self.declare_parameter("roi_x_max", 0.75)
        self.declare_parameter("roi_y_min", 0.25)
        self.declare_parameter("roi_y_max", 0.75)

        self.declare_parameter("min_area_ratio", 0.03)
        self.declare_parameter("morph_kernel_size", 5)

        self.declare_parameter("hsv_red_low1", [0, 100, 70])
        self.declare_parameter("hsv_red_high1", [10, 255, 255])
        self.declare_parameter("hsv_red_low2", [165, 100, 70])
        self.declare_parameter("hsv_red_high2", [179, 255, 255])
        self.declare_parameter("hsv_yellow_low", [18, 90, 80])
        self.declare_parameter("hsv_yellow_high", [35, 255, 255])
        self.declare_parameter("hsv_green_low", [38, 70, 60])
        self.declare_parameter("hsv_green_high", [85, 255, 255])
        self.declare_parameter("hsv_blue_low", [95, 80, 60])
        self.declare_parameter("hsv_blue_high", [130, 255, 255])

        self._image_topic = str(self.get_parameter("image_topic").value)
        self._detect_service_name = str(self.get_parameter("detect_service_name").value)
        self._result_topic = str(self.get_parameter("result_topic").value)
        self._debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self._enable_debug_image = bool(self.get_parameter("enable_debug_image").value)
        self._debug_preview_hz = max(0.0, float(self.get_parameter("debug_preview_hz").value))
        self._enable_voice_announce = bool(self.get_parameter("enable_voice_announce").value)
        self._enable_voice_query = bool(self.get_parameter("enable_voice_query").value)
        self._voice_speak_topic = str(self.get_parameter("voice_speak_topic").value)
        self._voice_event_topic = str(self.get_parameter("voice_event_topic").value)
        self._voice_trigger_event = str(self.get_parameter("voice_trigger_event").value).strip()
        self._sample_timeout_sec = max(0.05, float(self.get_parameter("sample_timeout_sec").value))

        self.config = self._load_config()
        self.config.validate()

        # Thread-safe lightweight frame cache (no OpenCV work in image callback)
        self._frame_lock = threading.Lock()
        self._frame_cond = threading.Condition(self._frame_lock)
        self._frame_buffer: Deque[Tuple[int, float, Image]] = deque(
            maxlen=max(self.config.sample_frames * 2, 10)
        )
        self._frame_seq = 0
        self._last_vote: Optional[VoteResult] = None
        self._last_det: Optional[FrameDetection] = None
        self._last_vote_time: float = -1e9
        self._last_preview_seq: int = -1

        # Separate callback groups so service waiting does not block image subscription
        self._sub_cb_group = MutuallyExclusiveCallbackGroup()
        self._srv_cb_group = MutuallyExclusiveCallbackGroup()

        self._image_sub = self.create_subscription(
            Image,
            self._image_topic,
            self._image_callback,
            qos_profile_sensor_data,
            callback_group=self._sub_cb_group,
        )

        result_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._result_pub = self.create_publisher(String, self._result_topic, result_qos)
        self._voice_speak_pub = self.create_publisher(String, self._voice_speak_topic, result_qos)

        self._voice_event_sub = self.create_subscription(
            String,
            self._voice_event_topic,
            self._voice_event_callback,
            result_qos,
            callback_group=self._srv_cb_group,
        )

        debug_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._debug_pub = self.create_publisher(Image, self._debug_image_topic, debug_qos)

        self._detect_srv = self.create_service(
            Trigger,
            self._detect_service_name,
            self._handle_detect_color,
            callback_group=self._srv_cb_group,
        )

        self._preview_timer = None
        if self._enable_debug_image and self._debug_preview_hz > 0.0:
            self._preview_timer = self.create_timer(
                1.0 / self._debug_preview_hz,
                self._debug_preview_callback,
                callback_group=self._sub_cb_group,
            )

        self.get_logger().info(
            f"color_detector_node ready: image='{self._image_topic}', "
            f"service='{self._detect_service_name}', "
            f"samples={self.config.sample_frames}, min_votes={self.config.min_votes}, "
            f"debug_image={self._enable_debug_image}, "
            f"voice_announce={self._enable_voice_announce}, "
            f"voice_query={self._enable_voice_query}"
        )

    def _load_config(self) -> ColorDetectorConfig:
        hsv_ranges = {
            "red": [
                HsvRange(
                    _as_hsv_tuple(self.get_parameter("hsv_red_low1").value, "hsv_red_low1"),
                    _as_hsv_tuple(self.get_parameter("hsv_red_high1").value, "hsv_red_high1"),
                ),
                HsvRange(
                    _as_hsv_tuple(self.get_parameter("hsv_red_low2").value, "hsv_red_low2"),
                    _as_hsv_tuple(self.get_parameter("hsv_red_high2").value, "hsv_red_high2"),
                ),
            ],
            "yellow": [
                HsvRange(
                    _as_hsv_tuple(self.get_parameter("hsv_yellow_low").value, "hsv_yellow_low"),
                    _as_hsv_tuple(self.get_parameter("hsv_yellow_high").value, "hsv_yellow_high"),
                )
            ],
            "green": [
                HsvRange(
                    _as_hsv_tuple(self.get_parameter("hsv_green_low").value, "hsv_green_low"),
                    _as_hsv_tuple(self.get_parameter("hsv_green_high").value, "hsv_green_high"),
                )
            ],
            "blue": [
                HsvRange(
                    _as_hsv_tuple(self.get_parameter("hsv_blue_low").value, "hsv_blue_low"),
                    _as_hsv_tuple(self.get_parameter("hsv_blue_high").value, "hsv_blue_high"),
                )
            ],
        }
        return ColorDetectorConfig(
            roi_x_min=float(self.get_parameter("roi_x_min").value),
            roi_x_max=float(self.get_parameter("roi_x_max").value),
            roi_y_min=float(self.get_parameter("roi_y_min").value),
            roi_y_max=float(self.get_parameter("roi_y_max").value),
            min_area_ratio=float(self.get_parameter("min_area_ratio").value),
            morph_kernel_size=int(self.get_parameter("morph_kernel_size").value),
            sample_frames=int(self.get_parameter("sample_frames").value),
            min_votes=int(self.get_parameter("min_votes").value),
            max_frame_age_sec=float(self.get_parameter("max_frame_age_sec").value),
            hsv_ranges=hsv_ranges,
        )

    def _image_callback(self, msg: Image) -> None:
        now = self._clock_fn()
        with self._frame_cond:
            self._frame_seq += 1
            self._frame_buffer.append((self._frame_seq, now, msg))
            self._frame_cond.notify_all()

    def _collect_fresh_frames(self, now_sec: float) -> Tuple[List[Image], str]:
        """Collect up to sample_frames fresh images, waiting briefly for live frames if needed."""
        target = self.config.sample_frames
        max_age = self.config.max_frame_age_sec

        with self._frame_cond:
            latest_stamp = self._frame_buffer[-1][1] if self._frame_buffer else None
            fresh_ok, reason = check_frame_freshness(latest_stamp, now_sec, max_age)
            if not fresh_ok:
                return [], reason

            # If we already have enough fresh frames in buffer, check whether we should wait
            # briefly for new frames or use the fresh sliding window.
            start_seq = self._frame_seq
            deadline = self._clock_fn() + self._sample_timeout_sec
            while True:
                cur_now = self._clock_fn()
                fresh_entries = [
                    (seq, stamp, img)
                    for (seq, stamp, img) in self._frame_buffer
                    if (cur_now - stamp) <= max_age
                ]
                new_entries = [e for e in fresh_entries if e[0] > start_seq]
                if len(new_entries) >= target:
                    return [e[2] for e in new_entries[-target:]], "ok"

                remaining = deadline - cur_now
                if remaining <= 0.0:
                    if fresh_entries:
                        return [e[2] for e in fresh_entries[-target:]], "ok"
                    return [], "stale_frame"

                # Wait for incoming frames; if running on a single-threaded executor,
                # cap wait cleanly when buffer already has target fresh frames.
                if len(fresh_entries) >= target:
                    self._frame_cond.wait(timeout=min(remaining, 0.05))
                    if self._frame_seq == start_seq:
                        return [e[2] for e in fresh_entries[-target:]], "ok"
                else:
                    self._frame_cond.wait(timeout=min(remaining, 0.1))

    def _publish_result(self, message: str) -> None:
        msg = String()
        msg.data = message
        self._result_pub.publish(msg)

    def _publish_voice_for_vote(self, vote: VoteResult, style: str, enabled: bool) -> None:
        if not enabled or not vote.success:
            return
        voice_key = color_to_voice_key(vote.color, style=style)
        if not voice_key:
            return
        msg = String()
        msg.data = voice_key
        self._voice_speak_pub.publish(msg)
        self.get_logger().info(f"Published voice speak key '{voice_key}' -> {self._voice_speak_topic}")

    def _voice_event_callback(self, msg: String) -> None:
        if not self._enable_voice_query:
            return
        event = msg.data.strip()
        if event != self._voice_trigger_event:
            return
        self.get_logger().info(f"Received voice trigger '{event}', running color detection...")
        self._run_detection(voice_style="answer", speak_enabled=self._enable_voice_query)

    def _publish_debug_image(
        self,
        bgr,
        source_msg: Image,
        detection: Optional[FrameDetection],
        vote_result: Optional[VoteResult],
        roi_box: Optional[Tuple[int, int, int, int]] = None,
    ) -> None:
        if not self._enable_debug_image:
            return
        overlay = draw_debug_overlay(bgr, detection, vote_result, roi_box=roi_box)
        out = Image()
        out.header = source_msg.header
        out.height, out.width = overlay.shape[:2]
        out.encoding = "bgr8"
        out.is_bigendian = 0
        out.step = out.width * 3
        out.data = overlay.tobytes()
        self._debug_pub.publish(out)

    def _debug_preview_callback(self) -> None:
        """Low-rate live ROI preview on /vision/debug_image only when a subscriber is attached."""
        if not self._enable_debug_image or self._debug_pub.get_subscription_count() == 0:
            return
        with self._frame_lock:
            if not self._frame_buffer:
                return
            seq, _stamp, img_msg = self._frame_buffer[-1]
            if seq == self._last_preview_seq:
                return
            self._last_preview_seq = seq
            last_det = self._last_det
            last_vote = self._last_vote
            last_vote_time = self._last_vote_time

        try:
            bgr = decode_image_to_bgr(
                data=img_msg.data,
                width=int(img_msg.width),
                height=int(img_msg.height),
                encoding=str(img_msg.encoding),
                step=int(img_msg.step),
            )
        except ValueError:
            return

        h, w = bgr.shape[:2]
        roi_box = compute_roi_pixels(w, h, self.config)
        # Keep the last service detection overlay visible for 3.0s on the live preview
        if (self._clock_fn() - last_vote_time) <= 3.0 and last_vote is not None:
            self._publish_debug_image(bgr, img_msg, last_det, last_vote, roi_box=roi_box)
        else:
            self._publish_debug_image(bgr, img_msg, None, None, roi_box=roi_box)

    def _run_detection(
        self,
        voice_style: str = "detected",
        speak_enabled: bool = False,
    ) -> Tuple[VoteResult, str]:
        now = self._clock_fn()
        frames, reason = self._collect_fresh_frames(now)

        if not frames:
            fail = VoteResult(
                success=False,
                color=UNKNOWN_COLOR,
                ratio=0.0,
                votes=0,
                total_frames=0,
                reason=reason,
                ratios={c: 0.0 for c in CANONICAL_COLORS},
            )
            msg_text = format_trigger_message(fail)
            self._publish_result(msg_text)
            self.get_logger().warn(f"detect_color failed: {msg_text}")
            return fail, msg_text

        detections: List[FrameDetection] = []
        last_bgr = None
        last_img_msg = frames[-1]
        last_det: Optional[FrameDetection] = None

        for img_msg in frames:
            try:
                bgr = decode_image_to_bgr(
                    data=img_msg.data,
                    width=int(img_msg.width),
                    height=int(img_msg.height),
                    encoding=str(img_msg.encoding),
                    step=int(img_msg.step),
                )
                det = detect_color_in_bgr(bgr, self.config)
            except ValueError as exc:
                self.get_logger().warn(f"Skipping invalid image frame: {exc}")
                continue
            detections.append(det)
            last_bgr = bgr
            last_img_msg = img_msg
            last_det = det

        if not detections:
            fail = VoteResult(
                success=False,
                color=UNKNOWN_COLOR,
                ratio=0.0,
                votes=0,
                total_frames=len(frames),
                reason="decode_error",
                ratios={c: 0.0 for c in CANONICAL_COLORS},
            )
            msg_text = format_trigger_message(fail)
            self._publish_result(msg_text)
            self.get_logger().warn(f"detect_color decode failed: {msg_text}")
            return fail, msg_text

        vote = vote_detections(detections, self.config)
        msg_text = format_trigger_message(vote)
        with self._frame_lock:
            self._last_vote = vote
            self._last_det = last_det
            self._last_vote_time = self._clock_fn()
        self._publish_result(msg_text)
        if last_bgr is not None:
            self._publish_debug_image(last_bgr, last_img_msg, last_det, vote)
        self._publish_voice_for_vote(vote, style=voice_style, enabled=speak_enabled)

        ratios_str = " ".join(f"{c}={vote.ratios.get(c, 0.0):.3f}" for c in CANONICAL_COLORS)
        self.get_logger().info(
            f"detect_color -> success={vote.success} '{msg_text}' ({ratios_str})"
        )
        return vote, msg_text

    def _handle_detect_color(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        vote, msg_text = self._run_detection(
            voice_style="detected",
            speak_enabled=self._enable_voice_announce,
        )
        response.success = vote.success
        response.message = msg_text
        return response


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = ColorDetectorNode()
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
