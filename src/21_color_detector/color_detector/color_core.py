"""Pure-Python/OpenCV 2D HSV color detection core with multi-frame voting and debug rendering.

Zero ROS 2 (rclpy) dependencies so all algorithm logic can be unit-tested offline via pytest.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

CANONICAL_COLORS: Tuple[str, ...] = ("red", "green", "blue", "yellow")
UNKNOWN_COLOR = "unknown"

COLOR_BGR_DRAW: Dict[str, Tuple[int, int, int]] = {
    "red": (0, 0, 255),
    "green": (0, 220, 0),
    "blue": (255, 120, 0),
    "yellow": (0, 230, 255),
    "unknown": (180, 180, 180),
}


@dataclass(frozen=True)
class HsvRange:
    """Inclusive OpenCV HSV range (H: 0..179, S: 0..255, V: 0..255)."""

    low: Tuple[int, int, int]
    high: Tuple[int, int, int]

    def validate(self) -> None:
        if len(self.low) != 3 or len(self.high) != 3:
            raise ValueError("HSV range bounds must have length 3")
        bounds = ((0, 179), (0, 255), (0, 255))
        for idx, (lo, hi) in enumerate(zip(self.low, self.high)):
            min_v, max_v = bounds[idx]
            if not (min_v <= lo <= hi <= max_v):
                raise ValueError(
                    f"Invalid HSV bound at channel {idx}: low={lo}, high={hi}, allowed=[{min_v}, {max_v}]"
                )


def default_hsv_ranges() -> Dict[str, List[HsvRange]]:
    """Default indoor HSV ranges with mandatory dual-band red wrap-around around H=0/179."""
    return {
        "red": [
            HsvRange((0, 100, 70), (10, 255, 255)),
            HsvRange((165, 100, 70), (179, 255, 255)),
        ],
        "yellow": [HsvRange((18, 90, 80), (35, 255, 255))],
        "green": [HsvRange((38, 70, 60), (85, 255, 255))],
        "blue": [HsvRange((95, 80, 60), (130, 255, 255))],
    }


@dataclass
class ColorDetectorConfig:
    """Configuration for ROI cropping, HSV segmentation, and multi-frame voting."""

    roi_x_min: float = 0.25
    roi_x_max: float = 0.75
    roi_y_min: float = 0.25
    roi_y_max: float = 0.75
    min_area_ratio: float = 0.03
    morph_kernel_size: int = 5
    sample_frames: int = 5
    min_votes: int = 3
    max_frame_age_sec: float = 1.0
    hsv_ranges: Dict[str, List[HsvRange]] = field(default_factory=default_hsv_ranges)

    def validate(self) -> None:
        if not (0.0 <= self.roi_x_min < self.roi_x_max <= 1.0):
            raise ValueError(
                f"Invalid ROI X bounds: [{self.roi_x_min}, {self.roi_x_max}]"
            )
        if not (0.0 <= self.roi_y_min < self.roi_y_max <= 1.0):
            raise ValueError(
                f"Invalid ROI Y bounds: [{self.roi_y_min}, {self.roi_y_max}]"
            )
        if not (0.0 < self.min_area_ratio <= 1.0):
            raise ValueError(f"min_area_ratio must be in (0, 1], got {self.min_area_ratio}")
        if self.morph_kernel_size < 0:
            raise ValueError(f"morph_kernel_size must be >= 0, got {self.morph_kernel_size}")
        if self.sample_frames < 1:
            raise ValueError(f"sample_frames must be >= 1, got {self.sample_frames}")
        if not (1 <= self.min_votes <= self.sample_frames):
            raise ValueError(
                f"min_votes must be in [1, sample_frames={self.sample_frames}], got {self.min_votes}"
            )
        if self.max_frame_age_sec <= 0.0:
            raise ValueError(f"max_frame_age_sec must be > 0, got {self.max_frame_age_sec}")
        for color in CANONICAL_COLORS:
            ranges = self.hsv_ranges.get(color)
            if not ranges:
                raise ValueError(f"Missing HSV ranges for canonical color '{color}'")
            for r in ranges:
                r.validate()


@dataclass(frozen=True)
class FrameDetection:
    """Single-frame color detection outcome inside ROI."""

    color: str
    ratio: float
    ratios: Dict[str, float]
    roi_box: Tuple[int, int, int, int]  # (x1, y1, x2, y2) in image pixels
    best_bbox: Optional[Tuple[int, int, int, int]] = None  # (x, y, w, h) in image pixels


@dataclass(frozen=True)
class VoteResult:
    """Multi-frame majority-vote color detection result."""

    success: bool
    color: str
    ratio: float
    votes: int
    total_frames: int
    reason: str
    ratios: Dict[str, float] = field(default_factory=dict)


def decode_image_to_bgr(
    data: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str,
    step: int = 0,
) -> np.ndarray:
    """Decode raw ROS Image buffer into a HxWx3 uint8 BGR numpy array without cv_bridge."""
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid image dimensions: {width}x{height}")

    enc = encoding.strip().lower()
    raw = np.frombuffer(data, dtype=np.uint8)

    if enc in ("bgr8", "rgb8"):
        channels = 3
        row_bytes = step if step > 0 else width * channels
        expected = row_bytes * height
        if raw.size < expected:
            raise ValueError(f"Buffer too small for {enc}: got {raw.size}, need {expected}")
        rows = raw[:expected].reshape((height, row_bytes))
        img = rows[:, : width * channels].reshape((height, width, channels))
        if enc == "rgb8":
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img.copy()

    if enc in ("bgra8", "rgba8"):
        channels = 4
        row_bytes = step if step > 0 else width * channels
        expected = row_bytes * height
        if raw.size < expected:
            raise ValueError(f"Buffer too small for {enc}: got {raw.size}, need {expected}")
        rows = raw[:expected].reshape((height, row_bytes))
        img = rows[:, : width * channels].reshape((height, width, channels))
        code = cv2.COLOR_BGRA2BGR if enc == "bgra8" else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(img, code)

    if enc in ("yuyv", "yuy2", "yuv422_yuy2"):
        channels = 2
        row_bytes = step if step > 0 else width * channels
        expected = row_bytes * height
        if raw.size < expected:
            raise ValueError(f"Buffer too small for {enc}: got {raw.size}, need {expected}")
        rows = raw[:expected].reshape((height, row_bytes))
        yuyv = rows[:, : width * channels].reshape((height, width, channels))
        return cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUY2)

    if enc in ("uyvy", "yuv422"):
        channels = 2
        row_bytes = step if step > 0 else width * channels
        expected = row_bytes * height
        if raw.size < expected:
            raise ValueError(f"Buffer too small for {enc}: got {raw.size}, need {expected}")
        rows = raw[:expected].reshape((height, row_bytes))
        uyvy = rows[:, : width * channels].reshape((height, width, channels))
        return cv2.cvtColor(uyvy, cv2.COLOR_YUV2BGR_UYVY)

    raise ValueError(f"Unsupported image encoding: '{encoding}'")


def compute_roi_pixels(
    width: int, height: int, cfg: ColorDetectorConfig
) -> Tuple[int, int, int, int]:
    """Convert normalized ROI coordinates to clamped (x1, y1, x2, y2) pixel bounds."""
    if width <= 0 or height <= 0:
        raise ValueError(f"Invalid image dimensions: {width}x{height}")
    x1 = max(0, min(width - 1, int(round(cfg.roi_x_min * width))))
    x2 = max(x1 + 1, min(width, int(round(cfg.roi_x_max * width))))
    y1 = max(0, min(height - 1, int(round(cfg.roi_y_min * height))))
    y2 = max(y1 + 1, min(height, int(round(cfg.roi_y_max * height))))
    return x1, y1, x2, y2


def check_frame_freshness(
    frame_stamp_sec: Optional[float], now_sec: float, max_frame_age_sec: float
) -> Tuple[bool, str]:
    """Validate that a cached frame exists and is newer than max_frame_age_sec."""
    if frame_stamp_sec is None:
        return False, "no_image"
    age = max(0.0, now_sec - frame_stamp_sec)
    if age > max_frame_age_sec:
        return False, f"stale_frame(age={age:.2f}s>{max_frame_age_sec:.2f}s)"
    return True, "fresh"


def _build_color_mask(
    hsv_roi: np.ndarray, ranges: Sequence[HsvRange], kernel: Optional[np.ndarray]
) -> np.ndarray:
    mask = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)
    for r in ranges:
        lower = np.array(r.low, dtype=np.uint8)
        upper = np.array(r.high, dtype=np.uint8)
        part = cv2.inRange(hsv_roi, lower, upper)
        mask = cv2.bitwise_or(mask, part)

    if kernel is not None:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def detect_color_in_bgr(bgr: np.ndarray, cfg: ColorDetectorConfig) -> FrameDetection:
    """Run ROI HSV segmentation + morphological denoising on a single BGR frame."""
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.size == 0:
        raise ValueError("Input frame must be a non-empty HxWx3 BGR image")

    height, width = bgr.shape[:2]
    x1, y1, x2, y2 = compute_roi_pixels(width, height, cfg)
    roi = bgr[y1:y2, x1:x2]
    hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    roi_area = float((x2 - x1) * (y2 - y1))

    kernel: Optional[np.ndarray] = None
    if cfg.morph_kernel_size >= 3:
        k = cfg.morph_kernel_size if (cfg.morph_kernel_size % 2 == 1) else (cfg.morph_kernel_size + 1)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))

    ratios: Dict[str, float] = {}
    masks: Dict[str, np.ndarray] = {}
    for color in CANONICAL_COLORS:
        mask = _build_color_mask(hsv_roi, cfg.hsv_ranges[color], kernel)
        masks[color] = mask
        ratios[color] = float(cv2.countNonZero(mask)) / roi_area

    best_color = max(CANONICAL_COLORS, key=lambda c: ratios[c])
    best_ratio = ratios[best_color]

    if best_ratio < cfg.min_area_ratio:
        return FrameDetection(
            color=UNKNOWN_COLOR,
            ratio=best_ratio,
            ratios=ratios,
            roi_box=(x1, y1, x2, y2),
            best_bbox=None,
        )

    best_bbox: Optional[Tuple[int, int, int, int]] = None
    contours, _ = cv2.findContours(masks[best_color], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        largest = max(contours, key=cv2.contourArea)
        bx, by, bw, bh = cv2.boundingRect(largest)
        best_bbox = (x1 + int(bx), y1 + int(by), int(bw), int(bh))

    return FrameDetection(
        color=best_color,
        ratio=best_ratio,
        ratios=ratios,
        roi_box=(x1, y1, x2, y2),
        best_bbox=best_bbox,
    )


def vote_detections(
    detections: Sequence[FrameDetection], cfg: ColorDetectorConfig
) -> VoteResult:
    """Aggregate multiple single-frame detections via majority voting."""
    total = len(detections)
    if total == 0:
        return VoteResult(
            success=False,
            color=UNKNOWN_COLOR,
            ratio=0.0,
            votes=0,
            total_frames=0,
            reason="no_frames",
            ratios={c: 0.0 for c in CANONICAL_COLORS},
        )

    mean_ratios: Dict[str, float] = {
        c: sum(d.ratios.get(c, 0.0) for d in detections) / float(total)
        for c in CANONICAL_COLORS
    }

    valid_votes = [d for d in detections if d.color in CANONICAL_COLORS]
    if not valid_votes:
        max_ratio = max(mean_ratios.values()) if mean_ratios else 0.0
        return VoteResult(
            success=False,
            color=UNKNOWN_COLOR,
            ratio=max_ratio,
            votes=0,
            total_frames=total,
            reason="below_min_area",
            ratios=mean_ratios,
        )

    counts = Counter(d.color for d in valid_votes)

    def _color_score(color: str) -> Tuple[int, float]:
        color_ratios = [d.ratio for d in valid_votes if d.color == color]
        return counts[color], sum(color_ratios) / float(len(color_ratios))

    winner = max(counts.keys(), key=_color_score)
    winner_votes = counts[winner]
    winner_ratio = sum(d.ratio for d in valid_votes if d.color == winner) / float(winner_votes)

    if winner_votes < cfg.min_votes:
        return VoteResult(
            success=False,
            color=UNKNOWN_COLOR,
            ratio=winner_ratio,
            votes=winner_votes,
            total_frames=total,
            reason="insufficient_votes",
            ratios=mean_ratios,
        )

    return VoteResult(
        success=True,
        color=winner,
        ratio=winner_ratio,
        votes=winner_votes,
        total_frames=total,
        reason="ok",
        ratios=mean_ratios,
    )


def format_trigger_message(result: VoteResult) -> str:
    """Format Trigger.Response.message with canonical color as the first whitespace-delimited token."""
    base = f"{result.color} ratio={result.ratio:.2f} votes={result.votes}/{result.total_frames}"
    if result.success:
        return base
    return f"{base} reason={result.reason}"


def parse_color_from_message(message: str) -> str:
    """Extract canonical color key from the first token of Trigger.Response.message."""
    tokens = message.strip().split()
    if not tokens:
        return UNKNOWN_COLOR
    first = tokens[0].lower()
    return first if first in CANONICAL_COLORS else UNKNOWN_COLOR


def color_to_voice_key(color: str, style: str = "detected") -> Optional[str]:
    """Map canonical color to voice_announcer /voice/speak semantic key.

    style='detected' -> detected_red/green/blue/yellow ('识别到红/绿/蓝/黄色')
    style='answer'   -> color_red/green/blue/yellow    ('这是红/绿/蓝/黄色')
    """
    normalized = color.strip().lower()
    if normalized not in CANONICAL_COLORS:
        return None
    prefix = "color" if style == "answer" else "detected"
    return f"{prefix}_{normalized}"


def draw_debug_overlay(
    bgr: np.ndarray,
    detection: Optional[FrameDetection],
    vote_result: Optional[VoteResult] = None,
    roi_box: Optional[Tuple[int, int, int, int]] = None,
) -> np.ndarray:
    """Draw ROI box, detected contour bounding box, and summary label on a BGR copy."""
    canvas = bgr.copy()
    box = detection.roi_box if detection is not None else roi_box
    if box is not None:
        x1, y1, x2, y2 = box
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (255, 255, 255), 2)
    if detection is not None and detection.best_bbox is not None:
        bx, by, bw, bh = detection.best_bbox
        box_color = COLOR_BGR_DRAW.get(detection.color, (255, 255, 255))
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), box_color, 2)

    if vote_result is not None:
        label = format_trigger_message(vote_result)
        text_color = COLOR_BGR_DRAW.get(vote_result.color, (255, 255, 255))
    elif detection is not None:
        label = f"{detection.color} ratio={detection.ratio:.2f}"
        text_color = COLOR_BGR_DRAW.get(detection.color, (255, 255, 255))
    else:
        label = "ROI preview (ready)"
        text_color = (220, 220, 220)

    cv2.putText(
        canvas,
        label,
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 0, 0),
        3,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        label,
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        text_color,
        2,
        cv2.LINE_AA,
    )
    return canvas
