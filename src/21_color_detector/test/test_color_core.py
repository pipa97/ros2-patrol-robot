"""Pure-Python/OpenCV unit tests for color_detector.color_core (zero ROS 2 dependency)."""

from __future__ import annotations

import cv2
import numpy as np
import pytest

from color_detector.color_core import (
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
    parse_color_from_message,
    vote_detections,
)


def _make_hsv_patch_bgr(h: int, s: int, v: int, width: int = 200, height: int = 200) -> np.ndarray:
    hsv = np.full((height, width, 3), (h, s, v), dtype=np.uint8)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def _make_gray_canvas(width: int = 200, height: int = 200, val: int = 128) -> np.ndarray:
    return np.full((height, width, 3), (val, val, val), dtype=np.uint8)


def test_detect_all_canonical_colors():
    cfg = ColorDetectorConfig()
    samples = {
        "red": _make_hsv_patch_bgr(0, 220, 200),
        "green": _make_hsv_patch_bgr(60, 200, 180),
        "blue": _make_hsv_patch_bgr(110, 220, 200),
        "yellow": _make_hsv_patch_bgr(26, 220, 220),
    }
    for expected, img in samples.items():
        det = detect_color_in_bgr(img, cfg)
        assert det.color == expected
        assert det.ratio > 0.95
        assert det.best_bbox is not None
        x1, y1, x2, y2 = det.roi_box
        bx, by, bw, bh = det.best_bbox
        assert x1 <= bx and by >= y1 and (bx + bw) <= x2 and (by + bh) <= y2


def test_red_dual_hsv_band_wraparound():
    cfg = ColorDetectorConfig()
    orange_red = _make_hsv_patch_bgr(5, 220, 200)
    magenta_red = _make_hsv_patch_bgr(172, 220, 200)

    det_low = detect_color_in_bgr(orange_red, cfg)
    det_high = detect_color_in_bgr(magenta_red, cfg)
    assert det_low.color == "red"
    assert det_high.color == "red"


def test_roi_cropping_ignores_color_outside_roi():
    cfg = ColorDetectorConfig(roi_x_min=0.3, roi_x_max=0.7, roi_y_min=0.3, roi_y_max=0.7)
    img = _make_hsv_patch_bgr(0, 230, 220, width=200, height=200)
    x1, y1, x2, y2 = compute_roi_pixels(200, 200, cfg)
    # Paint entire ROI neutral gray while keeping vivid red outside ROI
    img[y1:y2, x1:x2] = (120, 120, 120)

    det = detect_color_in_bgr(img, cfg)
    assert det.color == "unknown"
    assert det.ratio == pytest.approx(0.0, abs=1e-6)
    assert det.best_bbox is None


def test_min_area_ratio_threshold():
    cfg = ColorDetectorConfig(
        roi_x_min=0.0,
        roi_x_max=1.0,
        roi_y_min=0.0,
        roi_y_max=1.0,
        min_area_ratio=0.10,
        morph_kernel_size=3,
    )
    img = _make_gray_canvas(100, 100)
    # 20x20 = 400 / 10000 = 0.04 < 0.10 -> unknown
    img[40:60, 40:60] = (0, 220, 0)  # pure BGR green
    det_small = detect_color_in_bgr(img, cfg)
    assert det_small.color == "unknown"

    # 50x50 = 2500 / 10000 = 0.25 >= 0.10 -> green
    img[25:75, 25:75] = (0, 220, 0)
    det_large = detect_color_in_bgr(img, cfg)
    assert det_large.color == "green"
    assert det_large.ratio >= 0.20


def test_majority_voting_pass_fail_and_empty():
    cfg = ColorDetectorConfig(sample_frames=5, min_votes=3)
    box = (50, 50, 150, 150)

    def _det(color: str, ratio: float) -> FrameDetection:
        ratios = {"red": 0.0, "green": 0.0, "blue": 0.0, "yellow": 0.0}
        if color in ratios:
            ratios[color] = ratio
        return FrameDetection(color=color, ratio=ratio, ratios=ratios, roi_box=box)

    # 3/5 red -> pass
    res_pass = vote_detections(
        [_det("red", 0.20), _det("unknown", 0.01), _det("red", 0.16), _det("red", 0.18), _det("blue", 0.05)],
        cfg,
    )
    assert res_pass.success is True
    assert res_pass.color == "red"
    assert res_pass.votes == 3
    assert res_pass.total_frames == 5
    assert res_pass.ratio == pytest.approx(0.18, abs=1e-6)
    assert res_pass.reason == "ok"

    # 2/5 red, 2/5 blue -> insufficient_votes
    res_split = vote_detections(
        [_det("red", 0.20), _det("blue", 0.22), _det("red", 0.18), _det("blue", 0.20), _det("unknown", 0.0)],
        cfg,
    )
    assert res_split.success is False
    assert res_split.color == "unknown"
    assert res_split.reason == "insufficient_votes"

    # All unknown -> below_min_area
    res_empty_bg = vote_detections([_det("unknown", 0.01)] * 5, cfg)
    assert res_empty_bg.success is False
    assert res_empty_bg.color == "unknown"
    assert res_empty_bg.reason == "below_min_area"

    # Zero frames -> no_frames
    res_none = vote_detections([], cfg)
    assert res_none.success is False
    assert res_none.reason == "no_frames"


def test_frame_freshness_check():
    ok, reason = check_frame_freshness(None, 10.0, 1.0)
    assert ok is False
    assert reason == "no_image"

    ok, reason = check_frame_freshness(8.5, 10.0, 1.0)
    assert ok is False
    assert reason.startswith("stale_frame")

    ok, reason = check_frame_freshness(9.4, 10.0, 1.0)
    assert ok is True
    assert reason == "fresh"


def test_format_and_parse_trigger_message():
    ok_res = VoteResult(
        success=True,
        color="red",
        ratio=0.184,
        votes=5,
        total_frames=5,
        reason="ok",
    )
    ok_msg = format_trigger_message(ok_res)
    assert ok_msg == "red ratio=0.18 votes=5/5"
    assert parse_color_from_message(ok_msg) == "red"

    fail_res = VoteResult(
        success=False,
        color="unknown",
        ratio=0.01,
        votes=0,
        total_frames=5,
        reason="below_min_area",
    )
    fail_msg = format_trigger_message(fail_res)
    assert fail_msg == "unknown ratio=0.01 votes=0/5 reason=below_min_area"
    assert parse_color_from_message(fail_msg) == "unknown"
    assert parse_color_from_message("") == "unknown"
    assert parse_color_from_message("purple ratio=0.50") == "unknown"


def test_decode_image_encodings_and_rgb_bgr_consistency():
    cfg = ColorDetectorConfig()

    # Pure red in RGB is (255, 0, 0) -> must decode to BGR (0, 0, 255) and detect as 'red'
    rgb_red = np.full((64, 64, 3), (255, 0, 0), dtype=np.uint8)
    bgr_from_rgb = decode_image_to_bgr(rgb_red.tobytes(), 64, 64, "rgb8")
    assert detect_color_in_bgr(bgr_from_rgb, cfg).color == "red"

    # Pure blue in BGR is (255, 0, 0) with padded row step
    bgr_blue = np.full((32, 40, 3), (255, 0, 0), dtype=np.uint8)
    padded_step = 40 * 3 + 8
    padded = np.zeros((32, padded_step), dtype=np.uint8)
    padded[:, : 40 * 3] = bgr_blue.reshape((32, 40 * 3))
    decoded_blue = decode_image_to_bgr(padded.tobytes(), 40, 32, "bgr8", step=padded_step)
    assert detect_color_in_bgr(decoded_blue, cfg).color == "blue"

    # YUYV (Y=76, U=84, V=255 approximates pure red in BT.601)
    yuyv = np.zeros((32, 32, 2), dtype=np.uint8)
    yuyv[:, :, 0] = 76
    yuyv[:, 0::2, 1] = 84
    yuyv[:, 1::2, 1] = 255
    decoded_yuyv = decode_image_to_bgr(yuyv.tobytes(), 32, 32, "yuyv")
    assert decoded_yuyv.shape == (32, 32, 3)
    assert detect_color_in_bgr(decoded_yuyv, cfg).color == "red"

    with pytest.raises(ValueError):
        decode_image_to_bgr(b"\x00" * 100, 10, 10, "mono8")


def test_draw_debug_overlay_preserves_shape_and_input():
    cfg = ColorDetectorConfig()
    img = _make_hsv_patch_bgr(60, 210, 200, width=160, height=120)
    orig = img.copy()
    det = detect_color_in_bgr(img, cfg)
    vote = vote_detections([det] * 5, cfg)
    overlay = draw_debug_overlay(img, det, vote)

    assert overlay.shape == img.shape
    assert np.array_equal(img, orig)
    assert not np.array_equal(overlay, orig)


def test_config_validation_rejects_invalid_params():
    with pytest.raises(ValueError):
        ColorDetectorConfig(roi_x_min=0.8, roi_x_max=0.2).validate()
    with pytest.raises(ValueError):
        ColorDetectorConfig(sample_frames=3, min_votes=4).validate()
    with pytest.raises(ValueError):
        HsvRange((200, 0, 0), (210, 255, 255)).validate()


def test_color_to_voice_key_mapping():
    assert color_to_voice_key("red", style="detected") == "detected_red"
    assert color_to_voice_key("green", style="detected") == "detected_green"
    assert color_to_voice_key("blue", style="answer") == "color_blue"
    assert color_to_voice_key("yellow", style="answer") == "color_yellow"
    assert color_to_voice_key("unknown", style="detected") is None
    assert color_to_voice_key("unknown", style="answer") is None
