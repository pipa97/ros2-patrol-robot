"""Pure CPU unit tests for vision_trt_pilot.trt_core (no GPU/ROS required)."""

from __future__ import annotations

import sys

import numpy as np
import pytest

from vision_trt_pilot.trt_core import (
    Detection,
    InferenceResult,
    append_perf_csv,
    assert_no_pytorch_loaded,
    decode_image_msg_to_bgr,
    decode_yolo11_output,
    format_trigger_message,
    format_vote_message,
    label_to_voice_key,
    letterbox_preprocess,
    nms_boxes,
    parse_voice_label_map,
    vote_inference_results,
)


CLASSES = ["wujiao", "yijiao", "yiyuan"]


def test_no_pytorch_imported():
    assert_no_pytorch_loaded()
    assert "torch" not in sys.modules
    assert "ultralytics" not in sys.modules


def test_letterbox_shape_and_normalization():
    img = np.full((480, 640, 3), (0, 128, 255), dtype=np.uint8)  # BGR
    blob, meta = letterbox_preprocess(img, target_size=(640, 640))
    assert blob.shape == (1, 3, 640, 640)
    assert blob.dtype == np.float32
    assert meta.ratio == pytest.approx(1.0)
    assert meta.pad_x == 0
    assert meta.pad_y == 80
    # Center pixel must be converted BGR->RGB and scaled to [0, 1]
    assert blob[0, 0, 320, 320] == pytest.approx(1.0, abs=1e-3)  # R
    assert blob[0, 1, 320, 320] == pytest.approx(128.0 / 255.0, abs=1e-2)  # G
    assert blob[0, 2, 320, 320] == pytest.approx(0.0, abs=1e-3)  # B
    # Top letterbox pad pixel should be 114/255
    assert blob[0, 0, 5, 5] == pytest.approx(114.0 / 255.0, abs=1e-2)


def test_decode_yolo11_inverse_letterbox_and_agnostic_nms():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    _, meta = letterbox_preprocess(img, target_size=(640, 640))

    raw = np.zeros((1, 7, 8400), dtype=np.float32)
    # Box 0: high-conf yiyuan centered at (320, 320) in 640x640 -> (320, 240) in 640x480
    raw[0, 0:4, 0] = [320.0, 320.0, 100.0, 100.0]
    raw[0, 6, 0] = 0.90  # yiyuan
    # Box 1: heavily overlapping lower-conf wujiao (should be suppressed when agnostic_nms=True)
    raw[0, 0:4, 1] = [322.0, 322.0, 100.0, 100.0]
    raw[0, 4, 1] = 0.65  # wujiao
    # Box 2: separate valid yijiao box
    raw[0, 0:4, 2] = [100.0, 180.0, 60.0, 60.0]
    raw[0, 5, 2] = 0.72  # yijiao
    # Box 3: below threshold
    raw[0, 0:4, 3] = [500.0, 300.0, 50.0, 50.0]
    raw[0, 4, 3] = 0.20

    dets_agnostic = decode_yolo11_output(raw, meta, CLASSES, conf_thres=0.45, iou_thres=0.50, agnostic_nms=True)
    assert len(dets_agnostic) == 2
    assert dets_agnostic[0].label == "yiyuan"
    assert dets_agnostic[0].conf == pytest.approx(0.90, abs=1e-4)
    assert dets_agnostic[0].x1 == pytest.approx(270.0, abs=1e-2)
    assert dets_agnostic[0].y1 == pytest.approx(190.0, abs=1e-2)
    assert dets_agnostic[0].x2 == pytest.approx(370.0, abs=1e-2)
    assert dets_agnostic[0].y2 == pytest.approx(290.0, abs=1e-2)
    assert dets_agnostic[1].label == "yijiao"

    dets_per_class = decode_yolo11_output(raw, meta, CLASSES, conf_thres=0.45, iou_thres=0.50, agnostic_nms=False)
    assert len(dets_per_class) == 3


def test_empty_background_and_message_format():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    _, meta = letterbox_preprocess(img)
    raw = np.zeros((1, 7, 8400), dtype=np.float32)
    dets = decode_yolo11_output(raw, meta, CLASSES, conf_thres=0.45)
    assert dets == []
    empty_res = InferenceResult(detections=[], pre_ms=1.2, infer_ms=6.5, post_ms=0.8)
    assert format_trigger_message(empty_res).startswith("none count=0")

    single_res = InferenceResult(
        detections=[Detection(2, "yiyuan", 0.914, 10, 10, 50, 50)],
        pre_ms=1.2,
        infer_ms=6.5,
        post_ms=0.8,
    )
    assert format_trigger_message(single_res) == "yiyuan conf=0.91 infer=6.5ms"


def test_decode_channel_mismatch_raises():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    _, meta = letterbox_preprocess(img)
    bad_raw = np.zeros((1, 8, 8400), dtype=np.float32)
    with pytest.raises(ValueError, match="channel mismatch"):
        decode_yolo11_output(bad_raw, meta, CLASSES)


def test_decode_image_msg_rgb_and_bgr():
    rgb = np.zeros((4, 6, 3), dtype=np.uint8)
    rgb[1, 2] = [255, 10, 20]  # R, G, B
    bgr = decode_image_msg_to_bgr("rgb8", 4, 6, 18, rgb.tobytes())
    assert tuple(bgr[1, 2]) == (20, 10, 255)


def test_nms_empty():
    assert nms_boxes(np.zeros((0, 4), dtype=np.float32), np.zeros((0,), dtype=np.float32), 0.5) == []


def test_append_perf_csv_header_and_rows(tmp_path):
    csv_file = tmp_path / "perf.csv"
    res1 = InferenceResult(detections=[], pre_ms=1.1, infer_ms=7.2, post_ms=0.5)
    res2 = InferenceResult(
        detections=[Detection(0, "wujiao", 0.8812, 10, 10, 50, 50)],
        pre_ms=1.3,
        infer_ms=7.5,
        post_ms=0.6,
    )
    append_perf_csv(str(csv_file), res1, frame_age_s=0.12, success=False, rss_mb=312.4, wall_time=100.0)
    append_perf_csv(str(csv_file), res2, frame_age_s=0.09, success=True, rss_mb=315.0, wall_time=101.5)

    lines = csv_file.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 3
    assert lines[0].startswith("wall_time,success,dets,top_label,top_conf,pre_ms,infer_ms,post_ms,total_ms,frame_age_s,rss_mb")
    assert lines[1] == "100.000,0,0,none,0.0000,1.10,7.20,0.50,8.80,0.120,312.4"
    assert lines[2] == "101.500,1,1,wujiao,0.8812,1.30,7.50,0.60,9.40,0.090,315.0"


def _make_res(label: str | None, conf: float = 0.85, infer_ms: float = 7.5) -> InferenceResult:
    dets = [Detection(0, label, conf, 10, 10, 50, 50)] if label is not None else []
    return InferenceResult(detections=dets, pre_ms=1.0, infer_ms=infer_ms, post_ms=0.5)


def test_vote_single_frame_preserves_format():
    res = _make_res("red", 0.912, 7.5)
    vote = vote_inference_results([res], min_votes=1)
    assert vote.success is True
    assert vote.label == "red"
    assert format_vote_message(vote) == format_trigger_message(res)


def test_vote_majority_and_patrol_first_token():
    frames = [
        _make_res("red", 0.80),
        _make_res("green", 0.55),
        _make_res("red", 0.90),
        _make_res(None),
        _make_res("red", 0.85),
    ]
    vote = vote_inference_results(frames, min_votes=3)
    assert vote.success is True
    assert vote.label == "red"
    assert vote.votes == 3
    assert vote.total_frames == 5
    msg = format_vote_message(vote)
    # First whitespace-separated token must match patrol_core::colorResultToVoiceSpeakKey()
    assert msg.split()[0] == "red"
    assert msg == "red conf=0.85 votes=3/5 infer=7.5ms"


def test_vote_tie_or_insufficient_votes_fails():
    tie = vote_inference_results([_make_res("red"), _make_res("blue"), _make_res(None)], min_votes=1)
    assert tie.success is False
    assert tie.reason == "vote_tie"
    assert format_vote_message(tie).startswith("none votes=1/3 reason=vote_tie")

    low = vote_inference_results([_make_res("yellow"), _make_res("yellow"), _make_res(None), _make_res(None), _make_res(None)], min_votes=3)
    assert low.success is False
    assert low.reason == "below_min_votes"
    assert format_vote_message(low).startswith("none votes=2/5 reason=below_min_votes")


def test_voice_label_map_parse_and_lookup():
    entries = [
        "",
        "Toilet_paper:trash_tissue",
        "Zip_top_can:trash_can",
        "invalid_without_colon",
        "Apple_core:trash_apple_core",
    ]
    mapping = parse_voice_label_map(entries)
    assert len(mapping) == 3
    assert label_to_voice_key("Toilet_paper", mapping) == "trash_tissue"
    assert label_to_voice_key("toilet_paper", mapping) == "trash_tissue"
    assert label_to_voice_key("Zip_top_can", mapping) == "trash_can"
    assert label_to_voice_key("Unknown_item", mapping) == ""
