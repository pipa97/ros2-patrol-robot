#!/usr/bin/env python3
"""Offline pure-TensorRT verification on sample images (compares against optional PT baseline JSON)."""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys

import cv2

# Allow running directly from repo checkout or installed share/scripts
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.dirname(_SCRIPT_DIR)
if os.path.isdir(os.path.join(_PKG_ROOT, "vision_trt_pilot")) and _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from vision_trt_pilot.trt_core import (  # noqa: E402
    TrtYolo11Engine,
    assert_no_pytorch_loaded,
    draw_detections,
    format_trigger_message,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline pure-TensorRT YOLO11n check")
    parser.add_argument("--engine", default="~/models/coin/best_fp16.engine")
    parser.add_argument("--images", default="~/models/coin/samples")
    parser.add_argument("--out-dir", default="/tmp/trt_eval")
    parser.add_argument("--baseline-json", default="/tmp/pt_baseline.json")
    parser.add_argument("--conf", type=float, default=0.45)
    parser.add_argument("--iou", type=float, default=0.50)
    parser.add_argument("--classes", nargs="+", default=["wujiao", "yijiao", "yiyuan"])
    args = parser.parse_args()

    out_dir = os.path.expanduser(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)

    baseline = {}
    baseline_path = os.path.expanduser(args.baseline_json)
    if os.path.isfile(baseline_path):
        with open(baseline_path, "r", encoding="utf-8") as f:
            baseline = json.load(f)

    engine = TrtYolo11Engine(
        engine_path=args.engine,
        class_names=args.classes,
        conf_thres=args.conf,
        iou_thres=args.iou,
        agnostic_nms=True,
    )
    print(
        f"Loaded TRT {engine.trt_version} engine={engine.engine_path} "
        f"in=({engine.input_w}x{engine.input_h}) out={engine.primary_output_shape}"
    )
    engine.warmup(runs=3)

    img_paths = sorted(glob.glob(os.path.join(os.path.expanduser(args.images), "*")))
    img_paths = [p for p in img_paths if os.path.splitext(p)[1].lower() in (".jpg", ".jpeg", ".png", ".bmp")]
    if not img_paths:
        print(f"No images found in {args.images}", file=sys.stderr)
        return 1

    trt_results = {}
    for p in img_paths:
        name = os.path.basename(p)
        img = cv2.imread(p)
        if img is None:
            print(f"SKIP unreadable: {p}")
            continue
        res = engine.detect_bgr(img)
        vis = draw_detections(img, res)
        cv2.imwrite(os.path.join(out_dir, name), vis)

        dets = [
            {
                "cls": d.cls_id,
                "label": d.label,
                "conf": round(d.conf, 4),
                "xyxy": [round(d.x1, 1), round(d.y1, 1), round(d.x2, 1), round(d.y2, 1)],
            }
            for d in res.detections
        ]
        trt_results[name] = dets
        print(
            f"[TRT] {name}: {format_trigger_message(res)} "
            f"(pre={res.pre_ms:.1f} infer={res.infer_ms:.1f} post={res.post_ms:.1f}ms) -> {dets}"
        )
        if name in baseline:
            print(f"[PT ] {name}: {baseline[name]}")

    # Check empty black frame -> must return 0 detections
    blank = cv2.imread(img_paths[0]) * 0
    blank_res = engine.detect_bgr(blank)
    print(f"[BLANK] dets={len(blank_res.detections)} msg='{format_trigger_message(blank_res)}'")

    assert_no_pytorch_loaded()
    print(f"GUARDRAIL OK: torch_loaded={'torch' in sys.modules}, ultralytics_loaded={'ultralytics' in sys.modules}")
    with open(os.path.join(out_dir, "trt_results.json"), "w", encoding="utf-8") as f:
        json.dump(trt_results, f, indent=2)
    engine.close()
    print(f"Saved annotated images to {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
