"""Pure TensorRT 10.x + ctypes libcudart YOLO11 inference core (zero PyTorch/pycuda)."""

from __future__ import annotations

from collections import Counter
import csv
import ctypes
from dataclasses import dataclass
import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

CUDA_MEMCPY_HOST_TO_DEVICE = 1
CUDA_MEMCPY_DEVICE_TO_HOST = 2


@dataclass(frozen=True)
class LetterboxMeta:
    ratio: float
    pad_x: int
    pad_y: int
    orig_w: int
    orig_h: int
    target_w: int
    target_h: int


@dataclass(frozen=True)
class Detection:
    cls_id: int
    label: str
    conf: float
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass(frozen=True)
class InferenceResult:
    detections: List[Detection]
    pre_ms: float
    infer_ms: float
    post_ms: float

    @property
    def total_ms(self) -> float:
        return self.pre_ms + self.infer_ms + self.post_ms

    @property
    def top(self) -> Optional[Detection]:
        return self.detections[0] if self.detections else None


@dataclass(frozen=True)
class VoteOutcome:
    success: bool
    label: str
    conf: float
    votes: int
    total_frames: int
    reason: str
    last_result: InferenceResult


def letterbox_preprocess(
    image_bgr: np.ndarray,
    target_size: Tuple[int, int] = (640, 640),
    pad_value: int = 114,
) -> Tuple[np.ndarray, LetterboxMeta]:
    """Resize BGR image with Ultralytics-compatible letterbox padding to NCHW float32 [0, 1]."""
    if image_bgr is None or image_bgr.ndim != 3 or image_bgr.shape[2] != 3:
        raise ValueError(f"Expected HxWx3 BGR image, got shape={None if image_bgr is None else image_bgr.shape}")

    orig_h, orig_w = image_bgr.shape[:2]
    target_w, target_h = int(target_size[0]), int(target_size[1])

    ratio = min(target_w / float(orig_w), target_h / float(orig_h))
    new_w = int(round(orig_w * ratio))
    new_h = int(round(orig_h * ratio))

    dw = (target_w - new_w) / 2.0
    dh = (target_h - new_h) / 2.0
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))

    if (orig_w, orig_h) != (new_w, new_h):
        resized = cv2.resize(image_bgr, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = image_bgr

    padded = cv2.copyMakeBorder(
        resized,
        top,
        bottom,
        left,
        right,
        cv2.BORDER_CONSTANT,
        value=(pad_value, pad_value, pad_value),
    )

    # Guarantee exact shape even if rounding drifts by 1 pixel
    if padded.shape[0] != target_h or padded.shape[1] != target_w:
        padded = cv2.resize(padded, (target_w, target_h), interpolation=cv2.INTER_LINEAR)

    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
    chw = np.transpose(rgb, (2, 0, 1)).astype(np.float32) * (1.0 / 255.0)
    blob = np.ascontiguousarray(chw[np.newaxis, ...], dtype=np.float32)

    meta = LetterboxMeta(
        ratio=ratio,
        pad_x=left,
        pad_y=top,
        orig_w=orig_w,
        orig_h=orig_h,
        target_w=target_w,
        target_h=target_h,
    )
    return blob, meta


def compute_iou(box: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    """Compute IoU between one xyxy box and an Nx4 array of xyxy boxes."""
    xx1 = np.maximum(box[0], boxes[:, 0])
    yy1 = np.maximum(box[1], boxes[:, 1])
    xx2 = np.minimum(box[2], boxes[:, 2])
    yy2 = np.minimum(box[3], boxes[:, 3])

    inter_w = np.maximum(0.0, xx2 - xx1)
    inter_h = np.maximum(0.0, yy2 - yy1)
    inter = inter_w * inter_h

    area_box = max(0.0, float(box[2] - box[0])) * max(0.0, float(box[3] - box[1]))
    area_boxes = np.maximum(0.0, boxes[:, 2] - boxes[:, 0]) * np.maximum(0.0, boxes[:, 3] - boxes[:, 1])
    union = area_box + area_boxes - inter
    return np.where(union > 1e-6, inter / union, 0.0)


def nms_boxes(boxes: np.ndarray, scores: np.ndarray, iou_thres: float) -> List[int]:
    """Pure NumPy greedy NMS returning kept indices in descending score order."""
    if len(boxes) == 0:
        return []
    order = np.argsort(-scores)
    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        ious = compute_iou(boxes[i], boxes[rest])
        order = rest[ious <= iou_thres]
    return keep


def decode_yolo11_output(
    raw_output: np.ndarray,
    meta: LetterboxMeta,
    class_names: Sequence[str],
    conf_thres: float = 0.45,
    iou_thres: float = 0.50,
    agnostic_nms: bool = True,
    max_det: int = 50,
) -> List[Detection]:
    """Decode YOLO11 detection output [1, 4+C, N] (no objectness channel) into original image boxes."""
    arr = np.asarray(raw_output, dtype=np.float32)
    if arr.ndim == 3:
        if arr.shape[0] != 1:
            raise ValueError(f"Expected batch size 1, got output shape {arr.shape}")
        arr = arr[0]
    if arr.ndim != 2:
        raise ValueError(f"Expected 2D or 3D YOLO11 output tensor, got shape {arr.shape}")

    expected_channels = 4 + len(class_names)
    if arr.shape[0] == expected_channels:
        pred = arr.T  # (N, 4+C)
    elif arr.shape[1] == expected_channels:
        pred = arr
    elif arr.shape[0] < arr.shape[1]:
        pred = arr.T
    else:
        pred = arr

    if pred.shape[1] != expected_channels:
        raise ValueError(
            f"YOLO11 output channel mismatch: got {pred.shape[1]}, expected 4+{len(class_names)}={expected_channels} "
            f"(raw shape={raw_output.shape})"
        )

    cls_scores = pred[:, 4:]
    cls_ids = np.argmax(cls_scores, axis=1)
    confs = cls_scores[np.arange(pred.shape[0]), cls_ids]

    mask = confs >= float(conf_thres)
    if not np.any(mask):
        return []

    pred = pred[mask]
    cls_ids = cls_ids[mask]
    confs = confs[mask]

    cx = pred[:, 0]
    cy = pred[:, 1]
    bw = pred[:, 2]
    bh = pred[:, 3]

    x1 = ((cx - bw * 0.5) - meta.pad_x) / meta.ratio
    y1 = ((cy - bh * 0.5) - meta.pad_y) / meta.ratio
    x2 = ((cx + bw * 0.5) - meta.pad_x) / meta.ratio
    y2 = ((cy + bh * 0.5) - meta.pad_y) / meta.ratio

    x1 = np.clip(x1, 0.0, float(meta.orig_w))
    y1 = np.clip(y1, 0.0, float(meta.orig_h))
    x2 = np.clip(x2, 0.0, float(meta.orig_w))
    y2 = np.clip(y2, 0.0, float(meta.orig_h))

    boxes = np.stack([x1, y1, x2, y2], axis=1)

    if agnostic_nms:
        keep_idx = nms_boxes(boxes, confs, float(iou_thres))
    else:
        keep_idx = []
        for cid in np.unique(cls_ids):
            c_mask = np.where(cls_ids == cid)[0]
            kept = nms_boxes(boxes[c_mask], confs[c_mask], float(iou_thres))
            keep_idx.extend(int(c_mask[k]) for k in kept)
        keep_idx.sort(key=lambda idx: float(confs[idx]), reverse=True)

    keep_idx = keep_idx[: max(1, int(max_det))]

    detections: List[Detection] = []
    for idx in keep_idx:
        cid = int(cls_ids[idx])
        label = class_names[cid] if 0 <= cid < len(class_names) else str(cid)
        detections.append(
            Detection(
                cls_id=cid,
                label=label,
                conf=float(confs[idx]),
                x1=float(boxes[idx, 0]),
                y1=float(boxes[idx, 1]),
                x2=float(boxes[idx, 2]),
                y2=float(boxes[idx, 3]),
            )
        )
    return detections


def format_trigger_message(result: InferenceResult) -> str:
    """Format Trigger.Response.message per 22_边缘视觉TensorRT试水接入.md."""
    if not result.detections:
        return f"none count=0 infer={result.infer_ms:.1f}ms total={result.total_ms:.1f}ms"
    top = result.detections[0]
    if len(result.detections) == 1:
        return f"{top.label} conf={top.conf:.2f} infer={result.infer_ms:.1f}ms"
    return f"{top.label} conf={top.conf:.2f} count={len(result.detections)} infer={result.infer_ms:.1f}ms"


def vote_inference_results(results: Sequence[InferenceResult], min_votes: int = 1) -> VoteOutcome:
    """Majority-vote top-1 label across multiple frames (first token stays compatible with patrol_core)."""
    if not results:
        raise ValueError("vote_inference_results requires at least one InferenceResult")
    req_votes = max(1, int(min_votes))
    total = len(results)
    counts: Counter[str] = Counter()
    confs_by_label: Dict[str, List[float]] = {}
    for res in results:
        top = res.top
        if top is not None:
            counts[top.label] += 1
            confs_by_label.setdefault(top.label, []).append(top.conf)

    last_result = results[-1]
    if not counts:
        return VoteOutcome(
            success=False,
            label="none",
            conf=0.0,
            votes=0,
            total_frames=total,
            reason="no_detection",
            last_result=last_result,
        )

    ranked = counts.most_common()
    best_label, best_votes = ranked[0]
    is_tie = len(ranked) > 1 and ranked[1][1] == best_votes
    avg_conf = sum(confs_by_label[best_label]) / float(len(confs_by_label[best_label]))

    if is_tie:
        return VoteOutcome(
            success=False,
            label="none",
            conf=avg_conf,
            votes=best_votes,
            total_frames=total,
            reason="vote_tie",
            last_result=last_result,
        )
    if best_votes < req_votes:
        return VoteOutcome(
            success=False,
            label="none",
            conf=avg_conf,
            votes=best_votes,
            total_frames=total,
            reason="below_min_votes",
            last_result=last_result,
        )
    return VoteOutcome(
        success=True,
        label=best_label,
        conf=avg_conf,
        votes=best_votes,
        total_frames=total,
        reason="ok",
        last_result=last_result,
    )


def format_vote_message(vote: VoteOutcome) -> str:
    """Keep single-frame format unchanged; include votes=<v>/<n> for multi-frame voting."""
    res = vote.last_result
    if vote.total_frames <= 1:
        return format_trigger_message(res)
    if vote.success:
        return f"{vote.label} conf={vote.conf:.2f} votes={vote.votes}/{vote.total_frames} infer={res.infer_ms:.1f}ms"
    return f"none votes={vote.votes}/{vote.total_frames} reason={vote.reason} infer={res.infer_ms:.1f}ms"


def parse_voice_label_map(entries: Sequence[str]) -> Dict[str, str]:
    """Parse ['label:voice_key', ...] entries into a lowercase-keyed dict (ignores empty items)."""
    mapping: Dict[str, str] = {}
    for raw in entries:
        item = str(raw).strip()
        if not item or ":" not in item:
            continue
        label, voice_key = item.split(":", 1)
        label = label.strip().lower()
        voice_key = voice_key.strip()
        if label and voice_key:
            mapping[label] = voice_key
    return mapping


def label_to_voice_key(label: str, mapping: Dict[str, str]) -> str:
    """Resolve a detection label to a /voice/speak semantic key, or '' if unmapped."""
    return mapping.get(str(label).strip().lower(), "")


_PALETTE = [
    (0, 200, 255),
    (50, 220, 50),
    (255, 140, 0),
    (255, 80, 180),
    (0, 120, 255),
]


def draw_detections(image_bgr: np.ndarray, result: InferenceResult) -> np.ndarray:
    """Draw bounding boxes, labels, confidence, and latency watermark onto a copy of image_bgr."""
    vis = image_bgr.copy()
    for det in result.detections:
        color = _PALETTE[det.cls_id % len(_PALETTE)]
        p1 = (int(round(det.x1)), int(round(det.y1)))
        p2 = (int(round(det.x2)), int(round(det.y2)))
        cv2.rectangle(vis, p1, p2, color, 2)
        text = f"{det.label} {det.conf:.2f}"
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        ty = max(th + 6, p1[1])
        cv2.rectangle(vis, (p1[0], ty - th - 6), (p1[0] + tw + 6, ty), color, -1)
        cv2.putText(vis, text, (p1[0] + 3, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)

    header = f"TRT infer={result.infer_ms:.1f}ms total={result.total_ms:.1f}ms dets={len(result.detections)}"
    cv2.putText(vis, header, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4)
    cv2.putText(vis, header, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 128), 2)
    return vis


def decode_image_msg_to_bgr(encoding: str, height: int, width: int, step: int, data: bytes | memoryview) -> np.ndarray:
    """Decode ROS 2 sensor_msgs/Image bytes to HxWx3 uint8 BGR without cv_bridge."""
    enc = encoding.strip().lower()
    raw = np.frombuffer(data, dtype=np.uint8)
    if enc in ("bgr8", "rgb8"):
        row_bytes = width * 3
        rows = raw.reshape((height, step))[:, :row_bytes]
        img = rows.reshape((height, width, 3))
        if enc == "rgb8":
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return np.ascontiguousarray(img)
    if enc == "mono8":
        rows = raw.reshape((height, step))[:, :width]
        return cv2.cvtColor(rows, cv2.COLOR_GRAY2BGR)
    if enc in ("bgra8", "rgba8"):
        row_bytes = width * 4
        rows = raw.reshape((height, step))[:, :row_bytes]
        img = rows.reshape((height, width, 4))
        code = cv2.COLOR_BGRA2BGR if enc == "bgra8" else cv2.COLOR_RGBA2BGR
        return cv2.cvtColor(img, code)
    raise ValueError(f"Unsupported image encoding: '{encoding}'")


def assert_no_pytorch_loaded() -> None:
    """Guardrail check confirming PyTorch/Ultralytics are never imported at runtime."""
    forbidden = [m for m in ("torch", "ultralytics") if m in sys.modules]
    if forbidden:
        raise RuntimeError(f"Forbidden runtime modules loaded: {forbidden}")


def read_process_rss_mb() -> float:
    """Read current process VmRSS in MiB from /proc/self/status (returns -1.0 if unavailable)."""
    try:
        with open("/proc/self/status", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("VmRSS:"):
                    kb = float(line.split()[1])
                    return kb / 1024.0
    except OSError:
        pass
    return -1.0


_PERF_CSV_HEADER = [
    "wall_time",
    "success",
    "dets",
    "top_label",
    "top_conf",
    "pre_ms",
    "infer_ms",
    "post_ms",
    "total_ms",
    "frame_age_s",
    "rss_mb",
]


def append_perf_csv(
    csv_path: str,
    result: InferenceResult,
    frame_age_s: float,
    success: bool,
    rss_mb: Optional[float] = None,
    wall_time: Optional[float] = None,
) -> None:
    """Append one lightweight inference performance row to CSV (creates header if new)."""
    resolved = os.path.expanduser(csv_path)
    parent = os.path.dirname(resolved)
    if parent:
        os.makedirs(parent, exist_ok=True)
    write_header = not os.path.isfile(resolved) or os.path.getsize(resolved) == 0
    top = result.top
    row = [
        f"{time.time() if wall_time is None else wall_time:.3f}",
        int(bool(success)),
        len(result.detections),
        top.label if top else "none",
        f"{top.conf:.4f}" if top else "0.0000",
        f"{result.pre_ms:.2f}",
        f"{result.infer_ms:.2f}",
        f"{result.post_ms:.2f}",
        f"{result.total_ms:.2f}",
        f"{frame_age_s:.3f}",
        f"{read_process_rss_mb() if rss_mb is None else rss_mb:.1f}",
    ]
    with open(resolved, "a", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        if write_header:
            writer.writerow(_PERF_CSV_HEADER)
        writer.writerow(row)


class _CudaRuntime:
    """Minimal ctypes wrapper over libcudart.so.12 for buffer management and async memcpy."""

    def __init__(self) -> None:
        lib = None
        last_err: Optional[Exception] = None
        for name in (
            "libcudart.so.12",
            "libcudart.so",
            "/usr/local/cuda/lib64/libcudart.so.12",
            "/usr/local/cuda/targets/aarch64-linux/lib/libcudart.so.12",
        ):
            try:
                lib = ctypes.CDLL(name)
                break
            except OSError as exc:
                last_err = exc
        if lib is None:
            raise RuntimeError(f"Failed to load libcudart shared library: {last_err}")

        self._lib = lib
        self._lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self._lib.cudaMalloc.restype = ctypes.c_int

        self._lib.cudaFree.argtypes = [ctypes.c_void_p]
        self._lib.cudaFree.restype = ctypes.c_int

        self._lib.cudaMemcpyAsync.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self._lib.cudaMemcpyAsync.restype = ctypes.c_int

        self._lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self._lib.cudaStreamCreate.restype = ctypes.c_int

        self._lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self._lib.cudaStreamSynchronize.restype = ctypes.c_int

        self._lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self._lib.cudaStreamDestroy.restype = ctypes.c_int

    @staticmethod
    def _check(code: int, op: str) -> None:
        if code != 0:
            raise RuntimeError(f"CUDA {op} failed with error code {code}")

    def create_stream(self) -> ctypes.c_void_p:
        stream = ctypes.c_void_p()
        self._check(self._lib.cudaStreamCreate(ctypes.byref(stream)), "cudaStreamCreate")
        return stream

    def malloc(self, nbytes: int) -> ctypes.c_void_p:
        ptr = ctypes.c_void_p()
        self._check(self._lib.cudaMalloc(ctypes.byref(ptr), ctypes.c_size_t(nbytes)), "cudaMalloc")
        return ptr

    def memcpy_h2d_async(self, dst_dev: ctypes.c_void_p, src_host: np.ndarray, stream: ctypes.c_void_p) -> None:
        self._check(
            self._lib.cudaMemcpyAsync(
                dst_dev,
                ctypes.c_void_p(src_host.ctypes.data),
                ctypes.c_size_t(src_host.nbytes),
                CUDA_MEMCPY_HOST_TO_DEVICE,
                stream,
            ),
            "cudaMemcpyAsync(H2D)",
        )

    def memcpy_d2h_async(self, dst_host: np.ndarray, src_dev: ctypes.c_void_p, stream: ctypes.c_void_p) -> None:
        self._check(
            self._lib.cudaMemcpyAsync(
                ctypes.c_void_p(dst_host.ctypes.data),
                src_dev,
                ctypes.c_size_t(dst_host.nbytes),
                CUDA_MEMCPY_DEVICE_TO_HOST,
                stream,
            ),
            "cudaMemcpyAsync(D2H)",
        )

    def stream_sync(self, stream: ctypes.c_void_p) -> None:
        self._check(self._lib.cudaStreamSynchronize(stream), "cudaStreamSynchronize")

    def free(self, ptr: ctypes.c_void_p) -> None:
        if ptr and ptr.value:
            self._lib.cudaFree(ptr)

    def destroy_stream(self, stream: ctypes.c_void_p) -> None:
        if stream and stream.value:
            self._lib.cudaStreamDestroy(stream)


class TrtYolo11Engine:
    """TensorRT 10.x runtime wrapper for static-shape YOLO11 ONNX engines."""

    def __init__(
        self,
        engine_path: str,
        class_names: Sequence[str],
        conf_thres: float = 0.45,
        iou_thres: float = 0.50,
        agnostic_nms: bool = True,
        max_det: int = 50,
    ) -> None:
        assert_no_pytorch_loaded()
        resolved = os.path.expanduser(engine_path)
        if not os.path.isfile(resolved):
            raise FileNotFoundError(f"TensorRT engine not found: {resolved}")

        import tensorrt as trt  # Imported lazily so pure CPU unit tests run without TRT

        self.trt_version: str = trt.__version__
        major = int(self.trt_version.split(".")[0])
        if major < 10:
            raise RuntimeError(
                f"Expected TensorRT 10.x API (execute_async_v3), got TensorRT {self.trt_version}"
            )

        self.engine_path = resolved
        self.class_names = list(class_names)
        self.conf_thres = float(conf_thres)
        self.iou_thres = float(iou_thres)
        self.agnostic_nms = bool(agnostic_nms)
        self.max_det = int(max_det)

        self._cuda = _CudaRuntime()
        self._stream: Optional[ctypes.c_void_p] = None
        self._dev_buffers: Dict[str, ctypes.c_void_p] = {}
        self._host_outputs: Dict[str, np.ndarray] = {}

        self._logger = trt.Logger(trt.Logger.WARNING)
        self._runtime = trt.Runtime(self._logger)
        with open(resolved, "rb") as f:
            engine_bytes = f.read()
        self._engine = self._runtime.deserialize_cuda_engine(engine_bytes)
        if self._engine is None:
            raise RuntimeError(f"Failed to deserialize TensorRT engine: {resolved}")

        self._context = self._engine.create_execution_context()
        if self._context is None:
            raise RuntimeError("Failed to create TensorRT execution context")

        self._input_name: Optional[str] = None
        self._input_shape: Optional[Tuple[int, ...]] = None
        self._input_dtype: Optional[np.dtype] = None
        self._output_names: List[str] = []

        self._stream = self._cuda.create_stream()
        for i in range(self._engine.num_io_tensors):
            name = self._engine.get_tensor_name(i)
            mode = self._engine.get_tensor_mode(name)
            shape = tuple(int(d) for d in self._engine.get_tensor_shape(name))
            if any(d <= 0 for d in shape):
                raise ValueError(f"Dynamic tensor shape not supported in Phase 1: {name} -> {shape}")
            dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(name)))
            nbytes = int(np.prod(shape)) * dtype.itemsize
            dev_ptr = self._cuda.malloc(nbytes)
            self._dev_buffers[name] = dev_ptr
            if not self._context.set_tensor_address(name, int(dev_ptr.value)):
                raise RuntimeError(f"set_tensor_address failed for tensor '{name}'")

            if mode == trt.TensorIOMode.INPUT:
                if self._input_name is not None:
                    raise ValueError(f"Expected single input tensor, found multiple: {self._input_name}, {name}")
                self._input_name = name
                self._input_shape = shape
                self._input_dtype = dtype
            else:
                self._output_names.append(name)
                self._host_outputs[name] = np.empty(shape, dtype=dtype)

        if self._input_name is None or not self._output_names:
            raise RuntimeError("Engine must have exactly one input and at least one output tensor")

        if len(self._input_shape) != 4:
            raise ValueError(f"Expected NCHW input tensor, got {self._input_name}: {self._input_shape}")

        self.input_h = self._input_shape[2]
        self.input_w = self._input_shape[3]
        self.primary_output_name = self._output_names[0]
        self.primary_output_shape = tuple(self._host_outputs[self.primary_output_name].shape)
        assert_no_pytorch_loaded()

    def infer_raw(self, blob: np.ndarray) -> np.ndarray:
        """Run one synchronous GPU inference call and return the primary output array."""
        assert self._input_name is not None and self._input_dtype is not None and self._stream is not None
        inp = np.ascontiguousarray(blob, dtype=self._input_dtype)
        if tuple(inp.shape) != self._input_shape:
            raise ValueError(f"Input shape mismatch: got {inp.shape}, expected {self._input_shape}")

        self._cuda.memcpy_h2d_async(self._dev_buffers[self._input_name], inp, self._stream)
        ok = self._context.execute_async_v3(stream_handle=int(self._stream.value))
        if not ok:
            raise RuntimeError("TensorRT execute_async_v3 returned False")
        out_host = self._host_outputs[self.primary_output_name]
        self._cuda.memcpy_d2h_async(out_host, self._dev_buffers[self.primary_output_name], self._stream)
        self._cuda.stream_sync(self._stream)
        return out_host

    def warmup(self, runs: int = 3) -> None:
        assert self._input_shape is not None and self._input_dtype is not None
        dummy = np.zeros(self._input_shape, dtype=self._input_dtype)
        for _ in range(max(1, int(runs))):
            self.infer_raw(dummy)

    def detect_bgr(self, image_bgr: np.ndarray) -> InferenceResult:
        """Full preprocess + GPU TensorRT inference + postprocess pipeline."""
        t0 = time.perf_counter()
        blob, meta = letterbox_preprocess(image_bgr, target_size=(self.input_w, self.input_h))
        t1 = time.perf_counter()
        raw_out = self.infer_raw(blob)
        t2 = time.perf_counter()
        detections = decode_yolo11_output(
            raw_out,
            meta=meta,
            class_names=self.class_names,
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
            agnostic_nms=self.agnostic_nms,
            max_det=self.max_det,
        )
        t3 = time.perf_counter()
        return InferenceResult(
            detections=detections,
            pre_ms=(t1 - t0) * 1000.0,
            infer_ms=(t2 - t1) * 1000.0,
            post_ms=(t3 - t2) * 1000.0,
        )

    def close(self) -> None:
        if getattr(self, "_cuda", None) is None:
            return
        for ptr in getattr(self, "_dev_buffers", {}).values():
            self._cuda.free(ptr)
        self._dev_buffers.clear()
        stream = getattr(self, "_stream", None)
        if stream is not None:
            self._cuda.destroy_stream(stream)
            self._stream = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass
