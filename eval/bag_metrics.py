"""L4 rosbag2 离线量化评测核心库。

只读解析真机或 Gazebo 仿真录制的轻量白名单 rosbag2 数据包：
  - /tf, /tf_static (tf2_msgs/msg/TFMessage)
  - /patrol/status (std_msgs/msg/String)
  - /safety/estop (std_msgs/msg/Bool)
  - /cmd_vel (geometry_msgs/msg/Twist)

结合巡检航点 YAML 配置计算：
  - 各航点到点位置误差 (m) 与朝向误差 (deg)
  - 单圈巡检耗时 (s)
  - 任务成功率、重试与跳过统计、熔断告警计数
  - 安全急停触发次数、挂起时长与刹停延迟 (ms)
"""

from __future__ import annotations

from bisect import bisect_right
from collections import deque
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import re
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

STATUS_RE = re.compile(
    r"state=(?P<state>\S+)\s+"
    r"wp=\[(?P<wp_idx>\d+)/(?P<wp_total>\d+):(?P<wp_name>[^\]]+)\]\s+"
    r"dist_m=(?P<dist_m>-?\d+(?:\.\d+)?)\s+"
    r"retries=(?P<retries>\d+)/(?P<max_retries>\d+)\s+"
    r"lap=(?P<lap>\d+)/(?P<max_laps>\S+)\s+"
    r"done=(?P<done>\d+)\s+"
    r"skipped=(?P<skipped>\d+)\s+"
    r"estop=(?P<estop>true|false)\s+"
    r"estop_trips=(?P<estop_trips>\d+)\s+"
    r"fault=(?P<fault>\S+)\s+"
    r"led=(?P<led>\S+)"
)

ACTIVE_PATROL_STATES = frozenset({
    "NAVIGATING",
    "DWELLING",
    "PAUSED_BY_USER",
    "PAUSED_BY_SAFETY",
    "RESUME_WAIT",
})

DEFAULT_POS_ERROR_LIMIT_M = {"real": 0.25, "sim": 0.15}
DEFAULT_YAW_ERROR_LIMIT_DEG = 15.0
DEFAULT_TF_EXTRAPOLATION_NS = 500_000_000  # 0.5 s
EPOCH_ALIGNMENT_THRESHOLD_NS = 60_000_000_000  # 60 s


class BagReadError(RuntimeError):
    """rosbag2 读取或格式校验失败。"""


@dataclass(frozen=True)
class WaypointTarget:
    name: str
    x: float
    y: float
    yaw_deg: float


@dataclass(frozen=True)
class StatusEvent:
    timestamp_ns: int
    state: str
    wp_index: int
    wp_total: int
    wp_name: str
    dist_m: float
    retries: int
    max_retries: int
    lap: int
    max_laps: str
    done: int
    skipped: int
    estop: bool
    estop_trips: int
    fault: str
    led: str
    raw: str


@dataclass(frozen=True)
class Transform3D:
    tx: float
    ty: float
    tz: float
    qx: float
    qy: float
    qz: float
    qw: float


@dataclass(frozen=True)
class TransformSample:
    timestamp_ns: int
    parent_frame: str
    child_frame: str
    transform: Transform3D


@dataclass(frozen=True)
class EstopSample:
    timestamp_ns: int
    active: bool


@dataclass(frozen=True)
class CmdVelSample:
    timestamp_ns: int
    vx: float
    vy: float
    wz: float

    @property
    def is_zero(self) -> bool:
        return abs(self.vx) < 1e-3 and abs(self.vy) < 1e-3 and abs(self.wz) < 1e-3

    @property
    def speed_norm(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass
class WaypointVisitMetrics:
    lap: int
    wp_index: int
    wp_name: str
    arrival_time_ns: int
    arrival_rel_sec: float
    target_x: float
    target_y: float
    target_yaw_deg: float
    actual_x: Optional[float]
    actual_y: Optional[float]
    actual_yaw_deg: Optional[float]
    pos_error_m: Optional[float]
    yaw_error_deg: Optional[float]
    retries_used: int
    dwell_cmd_vel_max: Optional[float]
    tf_ok: bool


@dataclass
class LapMetrics:
    lap_index: int
    start_time_ns: int
    end_time_ns: int
    duration_sec: float
    complete: bool


@dataclass
class FaultEvent:
    timestamp_ns: int
    rel_sec: float
    reason: str
    wp_name: str


@dataclass
class BagData:
    bag_dir: str
    storage_id: str
    start_time_ns: int
    end_time_ns: int
    topic_counts: Dict[str, int]
    statuses: List[StatusEvent] = field(default_factory=list)
    tf_dynamic: List[TransformSample] = field(default_factory=list)
    tf_static: List[TransformSample] = field(default_factory=list)
    estop_samples: List[EstopSample] = field(default_factory=list)
    cmd_vel_samples: List[CmdVelSample] = field(default_factory=list)


@dataclass
class BagEvaluationReport:
    bag_dir: str
    storage_id: str
    env: str
    waypoints_path: str
    bag_duration_sec: float
    topic_counts: Dict[str, int]
    tf_chain_ok: bool
    waypoints_configured: int
    observed_done: int
    observed_skipped: int
    total_retry_events: int
    success_rate: float
    max_pos_error_m: Optional[float]
    mean_pos_error_m: Optional[float]
    max_yaw_error_deg: Optional[float]
    mean_yaw_error_deg: Optional[float]
    completed_laps: int
    mean_lap_time_sec: Optional[float]
    max_lap_time_sec: Optional[float]
    estop_trigger_count: int
    estop_total_sec: float
    estop_brake_latencies_ms: List[float]
    fault_events: List[FaultEvent]
    visits: List[WaypointVisitMetrics]
    laps: List[LapMetrics]
    warnings: List[str]

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def format_summary(self) -> str:
        lines = [
            "================ L4 Rosbag 离线量化评测报告 ================",
            f"Bag 目录       : {self.bag_dir} ({self.storage_id})",
            f"评测环境/航点  : env={self.env} | waypoints={self.waypoints_path}",
            f"录制时长       : {self.bag_duration_sec:.2f} s",
            f"话题计数       : {self.topic_counts}",
            f"TF 链路        : {'OK (map -> base_footprint)' if self.tf_chain_ok else 'MISSING/INCOMPLETE'}",
            f"任务成功率     : {self.success_rate * 100.0:.1f}% "
            f"(done={self.observed_done}, skipped={self.observed_skipped}, retries={self.total_retry_events})",
            f"完整圈数       : {self.completed_laps} "
            + (
                f"(mean={self.mean_lap_time_sec:.2f}s, max={self.max_lap_time_sec:.2f}s)"
                if self.mean_lap_time_sec is not None and self.max_lap_time_sec is not None
                else "(未观察到完整单圈闭环)"
            ),
            f"到点位置误差   : "
            + (
                f"mean={self.mean_pos_error_m:.4f} m, max={self.max_pos_error_m:.4f} m"
                if self.mean_pos_error_m is not None and self.max_pos_error_m is not None
                else "N/A"
            ),
            f"到点朝向误差   : "
            + (
                f"mean={self.mean_yaw_error_deg:.2f} deg, max={self.max_yaw_error_deg:.2f} deg"
                if self.mean_yaw_error_deg is not None and self.max_yaw_error_deg is not None
                else "N/A"
            ),
            f"安全急停统计   : triggers={self.estop_trigger_count}, total_hold={self.estop_total_sec:.2f} s"
            + (
                f", brake_latency_ms={[round(x, 1) for x in self.estop_brake_latencies_ms]}"
                if self.estop_brake_latencies_ms
                else ""
            ),
            f"故障锁死事件   : {len(self.fault_events)}"
            + (
                " -> " + ", ".join(f"{f.reason}@{f.wp_name}({f.rel_sec:.1f}s)" for f in self.fault_events)
                if self.fault_events
                else ""
            ),
        ]
        if self.visits:
            lines.append("---------------- 各航点到点明细 ----------------")
            lines.append(
                f"{'Lap':>3} {'Idx':>3} {'Waypoint':<16} {'t(s)':>7} "
                f"{'PosErr(m)':>9} {'YawErr(deg)':>11} {'Retry':>5} {'DwellMaxV':>9}"
            )
            for v in self.visits:
                pos_s = f"{v.pos_error_m:.4f}" if v.pos_error_m is not None else "TF_FAIL"
                yaw_s = f"{v.yaw_error_deg:.2f}" if v.yaw_error_deg is not None else "TF_FAIL"
                dv_s = f"{v.dwell_cmd_vel_max:.3f}" if v.dwell_cmd_vel_max is not None else "-"
                lines.append(
                    f"{v.lap:>3} {v.wp_index:>3} {v.wp_name:<16} {v.arrival_rel_sec:>7.2f} "
                    f"{pos_s:>9} {yaw_s:>11} {v.retries_used:>5} {dv_s:>9}"
                )
        if self.warnings:
            lines.append("---------------- 诊断告警 ----------------")
            for w in self.warnings:
                lines.append(f"  [WARN] {w}")
        lines.append("============================================================")
        return "\n".join(lines)


# ---- 数学与 TF 几何工具 ----

def normalize_angle_rad(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def normalize_angle_deg(deg: float) -> float:
    return math.degrees(normalize_angle_rad(math.radians(deg)))


def _normalize_quat(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float, float]:
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    inv = 1.0 / norm
    return (qx * inv, qy * inv, qz * inv, qw * inv)


def _quat_multiply(
    q1: Tuple[float, float, float, float],
    q2: Tuple[float, float, float, float],
) -> Tuple[float, float, float, float]:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_conjugate(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    return (-q[0], -q[1], -q[2], q[3])


def _rotate_vector(
    q: Tuple[float, float, float, float],
    v: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    qv = (v[0], v[1], v[2], 0.0)
    res = _quat_multiply(_quat_multiply(q, qv), _quat_conjugate(q))
    return (res[0], res[1], res[2])


def _slerp(
    q1: Tuple[float, float, float, float],
    q2: Tuple[float, float, float, float],
    alpha: float,
) -> Tuple[float, float, float, float]:
    x1, y1, z1, w1 = _normalize_quat(*q1)
    x2, y2, z2, w2 = _normalize_quat(*q2)
    dot = x1 * x2 + y1 * y2 + z1 * z2 + w1 * w2
    if dot < 0.0:
        dot = -dot
        x2, y2, z2, w2 = -x2, -y2, -z2, -w2
    if dot > 0.9995:
        return _normalize_quat(
            x1 + alpha * (x2 - x1),
            y1 + alpha * (y2 - y1),
            z1 + alpha * (z2 - z1),
            w1 + alpha * (w2 - w1),
        )
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * alpha
    sin_theta = math.sin(theta)
    s1 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s2 = sin_theta / sin_theta_0
    return _normalize_quat(
        s1 * x1 + s2 * x2,
        s1 * y1 + s2 * y2,
        s1 * z1 + s2 * z2,
        s1 * w1 + s2 * w2,
    )


def compose_transform(a_to_b: Transform3D, b_to_c: Transform3D) -> Transform3D:
    qa = _normalize_quat(a_to_b.qx, a_to_b.qy, a_to_b.qz, a_to_b.qw)
    qb = _normalize_quat(b_to_c.qx, b_to_c.qy, b_to_c.qz, b_to_c.qw)
    rx, ry, rz = _rotate_vector(qa, (b_to_c.tx, b_to_c.ty, b_to_c.tz))
    qx, qy, qz, qw = _quat_multiply(qa, qb)
    return Transform3D(
        tx=a_to_b.tx + rx,
        ty=a_to_b.ty + ry,
        tz=a_to_b.tz + rz,
        qx=qx,
        qy=qy,
        qz=qz,
        qw=qw,
    )


def invert_transform(tf: Transform3D) -> Transform3D:
    q_inv = _quat_conjugate(_normalize_quat(tf.qx, tf.qy, tf.qz, tf.qw))
    rx, ry, rz = _rotate_vector(q_inv, (-tf.tx, -tf.ty, -tf.tz))
    return Transform3D(
        tx=rx,
        ty=ry,
        tz=rz,
        qx=q_inv[0],
        qy=q_inv[1],
        qz=q_inv[2],
        qw=q_inv[3],
    )


def transform_to_pose_2d(tf: Transform3D) -> Tuple[float, float, float]:
    """返回 (x_m, y_m, yaw_deg)。"""
    qx, qy, qz, qw = _normalize_quat(tf.qx, tf.qy, tf.qz, tf.qw)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return (tf.tx, tf.ty, yaw_deg)


def yaw_deg_to_quat(yaw_deg: float) -> Tuple[float, float, float, float]:
    half = math.radians(yaw_deg) * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


class TFBuffer:
    """离线时间序列 TF 缓冲器，支持静态变换、动态线性/Slerp 插值与任意连通链路级联。"""

    def __init__(
        self,
        dynamic_samples: Iterable[TransformSample] = (),
        static_samples: Iterable[TransformSample] = (),
        max_extrapolation_ns: int = DEFAULT_TF_EXTRAPOLATION_NS,
    ) -> None:
        self._max_extrapolation_ns = max_extrapolation_ns
        self._static_edges: Dict[Tuple[str, str], Transform3D] = {}
        self._dynamic_edges: Dict[Tuple[str, str], List[Tuple[int, Transform3D]]] = {}
        self._dynamic_ts: Dict[Tuple[str, str], List[int]] = {}
        self._adjacency: Dict[str, List[Tuple[str, bool, bool]]] = {}

        for s in static_samples:
            parent = s.parent_frame.lstrip("/")
            child = s.child_frame.lstrip("/")
            if parent and child and parent != child:
                self._static_edges[(parent, child)] = s.transform

        grouped: Dict[Tuple[str, str], List[Tuple[int, Transform3D]]] = {}
        for s in dynamic_samples:
            parent = s.parent_frame.lstrip("/")
            child = s.child_frame.lstrip("/")
            if parent and child and parent != child:
                grouped.setdefault((parent, child), []).append((s.timestamp_ns, s.transform))

        for edge, seq in grouped.items():
            seq.sort(key=lambda item: item[0])
            self._dynamic_edges[edge] = seq
            self._dynamic_ts[edge] = [item[0] for item in seq]

        # 构建无向邻接表：(neighbor, is_static, invert)
        seen_neighbors: Dict[str, set] = {}
        for (parent, child) in self._static_edges:
            self._add_adj(parent, child, is_static=True, invert=False, seen=seen_neighbors)
            self._add_adj(child, parent, is_static=True, invert=True, seen=seen_neighbors)
        for (parent, child) in self._dynamic_edges:
            self._add_adj(parent, child, is_static=False, invert=False, seen=seen_neighbors)
            self._add_adj(child, parent, is_static=False, invert=True, seen=seen_neighbors)

    def _add_adj(
        self,
        src: str,
        dst: str,
        is_static: bool,
        invert: bool,
        seen: Dict[str, set],
    ) -> None:
        key = (dst, is_static, invert)
        bucket = seen.setdefault(src, set())
        if key not in bucket:
            bucket.add(key)
            self._adjacency.setdefault(src, []).append(key)

    def _eval_dynamic_edge(
        self,
        edge: Tuple[str, str],
        query_ns: int,
    ) -> Optional[Transform3D]:
        seq = self._dynamic_edges.get(edge)
        ts_list = self._dynamic_ts.get(edge)
        if not seq or not ts_list:
            return None

        idx = bisect_right(ts_list, query_ns)
        if idx == 0:
            t0, tf0 = seq[0]
            if (t0 - query_ns) <= self._max_extrapolation_ns:
                return tf0
            return None
        if idx >= len(seq):
            tn, tfn = seq[-1]
            if (query_ns - tn) <= self._max_extrapolation_ns:
                return tfn
            return None

        t0, tf0 = seq[idx - 1]
        t1, tf1 = seq[idx]
        if t1 <= t0:
            return tf0
        alpha = (query_ns - t0) / float(t1 - t0)
        qx, qy, qz, qw = _slerp(
            (tf0.qx, tf0.qy, tf0.qz, tf0.qw),
            (tf1.qx, tf1.qy, tf1.qz, tf1.qw),
            alpha,
        )
        return Transform3D(
            tx=tf0.tx + alpha * (tf1.tx - tf0.tx),
            ty=tf0.ty + alpha * (tf1.ty - tf0.ty),
            tz=tf0.tz + alpha * (tf1.tz - tf0.tz),
            qx=qx,
            qy=qy,
            qz=qz,
            qw=qw,
        )

    def lookup_transform(
        self,
        target_frame: str,
        source_frame: str,
        query_ns: int,
    ) -> Optional[Transform3D]:
        tgt = target_frame.lstrip("/")
        src = source_frame.lstrip("/")
        if tgt == src:
            return Transform3D(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        if tgt not in self._adjacency or src not in self._adjacency:
            return None

        # BFS 查找最短静态/动态边路径
        queue: deque[str] = deque([tgt])
        parent_map: Dict[str, Optional[Tuple[str, bool, bool]]] = {tgt: None}
        while queue:
            cur = queue.popleft()
            if cur == src:
                break
            for nxt, is_static, inv in self._adjacency.get(cur, ()):
                if nxt not in parent_map:
                    parent_map[nxt] = (cur, is_static, inv)
                    queue.append(nxt)

        if src not in parent_map:
            return None

        steps: List[Tuple[str, str, bool, bool]] = []
        node = src
        while True:
            step = parent_map[node]
            if step is None:
                break
            prev_node, is_static, inv = step
            steps.append((prev_node, node, is_static, inv))
            node = prev_node
        steps.reverse()

        acc = Transform3D(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        for u, v, is_static, inv in steps:
            edge = (v, u) if inv else (u, v)
            tf = self._static_edges[edge] if is_static else self._eval_dynamic_edge(edge, query_ns)
            if tf is None:
                return None
            if inv:
                tf = invert_transform(tf)
            acc = compose_transform(acc, tf)
        return acc

    def lookup_pose_2d(
        self,
        target_frame: str,
        source_frame: str,
        query_ns: int,
    ) -> Optional[Tuple[float, float, float]]:
        tf = self.lookup_transform(target_frame, source_frame, query_ns)
        if tf is None:
            return None
        return transform_to_pose_2d(tf)


# ---- 状态流与 YAML 解析 ----

def parse_status_text(raw: str, timestamp_ns: int) -> Optional[StatusEvent]:
    m = STATUS_RE.search(raw)
    if not m:
        return None
    return StatusEvent(
        timestamp_ns=timestamp_ns,
        state=m.group("state"),
        wp_index=int(m.group("wp_idx")),
        wp_total=int(m.group("wp_total")),
        wp_name=m.group("wp_name"),
        dist_m=float(m.group("dist_m")),
        retries=int(m.group("retries")),
        max_retries=int(m.group("max_retries")),
        lap=int(m.group("lap")),
        max_laps=m.group("max_laps"),
        done=int(m.group("done")),
        skipped=int(m.group("skipped")),
        estop=(m.group("estop") == "true"),
        estop_trips=int(m.group("estop_trips")),
        fault=m.group("fault"),
        led=m.group("led"),
        raw=raw,
    )


def load_waypoints_yaml(path: Path) -> List[WaypointTarget]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"航点 YAML 格式无效：{path}")

    params = data
    if "patrol_scheduler_node" in data and isinstance(data["patrol_scheduler_node"], dict):
        params = data["patrol_scheduler_node"].get("ros__parameters", {})

    names = params.get("waypoint_names")
    xs = params.get("waypoint_x")
    ys = params.get("waypoint_y")
    yaws = params.get("waypoint_yaw_deg")
    if not (isinstance(names, list) and isinstance(xs, list) and isinstance(ys, list) and isinstance(yaws, list)):
        raise ValueError(f"航点 YAML 缺少 waypoint_names/x/y/yaw_deg 列表：{path}")
    if not (len(names) == len(xs) == len(ys) == len(yaws)) or not names:
        raise ValueError(f"航点 YAML 数组长度不一致或为空：{path}")

    return [
        WaypointTarget(
            name=str(n),
            x=float(x),
            y=float(y),
            yaw_deg=float(yaw),
        )
        for n, x, y, yaw in zip(names, xs, ys, yaws)
    ]


def _find_config_candidates(filename: str) -> List[Path]:
    eval_dir = Path(__file__).resolve().parent
    repo_root = eval_dir.parent
    candidates = [
        repo_root / "src" / "17_patrol_scheduler" / "config" / filename,
        repo_root / "src" / "patrol_scheduler" / "config" / filename,
        repo_root / "install" / "patrol_scheduler" / "share" / "patrol_scheduler" / "config" / filename,
        Path.home() / "zpc_ws" / "src" / "patrol_scheduler" / "config" / filename,
        Path.home() / "zpc_ws" / "install" / "patrol_scheduler" / "share" / "patrol_scheduler" / "config" / filename,
    ]
    return [p for p in candidates if p.is_file()]


def resolve_waypoints_and_env(
    statuses: Sequence[StatusEvent],
    waypoints_path: Optional[str] = None,
    env: str = "auto",
) -> Tuple[List[WaypointTarget], str, str]:
    """根据显式参数或 bag 内航点名自动定位航点真值与环境类型（real/sim）。"""
    if waypoints_path:
        p = Path(waypoints_path).expanduser().resolve()
        if not p.is_file():
            raise FileNotFoundError(f"指定的航点配置文件不存在：{p}")
        wps = load_waypoints_yaml(p)
        resolved_env = env
        if resolved_env == "auto":
            resolved_env = "sim" if "sim" in p.name.lower() else "real"
        return wps, resolved_env, str(p)

    real_candidates = _find_config_candidates("waypoints_lab_v4.yaml")
    sim_candidates = _find_config_candidates("waypoints_sim.yaml")

    if env == "real" and real_candidates:
        return load_waypoints_yaml(real_candidates[0]), "real", str(real_candidates[0])
    if env == "sim" and sim_candidates:
        return load_waypoints_yaml(sim_candidates[0]), "sim", str(sim_candidates[0])

    observed_names = {s.wp_name for s in statuses if s.wp_name and s.wp_name != "none"}
    best_match: Optional[Tuple[int, str, Path, List[WaypointTarget]]] = None
    for env_tag, paths in (("real", real_candidates), ("sim", sim_candidates)):
        if not paths:
            continue
        wps = load_waypoints_yaml(paths[0])
        wp_names = {w.name for w in wps}
        overlap = len(observed_names & wp_names)
        if best_match is None or overlap > best_match[0]:
            best_match = (overlap, env_tag, paths[0], wps)

    if best_match is not None:
        _, inferred_env, cfg_path, wps = best_match
        return wps, (inferred_env if env == "auto" else env), str(cfg_path)

    raise FileNotFoundError(
        "未能自动定位航点配置文件（waypoints_lab_v4.yaml / waypoints_sim.yaml），请通过 --waypoints 显式指定。"
    )


# ---- rosbag2 离线读取 ----

def _detect_storage_id(bag_path: Path) -> str:
    meta_file = bag_path / "metadata.yaml"
    if not meta_file.is_file():
        raise BagReadError(
            f"未找到 {meta_file}（若录包异常中断未封口，请先执行: ros2 bag reindex {bag_path}）"
        )
    meta = yaml.safe_load(meta_file.read_text(encoding="utf-8")) or {}
    info = meta.get("rosbag2_bagfile_information", {})
    storage_id = info.get("storage_identifier")
    if isinstance(storage_id, str) and storage_id:
        return storage_id
    if list(bag_path.glob("*.mcap")):
        return "mcap"
    if list(bag_path.glob("*.db3")):
        return "sqlite3"
    raise BagReadError(f"无法从 {meta_file} 识别 rosbag2 存储格式，也未发现 .db3/.mcap 文件")


def _stamp_to_ns(stamp: Any) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _select_tf_timestamp_ns(header_stamp_ns: int, bag_ts_ns: int) -> int:
    """真机下 header.stamp 与 bag_ts 对齐；若 Gazebo 仿真时间与墙钟不在同一纪元则回退 bag_ts。"""
    if header_stamp_ns <= 0:
        return bag_ts_ns
    if abs(header_stamp_ns - bag_ts_ns) <= EPOCH_ALIGNMENT_THRESHOLD_NS:
        return header_stamp_ns
    return bag_ts_ns


def read_rosbag2(bag_dir: str | Path) -> BagData:
    bag_path = Path(bag_dir).expanduser().resolve()
    if not bag_path.is_dir():
        raise BagReadError(f"Bag 目录不存在：{bag_path}")

    storage_id = _detect_storage_id(bag_path)

    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise BagReadError(
            f"缺少 rosbag2_py / rclpy 离线解析依赖（请在 ROS 2 Humble 环境下运行）：{exc}"
        ) from exc

    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(
            rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr",
                output_serialization_format="cdr",
            ),
        )
    except Exception as exc:
        raise BagReadError(
            f"打开 rosbag2 失败（可先尝试 ros2 bag reindex {bag_path}）：{exc}"
        ) from exc

    type_map: Dict[str, Any] = {}
    topic_counts: Dict[str, int] = {}
    for topic_meta in reader.get_all_topics_and_types():
        topic_counts[topic_meta.name] = 0
        try:
            type_map[topic_meta.name] = get_message(topic_meta.type)
        except Exception:
            pass

    statuses: List[StatusEvent] = []
    tf_dynamic: List[TransformSample] = []
    tf_static: List[TransformSample] = []
    estop_samples: List[EstopSample] = []
    cmd_vel_samples: List[CmdVelSample] = []
    min_ts: Optional[int] = None
    max_ts: Optional[int] = None

    target_topics = {"/tf", "/tf_static", "/patrol/status", "/safety/estop", "/cmd_vel"}

    while reader.has_next():
        topic, serialized, bag_ts_ns = reader.read_next()
        topic_counts[topic] = topic_counts.get(topic, 0) + 1
        if min_ts is None or bag_ts_ns < min_ts:
            min_ts = bag_ts_ns
        if max_ts is None or bag_ts_ns > max_ts:
            max_ts = bag_ts_ns

        if topic not in target_topics or topic not in type_map:
            continue

        msg = deserialize_message(serialized, type_map[topic])

        if topic == "/patrol/status":
            ev = parse_status_text(msg.data, bag_ts_ns)
            if ev is not None:
                statuses.append(ev)
        elif topic in ("/tf", "/tf_static"):
            out_list = tf_static if topic == "/tf_static" else tf_dynamic
            for tf_stamped in msg.transforms:
                hdr_ns = _stamp_to_ns(tf_stamped.header.stamp)
                ts_ns = bag_ts_ns if topic == "/tf_static" else _select_tf_timestamp_ns(hdr_ns, bag_ts_ns)
                tr = tf_stamped.transform
                out_list.append(
                    TransformSample(
                        timestamp_ns=ts_ns,
                        parent_frame=tf_stamped.header.frame_id,
                        child_frame=tf_stamped.child_frame_id,
                        transform=Transform3D(
                            tx=float(tr.translation.x),
                            ty=float(tr.translation.y),
                            tz=float(tr.translation.z),
                            qx=float(tr.rotation.x),
                            qy=float(tr.rotation.y),
                            qz=float(tr.rotation.z),
                            qw=float(tr.rotation.w),
                        ),
                    )
                )
        elif topic == "/safety/estop":
            estop_samples.append(EstopSample(timestamp_ns=bag_ts_ns, active=bool(msg.data)))
        elif topic == "/cmd_vel":
            cmd_vel_samples.append(
                CmdVelSample(
                    timestamp_ns=bag_ts_ns,
                    vx=float(msg.linear.x),
                    vy=float(msg.linear.y),
                    wz=float(msg.angular.z),
                )
            )

    return BagData(
        bag_dir=str(bag_path),
        storage_id=storage_id,
        start_time_ns=min_ts or 0,
        end_time_ns=max_ts or 0,
        topic_counts=topic_counts,
        statuses=statuses,
        tf_dynamic=tf_dynamic,
        tf_static=tf_static,
        estop_samples=estop_samples,
        cmd_vel_samples=cmd_vel_samples,
    )


# ---- 量化指标计算 ----

def _analyze_estop_and_braking(
    estop_samples: Sequence[EstopSample],
    cmd_vel_samples: Sequence[CmdVelSample],
    bag_end_ns: int,
) -> Tuple[int, float, List[float]]:
    if not estop_samples:
        return 0, 0.0, []

    ordered_estop = sorted(estop_samples, key=lambda s: s.timestamp_ns)
    ordered_cmd = sorted(cmd_vel_samples, key=lambda s: s.timestamp_ns)
    cmd_ts = [c.timestamp_ns for c in ordered_cmd]

    triggers: List[int] = []
    active_start_ns: Optional[int] = None
    total_active_ns = 0
    prev_active = False

    for sample in ordered_estop:
        if sample.active and not prev_active:
            triggers.append(sample.timestamp_ns)
            active_start_ns = sample.timestamp_ns
        elif not sample.active and prev_active and active_start_ns is not None:
            total_active_ns += max(0, sample.timestamp_ns - active_start_ns)
            active_start_ns = None
        prev_active = sample.active

    if prev_active and active_start_ns is not None:
        total_active_ns += max(0, bag_end_ns - active_start_ns)

    latencies_ms: List[float] = []
    if ordered_cmd:
        for trig_ns in triggers:
            idx = bisect_right(cmd_ts, trig_ns - 1)
            # 仅当触发前 0.5s 内有非零运动指令，才计算刹停响应延迟
            had_motion = any(
                (trig_ns - 500_000_000) <= c.timestamp_ns <= trig_ns and not c.is_zero
                for c in ordered_cmd[max(0, idx - 25):min(len(ordered_cmd), idx + 1)]
            )
            if not had_motion:
                continue
            for c in ordered_cmd[idx:]:
                if (c.timestamp_ns - trig_ns) > 2_000_000_000:
                    break
                if c.is_zero:
                    latencies_ms.append((c.timestamp_ns - trig_ns) / 1e6)
                    break

    return len(triggers), total_active_ns / 1e9, latencies_ms


def _max_dwell_speed(
    cmd_vel_samples: Sequence[CmdVelSample],
    cmd_ts: Sequence[int],
    arrival_ns: int,
) -> Optional[float]:
    if not cmd_vel_samples:
        return None
    # 到点进入 DWELLING 后留 0.25 s 减速余量，检查 [t+0.25s, t+1.8s] 是否刹停
    lo = bisect_right(cmd_ts, arrival_ns + 250_000_000)
    hi = bisect_right(cmd_ts, arrival_ns + 1_800_000_000)
    window = cmd_vel_samples[lo:hi]
    if not window:
        return None
    return max(c.speed_norm for c in window)


def evaluate_bag_data(
    bag: BagData,
    waypoints: Sequence[WaypointTarget],
    env: str = "real",
    waypoints_path: str = "<memory>",
    target_frame: str = "map",
    base_frame: str = "base_footprint",
) -> BagEvaluationReport:
    warnings: List[str] = []
    statuses = sorted(bag.statuses, key=lambda s: s.timestamp_ns)
    ordered_cmd = sorted(bag.cmd_vel_samples, key=lambda c: c.timestamp_ns)
    cmd_ts = [c.timestamp_ns for c in ordered_cmd]

    wp_by_name = {w.name: w for w in waypoints}
    tf_buffer = TFBuffer(bag.tf_dynamic, bag.tf_static)

    if bag.topic_counts.get("/tf", 0) == 0:
        warnings.append("bag 中 /tf 消息数为 0，无法重建轨迹")
    if bag.topic_counts.get("/tf_static", 0) == 0:
        warnings.append("bag 中 /tf_static 消息数为 0（若仅需 map->odom->base_footprint 动态链路可忽略）")
    if not statuses:
        warnings.append("bag 中未解析到任何有效 /patrol/status 帧")

    t0_ns = bag.start_time_ns or (statuses[0].timestamp_ns if statuses else 0)
    bag_end_ns = bag.end_time_ns or (statuses[-1].timestamp_ns if statuses else t0_ns)
    bag_duration_sec = max(0.0, (bag_end_ns - t0_ns) / 1e9)

    visits: List[WaypointVisitMetrics] = []
    laps: List[LapMetrics] = []
    fault_events: List[FaultEvent] = []

    observed_done = 0
    observed_skipped = 0
    total_retry_events = 0
    lap_start_ns: Optional[int] = None
    lap_started_at_wp1 = False
    current_lap_idx: Optional[int] = None

    prev: Optional[StatusEvent] = None
    for cur in statuses:
        # 追踪单圈起点：当前 lap 首次进入运行态
        if lap_start_ns is None and cur.state in ACTIVE_PATROL_STATES:
            lap_start_ns = cur.timestamp_ns
            current_lap_idx = cur.lap
            lap_started_at_wp1 = (cur.wp_index == 1 and cur.state == "NAVIGATING")

        if prev is not None:
            if cur.retries > prev.retries:
                total_retry_events += (cur.retries - prev.retries)
            if cur.skipped > prev.skipped:
                observed_skipped += (cur.skipped - prev.skipped)

            # 航点到达判定：done 递增（PatrolCore::onGoalResult(SUCCEEDED) 立即递增并强刷发布）
            if cur.done > prev.done:
                observed_done += (cur.done - prev.done)
                if cur.state == "DWELLING":
                    arrived_idx = cur.wp_index
                    arrived_name = cur.wp_name
                    arrived_lap = cur.lap + 1
                else:
                    # dwell_time_sec == 0 时立即推进到下一点或 COMPLETED
                    arrived_idx = prev.wp_index
                    arrived_name = prev.wp_name
                    arrived_lap = prev.lap + 1

                target = wp_by_name.get(arrived_name)
                if target is None and 1 <= arrived_idx <= len(waypoints):
                    target = waypoints[arrived_idx - 1]
                    warnings.append(
                        f"状态航点名 '{arrived_name}' 与配置不符，按序号 [{arrived_idx}] 回退至 '{target.name}'"
                    )

                if target is not None:
                    pose = tf_buffer.lookup_pose_2d(target_frame, base_frame, cur.timestamp_ns)
                    if pose is not None:
                        ax, ay, ayaw = pose
                        pos_err = math.hypot(ax - target.x, ay - target.y)
                        yaw_err = abs(normalize_angle_deg(ayaw - target.yaw_deg))
                        tf_ok = True
                    else:
                        ax = ay = ayaw = pos_err = yaw_err = None
                        tf_ok = False
                        warnings.append(
                            f"航点 [{arrived_idx}:{arrived_name}] 在 t={(cur.timestamp_ns - t0_ns) / 1e9:.2f}s 处 TF 查表失败"
                        )

                    visits.append(
                        WaypointVisitMetrics(
                            lap=arrived_lap,
                            wp_index=arrived_idx,
                            wp_name=arrived_name,
                            arrival_time_ns=cur.timestamp_ns,
                            arrival_rel_sec=(cur.timestamp_ns - t0_ns) / 1e9,
                            target_x=target.x,
                            target_y=target.y,
                            target_yaw_deg=target.yaw_deg,
                            actual_x=ax,
                            actual_y=ay,
                            actual_yaw_deg=ayaw,
                            pos_error_m=pos_err,
                            yaw_error_deg=yaw_err,
                            retries_used=prev.retries,
                            dwell_cmd_vel_max=_max_dwell_speed(ordered_cmd, cmd_ts, cur.timestamp_ns),
                            tf_ok=tf_ok,
                        )
                    )

            # 单圈结束判定：advanceWaypointOrFinish 完成一整圈时 lap 递增
            if cur.lap > prev.lap and lap_start_ns is not None:
                laps.append(
                    LapMetrics(
                        lap_index=prev.lap + 1,
                        start_time_ns=lap_start_ns,
                        end_time_ns=cur.timestamp_ns,
                        duration_sec=max(0.0, (cur.timestamp_ns - lap_start_ns) / 1e9),
                        complete=lap_started_at_wp1,
                    )
                )
                lap_start_ns = cur.timestamp_ns if cur.state in ACTIVE_PATROL_STATES else None
                current_lap_idx = cur.lap
                lap_started_at_wp1 = (cur.wp_index == 1 and cur.state == "NAVIGATING")

        if cur.state == "FAULT_LOCKED" and (prev is None or prev.state != "FAULT_LOCKED"):
            fault_events.append(
                FaultEvent(
                    timestamp_ns=cur.timestamp_ns,
                    rel_sec=(cur.timestamp_ns - t0_ns) / 1e9,
                    reason=cur.fault,
                    wp_name=cur.wp_name,
                )
            )

        prev = cur

    # 兜底：若录包从半路开始且未观测到 done 递增，回退读取末帧计数
    if observed_done == 0 and observed_skipped == 0 and statuses:
        last_st = statuses[-1]
        if last_st.done > 0 or last_st.skipped > 0:
            observed_done = last_st.done
            observed_skipped = last_st.skipped
            warnings.append("未观测到 done 增量边沿（可能从中间开始录包），已回退使用末帧 done/skipped 计数")

    completed_laps_list = [l for l in laps if l.complete]
    if not completed_laps_list and laps:
        completed_laps_list = laps
    if any(not l.complete for l in laps):
        warnings.append("录包可能未覆盖第 1 航点起点，部分圈次耗时仅反映已录制片段")

    wp_total = statuses[-1].wp_total if statuses and statuses[-1].wp_total > 0 else len(waypoints)
    expected_visits = wp_total * max(1, len(completed_laps_list))
    denominator = max(expected_visits, observed_done + observed_skipped)
    success_rate = (observed_done / denominator) if denominator > 0 else 0.0

    pos_errors = [v.pos_error_m for v in visits if v.pos_error_m is not None]
    yaw_errors = [v.yaw_error_deg for v in visits if v.yaw_error_deg is not None]
    lap_times = [l.duration_sec for l in completed_laps_list]

    estop_triggers, estop_total_sec, estop_latencies_ms = _analyze_estop_and_braking(
        bag.estop_samples, ordered_cmd, bag_end_ns
    )

    tf_chain_ok = (
        bool(visits) and all(v.tf_ok for v in visits)
    ) or (
        bool(statuses) and tf_buffer.lookup_pose_2d(target_frame, base_frame, statuses[-1].timestamp_ns) is not None
    )

    return BagEvaluationReport(
        bag_dir=bag.bag_dir,
        storage_id=bag.storage_id,
        env=env,
        waypoints_path=waypoints_path,
        bag_duration_sec=bag_duration_sec,
        topic_counts=dict(bag.topic_counts),
        tf_chain_ok=tf_chain_ok,
        waypoints_configured=len(waypoints),
        observed_done=observed_done,
        observed_skipped=observed_skipped,
        total_retry_events=total_retry_events,
        success_rate=success_rate,
        max_pos_error_m=max(pos_errors) if pos_errors else None,
        mean_pos_error_m=(sum(pos_errors) / len(pos_errors)) if pos_errors else None,
        max_yaw_error_deg=max(yaw_errors) if yaw_errors else None,
        mean_yaw_error_deg=(sum(yaw_errors) / len(yaw_errors)) if yaw_errors else None,
        completed_laps=len(completed_laps_list),
        mean_lap_time_sec=(sum(lap_times) / len(lap_times)) if lap_times else None,
        max_lap_time_sec=max(lap_times) if lap_times else None,
        estop_trigger_count=estop_triggers,
        estop_total_sec=estop_total_sec,
        estop_brake_latencies_ms=estop_latencies_ms,
        fault_events=fault_events,
        visits=visits,
        laps=laps,
        warnings=warnings,
    )


def evaluate_bag_path(
    bag_dir: str | Path,
    waypoints_path: Optional[str] = None,
    env: str = "auto",
) -> BagEvaluationReport:
    bag = read_rosbag2(bag_dir)
    wps, resolved_env, resolved_wp_path = resolve_waypoints_and_env(
        bag.statuses, waypoints_path=waypoints_path, env=env
    )
    return evaluate_bag_data(
        bag,
        waypoints=wps,
        env=resolved_env,
        waypoints_path=resolved_wp_path,
    )


def save_report_json(report: BagEvaluationReport, output_path: str | Path) -> Path:
    out = Path(output_path).expanduser().resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report.to_dict(), ensure_ascii=False, indent=2), encoding="utf-8")
    return out
