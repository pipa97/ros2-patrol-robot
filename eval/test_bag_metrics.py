"""L4 rosbag2 离线量化评测与 TDD 测试套件。

用法：
  # 1. 仅跑 TDD 单元测试（含 rosbag2_py 真实写包→读包闭环测试，无需传入 --bag）：
  python3 -m pytest eval/test_bag_metrics.py -v -s

  # 2. 对实录或仿真 rosbag2 执行离线量化评测与阈值断言：
  python3 -m pytest eval/test_bag_metrics.py --bag eval/bags/real_patrol_<ts> -v -s

  # 3. 覆盖环境阈值或导出 JSON 报告：
  python3 -m pytest eval/test_bag_metrics.py --bag eval/bags/sim_patrol_<ts> \\
    --env sim --min-success-rate 0.95 --max-lap-time 120 --report-json eval/reports/sim.json -v -s
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Optional

import pytest

EVAL_DIR = Path(__file__).resolve().parent
if str(EVAL_DIR) not in sys.path:
    sys.path.insert(0, str(EVAL_DIR))

from bag_metrics import (  # noqa: E402
    DEFAULT_POS_ERROR_LIMIT_M,
    BagData,
    BagEvaluationReport,
    BagReadError,
    CmdVelSample,
    EstopSample,
    StatusEvent,
    TFBuffer,
    Transform3D,
    TransformSample,
    WaypointTarget,
    _select_tf_timestamp_ns,
    evaluate_bag_data,
    evaluate_bag_path,
    parse_status_text,
    save_report_json,
    yaw_deg_to_quat,
)


def _make_status(
    ts_sec: float,
    state: str,
    wp_idx: int,
    wp_total: int,
    wp_name: str,
    *,
    dist_m: float = 0.0,
    retries: int = 0,
    max_retries: int = 2,
    lap: int = 0,
    max_laps: str = "1",
    done: int = 0,
    skipped: int = 0,
    estop: bool = False,
    estop_trips: int = 0,
    fault: str = "none",
    led: str = "off",
) -> StatusEvent:
    ts_ns = int(round(ts_sec * 1e9))
    raw = (
        f"state={state} wp=[{wp_idx}/{wp_total}:{wp_name}] dist_m={dist_m:.2f} "
        f"retries={retries}/{max_retries} lap={lap}/{max_laps} done={done} "
        f"skipped={skipped} estop={'true' if estop else 'false'} "
        f"estop_trips={estop_trips} fault={fault} led={led}"
    )
    parsed = parse_status_text(raw, ts_ns)
    assert parsed is not None
    return parsed


def _make_tf(
    ts_sec: float,
    parent: str,
    child: str,
    x: float,
    y: float,
    yaw_deg: float,
) -> TransformSample:
    qx, qy, qz, qw = yaw_deg_to_quat(yaw_deg)
    return TransformSample(
        timestamp_ns=int(round(ts_sec * 1e9)),
        parent_frame=parent,
        child_frame=child,
        transform=Transform3D(tx=x, ty=y, tz=0.0, qx=qx, qy=qy, qz=qz, qw=qw),
    )


# ==================== TDD 单元测试（无需 --bag） ====================


def test_unit_tf_chain_and_slerp() -> None:
    """验证 map -> odom -> base_footprint 级联、线性/Slerp 插值与静态子链。"""
    tf_dyn = [
        _make_tf(0.0, "map", "odom", 1.0, 0.0, 0.0),
        _make_tf(2.0, "map", "odom", 1.0, 0.0, 0.0),
        _make_tf(0.0, "odom", "base_footprint", 0.0, 0.0, 0.0),
        _make_tf(2.0, "odom", "base_footprint", 2.0, 0.0, 90.0),
    ]
    tf_stat = [
        _make_tf(0.0, "base_footprint", "base_link", 0.0, 0.0, 0.0),
    ]
    buf = TFBuffer(tf_dyn, tf_stat)

    pose = buf.lookup_pose_2d("map", "base_footprint", int(1.0 * 1e9))
    assert pose is not None
    x, y, yaw_deg = pose
    assert x == pytest.approx(2.0, abs=1e-6)
    assert y == pytest.approx(0.0, abs=1e-6)
    assert yaw_deg == pytest.approx(45.0, abs=1e-4)

    # 静态子链连通性验证
    pose_link = buf.lookup_pose_2d("map", "base_link", int(1.0 * 1e9))
    assert pose_link is not None
    assert pose_link[0] == pytest.approx(2.0, abs=1e-6)


def test_unit_status_metrics_nominal_and_zero_dwell() -> None:
    """验证正常单圈巡检的到点误差、单圈耗时、100% 成功率及零停顿模式兼容。"""
    wps = [
        WaypointTarget("wp_1", 1.0, 0.0, 0.0),
        WaypointTarget("wp_2", 1.0, 2.0, 90.0),
    ]
    tf_dyn = [
        _make_tf(0.0, "map", "odom", 0.0, 0.0, 0.0),
        _make_tf(30.0, "map", "odom", 0.0, 0.0, 0.0),
        _make_tf(10.0, "odom", "base_footprint", 1.05, -0.02, 3.0),
        _make_tf(22.0, "odom", "base_footprint", 0.96, 2.04, 86.0),
    ]
    statuses = [
        _make_status(0.0, "IDLE", 1, 2, "wp_1", done=0, lap=0),
        _make_status(1.0, "NAVIGATING", 1, 2, "wp_1", dist_m=1.0, done=0, lap=0),
        _make_status(10.0, "DWELLING", 1, 2, "wp_1", dist_m=0.05, done=1, lap=0),
        _make_status(12.0, "NAVIGATING", 2, 2, "wp_2", dist_m=2.0, done=1, lap=0),
        _make_status(22.0, "DWELLING", 2, 2, "wp_2", dist_m=0.04, done=2, lap=0),
        _make_status(24.0, "COMPLETED", 2, 2, "wp_2", dist_m=0.04, done=2, lap=1),
    ]
    cmds = [
        CmdVelSample(int(5.0 * 1e9), 0.20, 0.0, 0.0),
        CmdVelSample(int(10.5 * 1e9), 0.0, 0.0, 0.0),
        CmdVelSample(int(22.5 * 1e9), 0.0, 0.0, 0.0),
    ]
    bag = BagData(
        bag_dir="<synthetic>",
        storage_id="synthetic",
        start_time_ns=0,
        end_time_ns=int(25.0 * 1e9),
        topic_counts={"/tf": 4, "/tf_static": 1, "/patrol/status": len(statuses), "/cmd_vel": len(cmds)},
        statuses=statuses,
        tf_dynamic=tf_dyn,
        tf_static=[_make_tf(0.0, "base_footprint", "base_link", 0.0, 0.0, 0.0)],
        cmd_vel_samples=cmds,
    )

    report = evaluate_bag_data(bag, wps, env="real")
    assert report.tf_chain_ok is True
    assert report.observed_done == 2
    assert report.observed_skipped == 0
    assert report.success_rate == pytest.approx(1.0)
    assert report.completed_laps == 1
    assert report.max_lap_time_sec == pytest.approx(23.0, abs=1e-6)
    assert report.max_pos_error_m == pytest.approx(math.hypot(0.04, 0.04), abs=1e-4)
    assert report.max_yaw_error_deg == pytest.approx(4.0, abs=1e-3)
    assert all(v.dwell_cmd_vel_max == pytest.approx(0.0) for v in report.visits)

    # 零停顿（dwell=0）直接从 NAVIGATING 跃迁到下一航点/COMPLETED
    statuses_no_dwell = [
        _make_status(1.0, "NAVIGATING", 1, 2, "wp_1", done=0, lap=0),
        _make_status(10.0, "NAVIGATING", 2, 2, "wp_2", done=1, lap=0),
        _make_status(22.0, "COMPLETED", 2, 2, "wp_2", done=2, lap=1),
    ]
    bag_no_dwell = BagData(
        bag_dir="<synthetic_no_dwell>",
        storage_id="synthetic",
        start_time_ns=0,
        end_time_ns=int(23.0 * 1e9),
        topic_counts={"/tf": 4, "/patrol/status": len(statuses_no_dwell)},
        statuses=statuses_no_dwell,
        tf_dynamic=tf_dyn,
    )
    report_nd = evaluate_bag_data(bag_no_dwell, wps, env="real")
    assert len(report_nd.visits) == 2
    assert report_nd.visits[0].wp_name == "wp_1"
    assert report_nd.visits[1].wp_name == "wp_2"
    assert report_nd.success_rate == pytest.approx(1.0)


def test_unit_skipped_retries_estop_and_fault_lock() -> None:
    """验证航点跳过、重试统计、急停刹停延迟与 FAULT_LOCKED 惩罚成功率计算。"""
    wps = [
        WaypointTarget("wp_1", 1.0, 0.0, 0.0),
        WaypointTarget("wp_2", 2.0, 0.0, 0.0),
    ]
    tf_dyn = [
        _make_tf(0.0, "map", "odom", 0.0, 0.0, 0.0),
        _make_tf(30.0, "map", "odom", 0.0, 0.0, 0.0),
        _make_tf(10.0, "odom", "base_footprint", 1.0, 0.0, 0.0),
        _make_tf(20.0, "odom", "base_footprint", 1.5, 0.0, 0.0),
    ]
    statuses = [
        _make_status(1.0, "NAVIGATING", 1, 2, "wp_1", retries=0, done=0, skipped=0),
        _make_status(4.0, "PAUSED_BY_SAFETY", 1, 2, "wp_1", retries=0, done=0, estop=True, estop_trips=1),
        _make_status(6.0, "NAVIGATING", 1, 2, "wp_1", retries=0, done=0, estop=False, estop_trips=1),
        _make_status(10.0, "DWELLING", 1, 2, "wp_1", retries=0, done=1, estop=False, estop_trips=1),
        _make_status(12.0, "NAVIGATING", 2, 2, "wp_2", retries=1, done=1, skipped=0),
        _make_status(16.0, "NAVIGATING", 2, 2, "wp_2", retries=2, done=1, skipped=0),
        _make_status(18.0, "COMPLETED", 2, 2, "wp_2", retries=0, done=1, skipped=1, lap=1),
        _make_status(20.0, "FAULT_LOCKED", 2, 2, "wp_2", done=1, skipped=1, fault="frequent_estop"),
    ]
    estops = [
        EstopSample(int(3.9 * 1e9), False),
        EstopSample(int(4.0 * 1e9), True),
        EstopSample(int(5.5 * 1e9), False),
    ]
    cmds = [
        CmdVelSample(int(3.8 * 1e9), 0.22, 0.0, 0.0),
        CmdVelSample(int(4.04 * 1e9), 0.0, 0.0, 0.0),
    ]
    bag = BagData(
        bag_dir="<synthetic_fault>",
        storage_id="synthetic",
        start_time_ns=0,
        end_time_ns=int(21.0 * 1e9),
        topic_counts={"/tf": 4, "/patrol/status": len(statuses), "/safety/estop": 3, "/cmd_vel": 2},
        statuses=statuses,
        tf_dynamic=tf_dyn,
        estop_samples=estops,
        cmd_vel_samples=cmds,
    )
    report = evaluate_bag_data(bag, wps, env="real")
    assert report.observed_done == 1
    assert report.observed_skipped == 1
    assert report.total_retry_events == 2
    assert report.success_rate == pytest.approx(0.5)
    assert report.estop_trigger_count == 1
    assert report.estop_total_sec == pytest.approx(1.5, abs=1e-6)
    assert len(report.estop_brake_latencies_ms) == 1
    assert report.estop_brake_latencies_ms[0] == pytest.approx(40.0, abs=1e-3)
    assert len(report.fault_events) == 1
    assert report.fault_events[0].reason == "frequent_estop"


def test_unit_epoch_fallback_for_sim_tf() -> None:
    """验证仿真时间 header.stamp 与墙钟 bag_ts 不在同一纪元时自动回退 bag_ts 对齐。"""
    wall_ns = 1_765_957_000_000_000_000
    sim_ns = 42_000_000_000
    assert _select_tf_timestamp_ns(sim_ns, wall_ns) == wall_ns
    assert _select_tf_timestamp_ns(wall_ns - 5_000_000, wall_ns) == wall_ns - 5_000_000
    assert _select_tf_timestamp_ns(0, wall_ns) == wall_ns


def test_unit_missing_bag_raises_actionable_error(tmp_path: Path) -> None:
    """验证损坏或无 metadata.yaml 的包给出明确 reindex 排障提示。"""
    empty_bag = tmp_path / "broken_bag"
    empty_bag.mkdir()
    with pytest.raises(BagReadError, match="ros2 bag reindex"):
        evaluate_bag_path(empty_bag)


def test_unit_rosbag2_roundtrip(tmp_path: Path) -> None:
    """端到端 TDD：用真实 rosbag2_py 写入 .db3 轻量包，再经 evaluate_bag_path 离线评测并导出 JSON。"""
    rosbag2_py = pytest.importorskip("rosbag2_py")
    serialize_message = pytest.importorskip("rclpy.serialization").serialize_message
    from geometry_msgs.msg import TransformStamped, Twist
    from std_msgs.msg import Bool, String
    from tf2_msgs.msg import TFMessage

    bag_dir = tmp_path / "roundtrip_bag"
    wp_yaml = tmp_path / "waypoints_test.yaml"
    wp_yaml.write_text(
        "patrol_scheduler_node:\n"
        "  ros__parameters:\n"
        "    waypoint_names: ['wp_1', 'wp_2']\n"
        "    waypoint_x: [1.0, 2.0]\n"
        "    waypoint_y: [0.0, 1.0]\n"
        "    waypoint_yaw_deg: [0.0, 90.0]\n",
        encoding="utf-8",
    )

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    for topic_name, topic_type in (
        ("/tf", "tf2_msgs/msg/TFMessage"),
        ("/tf_static", "tf2_msgs/msg/TFMessage"),
        ("/patrol/status", "std_msgs/msg/String"),
        ("/safety/estop", "std_msgs/msg/Bool"),
        ("/cmd_vel", "geometry_msgs/msg/Twist"),
    ):
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                name=topic_name,
                type=topic_type,
                serialization_format="cdr",
            )
        )

    def make_tf_msg(ts_ns: int, parent: str, child: str, x: float, y: float, yaw_deg: float) -> TFMessage:
        msg = TFMessage()
        t = TransformStamped()
        t.header.stamp.sec = ts_ns // 1_000_000_000
        t.header.stamp.nanosec = ts_ns % 1_000_000_000
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = x
        t.transform.translation.y = y
        qx, qy, qz, qw = yaw_deg_to_quat(yaw_deg)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        msg.transforms.append(t)
        return msg

    t0 = 1_700_000_000_000_000_000
    writer.write("/tf_static", serialize_message(make_tf_msg(t0, "base_footprint", "base_link", 0.0, 0.0, 0.0)), t0)
    writer.write("/tf", serialize_message(make_tf_msg(t0, "map", "odom", 0.0, 0.0, 0.0)), t0)
    writer.write("/tf", serialize_message(make_tf_msg(t0 + 20_000_000_000, "map", "odom", 0.0, 0.0, 0.0)), t0 + 20_000_000_000)
    writer.write("/tf", serialize_message(make_tf_msg(t0 + 5_000_000_000, "odom", "base_footprint", 1.03, 0.02, 2.0)), t0 + 5_000_000_000)
    writer.write("/tf", serialize_message(make_tf_msg(t0 + 15_000_000_000, "odom", "base_footprint", 1.98, 0.96, 87.5)), t0 + 15_000_000_000)

    status_seq = [
        (t0 + 1_000_000_000, "state=NAVIGATING wp=[1/2:wp_1] dist_m=1.00 retries=0/2 lap=0/1 done=0 skipped=0 estop=false estop_trips=0 fault=none led=off"),
        (t0 + 5_000_000_000, "state=DWELLING wp=[1/2:wp_1] dist_m=0.04 retries=0/2 lap=0/1 done=1 skipped=0 estop=false estop_trips=0 fault=none led=off"),
        (t0 + 7_000_000_000, "state=NAVIGATING wp=[2/2:wp_2] dist_m=1.40 retries=0/2 lap=0/1 done=1 skipped=0 estop=false estop_trips=0 fault=none led=off"),
        (t0 + 15_000_000_000, "state=DWELLING wp=[2/2:wp_2] dist_m=0.05 retries=0/2 lap=0/1 done=2 skipped=0 estop=false estop_trips=0 fault=none led=off"),
        (t0 + 17_000_000_000, "state=COMPLETED wp=[2/2:wp_2] dist_m=0.05 retries=0/2 lap=1/1 done=2 skipped=0 estop=false estop_trips=0 fault=none led=off"),
    ]
    for ts, text in status_seq:
        writer.write("/patrol/status", serialize_message(String(data=text)), ts)

    writer.write("/safety/estop", serialize_message(Bool(data=False)), t0 + 1_000_000_000)
    writer.write("/cmd_vel", serialize_message(Twist()), t0 + 5_500_000_000)
    del writer

    report = evaluate_bag_path(bag_dir, waypoints_path=str(wp_yaml), env="real")
    print("\n" + report.format_summary())
    assert report.tf_chain_ok is True
    assert report.observed_done == 2
    assert report.success_rate == pytest.approx(1.0)
    assert report.completed_laps == 1
    assert report.max_lap_time_sec == pytest.approx(16.0, abs=1e-4)
    assert report.max_pos_error_m is not None and report.max_pos_error_m < 0.06
    assert report.max_yaw_error_deg is not None and report.max_yaw_error_deg < 3.0

    json_out = save_report_json(report, tmp_path / "report.json")
    assert json_out.is_file()


# ==================== L4 实录包量化评测用例（需传入 --bag） ====================


@pytest.fixture(scope="module")
def bag_report(request: pytest.FixtureRequest) -> BagEvaluationReport:
    bag_dir: Optional[str] = request.config.getoption("--bag")
    if not bag_dir:
        pytest.skip("未传入 --bag <bag_dir>，跳过实录包 L4 离线评测（仅运行 TDD 单元测试）")

    waypoints_path: Optional[str] = request.config.getoption("--waypoints")
    env: str = request.config.getoption("--env")
    report = evaluate_bag_path(bag_dir, waypoints_path=waypoints_path, env=env)
    print("\n" + report.format_summary())

    report_json: Optional[str] = request.config.getoption("--report-json")
    if report_json:
        saved = save_report_json(report, report_json)
        print(f"[L4 Report] 已保存 JSON 评测报告：{saved}")
    return report


def test_bag_completeness(bag_report: BagEvaluationReport) -> None:
    """校验白名单核心话题完整性与 map -> base_footprint TF 链路连通。"""
    assert bag_report.topic_counts.get("/tf", 0) > 0, "bag 中 /tf 消息数为 0，无法计算全局位姿"
    assert bag_report.topic_counts.get("/patrol/status", 0) > 0, "bag 中 /patrol/status 消息数为 0"
    assert bag_report.tf_chain_ok, "离线 TF 树 map -> base_footprint 链路不完整"
    assert len(bag_report.visits) > 0, "未在 bag 中捕获到任何航点到达事件"


def test_bag_waypoint_accuracy(bag_report: BagEvaluationReport, request: pytest.FixtureRequest) -> None:
    """断言所有航点到点位置误差与朝向误差满足预设及格线。"""
    max_pos_opt = request.config.getoption("--max-pos-error")
    pos_limit = float(max_pos_opt) if max_pos_opt is not None else DEFAULT_POS_ERROR_LIMIT_M.get(bag_report.env, 0.25)
    yaw_limit = float(request.config.getoption("--max-yaw-error"))

    assert all(v.tf_ok for v in bag_report.visits), "存在无法查到 map -> base_footprint 的航点到达时刻"
    assert bag_report.max_pos_error_m is not None
    assert bag_report.max_yaw_error_deg is not None
    assert bag_report.max_pos_error_m <= pos_limit, (
        f"最大到点位置误差 {bag_report.max_pos_error_m:.4f} m 超过阈值 {pos_limit:.3f} m"
    )
    assert bag_report.max_yaw_error_deg <= yaw_limit, (
        f"最大到点朝向误差 {bag_report.max_yaw_error_deg:.2f} deg 超过阈值 {yaw_limit:.1f} deg"
    )


def test_bag_success_rate_and_faults(bag_report: BagEvaluationReport, request: pytest.FixtureRequest) -> None:
    """断言巡检任务成功率达标且无未恢复 FAULT_LOCKED 停机。"""
    min_rate = float(request.config.getoption("--min-success-rate"))
    assert bag_report.success_rate >= min_rate, (
        f"任务成功率 {bag_report.success_rate:.3f} 低于阈值 {min_rate:.3f} "
        f"(done={bag_report.observed_done}, skipped={bag_report.observed_skipped})"
    )
    assert not bag_report.fault_events, f"巡检过程中发生故障锁死：{bag_report.fault_events}"


def test_bag_lap_time(bag_report: BagEvaluationReport, request: pytest.FixtureRequest) -> None:
    """校验完成至少一圈闭环巡检；若指定 --max-lap-time 则执行单圈耗时上限断言。"""
    assert bag_report.completed_laps >= 1, "bag 中未观察到完整一圈巡检闭环（未到达 COMPLETED/lap+1）"
    max_lap_opt = request.config.getoption("--max-lap-time")
    if max_lap_opt is not None and bag_report.max_lap_time_sec is not None:
        assert bag_report.max_lap_time_sec <= float(max_lap_opt), (
            f"单圈巡检耗时 {bag_report.max_lap_time_sec:.2f} s 超过阈值 {float(max_lap_opt):.2f} s"
        )
