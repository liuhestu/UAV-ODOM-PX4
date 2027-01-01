#!/usr/bin/env python3
"""Automated non-arming data-chain health check for uav_system (Terminal 1).

Runs OpenVINS and NOKOV separately by default and reports both in one table.
Each run launches Terminal 1, measures live ROS topics, and stops its processes
before the next run opens the same FCU connection.

Usage:
    python3 uav_system/script/check_data_chain.py
    python3 uav_system/script/check_data_chain.py --source nokov
"""

import argparse
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import unicodedata
from pathlib import Path

GREEN = "\033[32m"
YELLOW = "\033[33m"
RED = "\033[31m"
BOLD = "\033[1m"
RESET = "\033[0m"

STATUS_OK = "OK"
STATUS_WARN = "WARN"
STATUS_ERR = "ERR"
STATUS_OPTIONAL = "OPTIONAL"
SOURCES = ("openvins", "nokov")
SOURCE_LABEL = {"openvins": "OpenVINS", "nokov": "NOKOV"}


def display_width(text):
    """Terminal display width accounting for wide CJK characters."""
    width = 0
    for ch in text:
        width += 2 if unicodedata.east_asian_width(ch) in ("F", "W") else 1
    return width


def pad_right(text, target_width):
    return text + " " * max(0, target_width - display_width(text))


def format_status_badge(status, use_color=True):
    labels = {
        STATUS_OK: ("✔ 正常", GREEN),
        STATUS_WARN: ("⚠ 需检查", YELLOW),
        STATUS_ERR: ("✖ 异常", RED),
    }
    if status == STATUS_OPTIONAL:
        return "可选"
    label, color = labels[status]
    return f"{color}{label}{RESET}" if use_color else label


def evaluate_rate_item(data_source, label, topic, hz, min_ok, warn_below_ok=False, zero_is_warn=False):
    cur = f"{hz:.1f} Hz"
    exp = f">= {min_ok:g} Hz" if min_ok > 0 else "> 0 Hz"
    if min_ok == 0.0:
        if hz > 0.0:
            st = STATUS_OK
        else:
            st = STATUS_WARN if zero_is_warn else STATUS_ERR
    elif hz >= min_ok:
        st = STATUS_OK
    elif hz > 0.0 and warn_below_ok:
        st = STATUS_WARN
    else:
        st = STATUS_ERR
    return (data_source, label, topic, cur, exp, st)


def evaluate_results(source, rates, latest):
    """Build table rows: list of (data_source, label, topic, current, expected, status)."""
    rows = []
    if source == "openvins":
        rows.append(evaluate_rate_item("D435i", "左目红外", "camera/infra1", rates["infra1"], 25.0, warn_below_ok=True))
        rows.append(evaluate_rate_item("D435i", "右目红外", "camera/infra2", rates["infra2"], 25.0, warn_below_ok=True))
        if rates["color"] > 0.0:
            rows.append(evaluate_rate_item("D435i", "中间彩色", "camera/color", rates["color"], 14.0, warn_below_ok=True))
        else:
            rows.append(("D435i", "中间彩色", "camera/color", "未收到", "可选流", STATUS_OPTIONAL))
        rows.append(evaluate_rate_item("D435i", "相机IMU", "camera/imu", rates["cam_imu"], 180.0, warn_below_ok=True))
        rows.append(evaluate_rate_item("OpenVINS", "原始VIO", "ov_msckf/odomimu", rates["raw_odom"], 100.0, warn_below_ok=True))
    else:
        rows.append(evaluate_rate_item("NOKOV", "动捕真值", "nokov/odom", rates["raw_odom"], 50.0, warn_below_ok=True))

    rows.append(evaluate_rate_item("odom_bridge", "对齐里程计", "uav/odom", rates["uav_odom"], 20.0, warn_below_ok=True))
    rows.append(evaluate_rate_item("odom_bridge", "外部位姿发布", "mavros/odometry/out", rates["ev_out"], 20.0, warn_below_ok=True))

    fcu_state = latest.get("state")
    if rates["state"] <= 0.0:
        cur_state, st_state = "采样窗口无心跳", STATUS_ERR
    elif fcu_state and fcu_state["connected"]:
        lock_state = "ARMED" if fcu_state["armed"] else "DISARMED"
        cur_state = f"{fcu_state['mode']} / {lock_state} ({rates['state']:.1f} Hz)"
        st_state = STATUS_ERR if fcu_state["armed"] else STATUS_OK
    elif fcu_state is not None:
        cur_state = f"disconnected ({rates['state']:.1f} Hz)"
        st_state = STATUS_ERR
    else:
        cur_state = "心跳已过期"
        st_state = STATUS_ERR
    rows.append(("PX4", "飞控心跳", "mavros/state (FCU)", cur_state, "connected / DISARMED", st_state))

    ext = latest.get("ext")
    ext_label = {1: "ON_GROUND", 2: "IN_AIR", 3: "TAKEOFF", 4: "LANDING"}.get(ext, "UNKNOWN") if ext is not None else "无消息"
    rows.append((
        "PX4",
        "着陆状态",
        "mavros/extended_state",
        f"{ext_label} ({rates['ext']:.1f} Hz)" if ext is not None else "0.0 Hz",
        "ON_GROUND >= 1 Hz",
        STATUS_ERR if ext != 1 or rates["ext"] <= 0 else (STATUS_OK if rates["ext"] >= 1.0 else STATUS_WARN),
    ))

    rows.append(evaluate_rate_item("PX4", "飞控IMU", "mavros/imu/data", rates["px4_imu"], 30.0, warn_below_ok=True))
    rows.append(evaluate_rate_item("PX4", "飞控位置", "mavros/local_position/odom", rates["px4_local"], 20.0, warn_below_ok=True))

    est = latest.get("est")
    if rates["est"] <= 0.0:
        flags, st_est = "采样窗口无 EKF2 数据", STATUS_ERR
    elif est is not None:
        flags = f"att/vh/ph/vv={int(est[0])}/{int(est[1])}/{int(est[2])}/{int(est[3])}"
        st_est = STATUS_OK if all(est) else STATUS_ERR
    else:
        flags = "无消息"
        st_est = STATUS_ERR
    rows.append(("PX4", "EKF2有效性", "mavros/estimator_status", flags, "att/vh/ph/vv=1/1/1/1", st_est))

    rows.append(evaluate_rate_item("PX4", "遥控接收机", "mavros/rc/in", rates["rc"], 0.0, zero_is_warn=True))
    return rows


def render_table(rows_by_source, use_color=True):
    headers = ("检查轮次", "数据来源", "说明", "检查项", "当前值", "期望值", "状态")
    rows = [
        (SOURCE_LABEL[source], *row)
        for source, source_rows in rows_by_source.items()
        for row in source_rows
    ]
    widths = [display_width(header) for header in headers]
    for row in rows:
        for idx, value in enumerate(row[:-1]):
            widths[idx] = max(widths[idx], display_width(value))

    title = "=== 数据链路检查 ==="
    lines = [f"{BOLD}{title}{RESET}" if use_color else title]
    lines.append(" " + " | ".join(pad_right(h, w) for h, w in zip(headers, widths)))
    rule = "-" * (sum(widths) + 3 * (len(widths) - 1) + 3)
    lines.append(rule)
    counts = {status: 0 for status in (STATUS_OK, STATUS_WARN, STATUS_ERR, STATUS_OPTIONAL)}
    for *columns, status in rows:
        counts[status] += 1
        badge = format_status_badge(status, use_color=use_color)
        lines.append(" " + " | ".join([*(pad_right(v, w) for v, w in zip(columns, widths)), badge]))

    lines.append(rule)
    summary = f" 合计 {counts[STATUS_OK]} 正常 | {counts[STATUS_WARN]} 需检查 | {counts[STATUS_ERR]} 异常"
    if counts[STATUS_OPTIONAL]:
        summary += f" | {counts[STATUS_OPTIONAL]} 可选未出流"
    if use_color:
        color = RED if counts[STATUS_ERR] else YELLOW if counts[STATUS_WARN] else GREEN
        summary = f"{BOLD}{color}{summary}{RESET}"
    lines.append(summary)
    return "\n".join(lines), counts[STATUS_ERR]


def _stop_launch(proc):
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=12)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:
                pass


def sample_source(args, source, log_path):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, RCIn, State
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image, Imu

    cmd = ["ros2", "launch", "uav_system", "uav_system.launch.py", f"state_source:={source}", "record:=false"]
    if args.fcu_url:
        cmd.append(f"fcu_url:={args.fcu_url}")

    from uav_system.safety import EKF_TIMEOUT, FCU_TIMEOUT, POSE_TIMEOUT, RC_TIMEOUT, InputClock

    node = Node("check_data_chain")
    clock = InputClock(node.get_clock())
    deadlines = {"state": FCU_TIMEOUT, "est": EKF_TIMEOUT, "ext": 2.0, "rc": RC_TIMEOUT}
    qos_be = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    qos_rel = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)

    keys = [
        "infra1", "infra2", "color", "cam_imu",
        "raw_odom", "uav_odom", "ev_out",
        "state", "ext", "px4_imu", "px4_local", "est", "rc",
    ]
    counts = {k: 0 for k in keys}
    latest = {}
    received_at = {}
    t_start = time.monotonic()
    init_elapsed = None

    def make_cb(k, extract=None):
        def _cb(msg):
            nonlocal init_elapsed
            at = clock.sample(k, msg, deadlines.get(k, POSE_TIMEOUT))
            if at is None:
                return
            counts[k] += 1
            if k == "raw_odom" and init_elapsed is None:
                init_elapsed = time.monotonic() - t_start
            received_at[k] = at
            if extract is not None:
                latest[k] = extract(msg)
        return _cb

    raw_topic = "/ov_msckf/odomimu" if source == "openvins" else "/nokov/odom"
    if source == "openvins":
        node.create_subscription(Image, "/camera/infra1/image_rect_raw", make_cb("infra1"), qos_be)
        node.create_subscription(Image, "/camera/infra2/image_rect_raw", make_cb("infra2"), qos_be)
        node.create_subscription(Image, "/camera/color/image_raw", make_cb("color"), qos_be)
        node.create_subscription(Imu, "/camera/imu", make_cb("cam_imu"), qos_be)

    node.create_subscription(Odometry, raw_topic, make_cb("raw_odom"), qos_rel)
    node.create_subscription(
        Odometry, "/uav/odom",
        make_cb("uav_odom", lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)),
        qos_rel,
    )
    node.create_subscription(Odometry, "/mavros/odometry/out", make_cb("ev_out"), qos_rel)
    node.create_subscription(
        State, "/mavros/state",
        make_cb("state", lambda m: {"connected": bool(m.connected), "armed": bool(m.armed), "mode": str(m.mode)}),
        qos_be,
    )
    node.create_subscription(ExtendedState, "/mavros/extended_state", make_cb("ext", lambda m: int(m.landed_state)), qos_be)
    node.create_subscription(Imu, "/mavros/imu/data", make_cb("px4_imu"), qos_be)
    node.create_subscription(Odometry, "/mavros/local_position/odom", make_cb("px4_local"), qos_be)
    node.create_subscription(
        EstimatorStatus, "/mavros/estimator_status",
        make_cb("est", lambda m: (
            bool(m.attitude_status_flag),
            bool(m.velocity_horiz_status_flag),
            bool(m.pos_horiz_rel_status_flag),
            bool(m.velocity_vert_status_flag),
        )),
        qos_be,
    )
    node.create_subscription(RCIn, "/mavros/rc/in", make_cb("rc"), qos_be)

    name = SOURCE_LABEL[source]
    print(f"[{name}] 启动终端 1，预热最多 {args.warmup:g} 秒", flush=True)
    proc = None
    log_f = None
    try:
        log_f = log_path.open("wb")
        proc = subprocess.Popen(cmd, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)
        t_start = time.monotonic()
        # Require fresh input and EV output as well as estimator validity during warmup.
        ekf_ready_at = None
        while time.monotonic() - t_start < args.warmup:
            if proc.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
            est = latest.get("est")
            now = time.monotonic()
            if (est is not None and all(est) and now - received_at["est"] <= 2.0
                    and all(now - received_at.get(key, -math.inf) <= 0.5 for key in ("raw_odom", "ev_out"))):
                if ekf_ready_at is None:
                    ekf_ready_at = time.monotonic()
                elif (time.monotonic() - ekf_ready_at) >= 3.0:
                    break
            else:
                ekf_ready_at = None

        print(f"[{name}] 采样 {args.window:g} 秒", flush=True)
        c0 = dict(counts)
        latest.clear()
        received_at.clear()
        tw = time.monotonic()
        while time.monotonic() - tw < args.window and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.05)
        dt = max(1e-3, time.monotonic() - tw)
        rates = {k: (counts[k] - c0[k]) / dt for k in keys}
        for key, max_age in deadlines.items():
            if time.monotonic() - received_at.get(key, -1e9) > max_age:
                latest.pop(key, None)
        launch_failed = proc.poll() is not None
    finally:
        try:
            _stop_launch(proc)
        finally:
            if log_f is not None:
                log_f.close()
            node.destroy_node()

    rows = evaluate_results(source, rates, latest)
    if launch_failed:
        rows.append(("ROS 2", "终端 1", "uav_system.launch.py", "采样前或采样中退出", "持续运行", STATUS_ERR))

    details = []
    for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "Using FCU URL:" in line:
            details.append("FCU " + line.split("Using FCU URL:", 1)[1].strip())
            break
    first_odom = (f"首帧 {init_elapsed:.2f} s" if init_elapsed is not None else "未收到首帧")
    details.append(first_odom)
    xyz = latest.get("uav_odom")
    if xyz is not None:
        details.append(f"uav/odom ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m")
    print(f"[{name}] 采样结束，终端 1 已停止", flush=True)
    return rows, details


def run_check(args):
    import rclpy

    sources = SOURCES if args.source == "all" else (args.source,)
    log_dir = Path(tempfile.mkdtemp(prefix="check-data-chain-"))
    rows_by_source = {}
    details_by_source = {}
    log_paths = {}
    rclpy.init(args=[])
    try:
        for source in sources:
            log_path = log_dir / f"{source}.log"
            log_paths[source] = log_path
            try:
                rows, details = sample_source(args, source, log_path)
            except OSError as exc:
                rows = [("ROS 2", "终端 1", "uav_system.launch.py", "启动或读取失败", "持续运行", STATUS_ERR)]
                details = [str(exc)]
            rows_by_source[source] = rows
            details_by_source[source] = details
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    table, errors = render_table(rows_by_source, use_color=not args.no_color and sys.stdout.isatty())
    print("\n" + table)
    for source, rows in rows_by_source.items():
        print(f" {SOURCE_LABEL[source]}  " + " | ".join(details_by_source[source]))
        if any(row[-1] in (STATUS_ERR, STATUS_WARN) for row in rows):
            if log_paths[source].exists():
                print(f"   启动日志  {log_paths[source]}")
        else:
            log_paths[source].unlink(missing_ok=True)
    if not any(log_dir.iterdir()):
        log_dir.rmdir()
    return int(errors > 0)


def main():
    parser = argparse.ArgumentParser(description="Automated non-arming data-chain check for uav_system.")
    parser.add_argument("--source", default="all", choices=("all", *SOURCES),
                        help="Sources to check. By default, run OpenVINS and NOKOV sequentially.")
    parser.add_argument("--fcu-url", default="", help="Optional MAVROS2 fcu_url override.")
    parser.add_argument("--warmup", type=float, default=30.0, help="Maximum warmup per source in seconds.")
    parser.add_argument("--window", type=float, default=5.0, help="Measurement window per source in seconds.")
    parser.add_argument("--no-color", action="store_true", help="Disable ANSI terminal colors.")
    args = parser.parse_args()
    if not math.isfinite(args.warmup) or args.warmup < 0 or not math.isfinite(args.window) or args.window <= 0:
        parser.error("--warmup must be finite and non-negative, and --window must be finite and positive")
    from uav_system.safety import claim
    try:
        with claim("mission"):
            # Fail early on an active stack. Each child launch also claims its own lock.
            claim("terminal1").close()
            raise SystemExit(run_check(args))
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    main()
