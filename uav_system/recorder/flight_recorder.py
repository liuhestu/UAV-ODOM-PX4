"""Read-only ROS 2 flight recorder. Pose files use TUM timestamps and xyzw quaternions."""
import argparse
from datetime import datetime
import json
import os
import signal
from pathlib import Path
import time

import yaml


def timestamp(ns):
    return f"{ns // 1_000_000_000}.{ns % 1_000_000_000:09d}"


def message_time(msg):
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def vector(v):
    return f"{v.x:.9g} {v.y:.9g} {v.z:.9g}"


def pose_line(msg, pose):
    q = pose.orientation
    return f"{timestamp(message_time(msg))} {vector(pose.position)} {vector(q)} {q.w:.9g}"


def wall_time(ns):
    return datetime.fromtimestamp(ns / 1e9).isoformat(timespec="milliseconds") if ns else "—"


POSE_TOPICS = {
    "nokov": "/nokov/odom",
    "openvins": "/ov_msckf/odomimu",
    "uav_odom": "/uav/odom",
    "ev": "/mavros/odometry/out",
    "px4_odom": "/mavros/local_position/odom",
}
UNUSED = "未执行任务"
INTERRUPTED = "任务中断"


def mark_interrupted(session):
    # A killed recorder cannot finalize its own status file.
    for marker in session.glob("flight*/00_任务执行中.txt"):
        interrupted = marker.with_name("00_任务中断.txt")
        marker.rename(interrupted)
        text = interrupted.read_text(encoding="utf-8")
        text = text.replace("任务执行中", "任务中断", 1)
        temp = interrupted.with_suffix(".tmp")
        temp.write_text(text + "录制进程异常退出，任务结果未知。\n", encoding="utf-8")
        temp.replace(interrupted)


class FlightLog:
    def __init__(self, session, settings):
        self.session = Path(session)
        self.settings = settings
        self.index = 0
        self.files = {}
        self.run_id = None
        self.open_round()

    def open_round(self):
        self.index += 1
        self.path = self.session / ("flight" if self.index == 1 else f"flight_{self.index:03d}")
        self.path.mkdir(parents=True)
        self.config = {}
        self.times = {}
        self.outcome = UNUSED
        self.phase = ""
        self.reason = ""
        self.status = "未知"
        self.truth_count = 0
        self.active_truth = 0
        self.marker = self.path / f"00_{UNUSED}.txt"
        self.summary()
        self.snapshot()
        headers = {key: "timestamp x y z qx qy qz qw" for key in (*POSE_TOPICS, "setpoint")}
        headers.update({
            "px4_imu": "timestamp wx wy wz ax ay az qx qy qz qw",
            "state": "receipt_time type fields: FCU connected armed mode status | LAND state | EKF att vh ph vv | RC channels... | BAT V A remaining",
            "mission": "timestamp phase detail",
        })
        for key, header in headers.items():
            stream = (self.path / f"{key}.txt").open("w", encoding="utf-8")
            stream.write(f"# {header}\n")
            self.files[key] = stream
        print(f"[flight] {self.path}", flush=True)

    def write(self, key, line):
        if self.files:
            self.files[key].write(line + "\n")
            if key == "nokov":
                self.truth_count += 1
                if self.truth_count == 1:
                    self.summary()
                    if self.settings["state_source"] != "openvins":
                        print("[flight] Receiving NOKOV ground truth", flush=True)
                if self.phase in ("LINK_TEST", "TAKEOFF", "HOVER", "HOLD_START", "FIGURE_EIGHT", "HOLD_END"):
                    self.active_truth += 1

    def snapshot(self):
        with (self.path / "config.yaml").open("w", encoding="utf-8") as stream:
            yaml.safe_dump({**self.settings, **self.config}, stream, allow_unicode=True, sort_keys=False)

    def summary(self):
        eight = self.config.get("mission_source") == "figure_eight"
        start = self.times.get("FIGURE_EIGHT" if eight else "HOVER")
        end = self.times.get("HOLD_END" if eight else "hover_end")
        duration = f"{(end - start) / 1e9:.2f} s" if start and end else "—"
        height = self.config.get("mission_config", {}).get("height")
        lines = {
            "任务结果": self.outcome,
            "定位来源": self.settings["state_source"],
            "任务名称": self.config.get("mission_source", "—"),
            "任务开始": wall_time(self.times.get("start")),
            "解锁确认": wall_time(self.times.get("armed")),
            "起飞检测": wall_time(self.times.get("takeoff")),
            "落地检测": wall_time(self.times.get("ground")),
            "上锁确认": wall_time(self.times.get("disarm")),
            ("八字时长" if eight else "悬停时长"): duration,
            "目标高度": f"{height} m" if height is not None else "—",
            "动捕真值": f"{self.truth_count} 帧" if self.truth_count else "未采集",
            "任务执行阶段动捕": f"{self.active_truth} 帧",
            "任务阶段": self.phase or "—",
            "飞控状态": self.status,
            "原因": self.reason or "—",
        }
        if "WAIT_STANDBY" in self.times and self.phase == "DONE":
            lines["待机复位"] = "未确认" if self.reason else "已确认"
        tmp = self.path / ".summary.tmp"
        tmp.write_text("".join(f"{name}    {value}\n" for name, value in lines.items()), encoding="utf-8")
        marker = self.path / f"00_{self.outcome}.txt"
        os.replace(tmp, self.marker)
        if marker != self.marker:
            self.marker.rename(marker)
            self.marker = marker

    def event(self, event):
        stamp = event["stamp_ns"]
        if self.run_id is not None and event["id"] < self.run_id:
            return
        if event["id"] == self.run_id and not self.files:
            return
        if event["id"] != self.run_id:
            if self.run_id is not None:
                self.close()
                self.open_round()
            self.run_id = event["id"]
            self.outcome = "任务执行中"
            self.times["start"] = event["id"]
            self.config = {key: event[key] for key in ("mission_source", "mission_config")}
            self.summary()
            self.snapshot()

        phase = event["phase"]
        if phase == self.phase and event["detail"] == self.reason:
            return
        if self.phase == "HOVER" and phase != "HOVER":
            self.times["hover_end"] = stamp
        self.phase = phase
        self.reason = event["detail"]
        self.times.setdefault(phase, stamp)
        self.write("mission", f"{timestamp(stamp)} {phase} {self.reason}")
        self.fcu(stamp, event["connected"], event["armed"], event["mode"])
        if event["connected"]:
            self.landed(stamp, event["landed"])
        grounded = event["connected"] and not event["armed"] and event["landed"] == 1
        if phase == "DONE":
            self.outcome = INTERRUPTED
            if grounded:
                dry_run = self.config["mission_source"] == "propellerless_motor_check"
                self.outcome = "卸桨测试成功" if dry_run else "飞行成功"
        elif phase == "ABORTED":
            if event["kill"]:
                self.outcome = "紧急停桨"
            elif event["takeover"] and "armed" in self.times and event["mode"] == "AUTO.LAND":
                self.outcome = "应急降落"
            else:
                self.outcome = "飞行失败"
        self.flush()
        self.summary()
        if phase in ("DONE", "ABORTED"):
            print(f"[flight] {self.marker}", flush=True)
            if grounded:
                self.close()

    def fcu(self, ns, connected, armed, mode):
        if not self.files:
            return
        lock_state = "ARMED" if armed else "DISARMED"
        self.status = f"{mode} / {lock_state}" if connected else "连接中断"
        if not connected or not self.run_id:
            return
        if armed:
            self.times.setdefault("armed", ns)
        elif "armed" in self.times:
            self.times.setdefault("disarm", ns)

    def landed(self, ns, state):
        if not self.files or not self.run_id:
            return
        if state == 2 and "armed" in self.times:
            self.times.setdefault("takeoff", ns)
        elif state == 1 and "takeoff" in self.times:
            self.times.setdefault("ground", ns)

    def flush(self):
        for stream in self.files.values():
            stream.flush()

    def close(self):
        if self.files:
            for stream in self.files.values():
                stream.close()
            self.files.clear()
            if self.outcome == "任务执行中":
                self.outcome = INTERRUPTED
                self.reason = "记录结束时未收到任务终态"
            self.summary()


def record(node, log):
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, RCIn, State
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState, Imu
    from std_msgs.msg import String

    qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT)
    for key, topic in POSE_TOPICS.items():
        node.create_subscription(Odometry, topic,
                                 lambda msg, key=key: log.write(key, pose_line(msg, msg.pose.pose)), qos)

    def imu(msg):
        q = msg.orientation
        log.write("px4_imu", f"{timestamp(message_time(msg))} {vector(msg.angular_velocity)} "
                             f"{vector(msg.linear_acceleration)} {vector(q)} {q.w:.9g}")

    def state(msg):
        ns = time.time_ns()
        log.fcu(ns, msg.connected, msg.armed, msg.mode)
        log.write("state", f"{timestamp(ns)} FCU {int(msg.connected)} {int(msg.armed)} {msg.mode} {msg.system_status}")
        if log.phase == "ABORTED" and msg.connected and not msg.armed:
            log.close()

    def extended(msg):
        ns = time.time_ns()
        log.landed(ns, msg.landed_state)
        log.write("state", f"{timestamp(ns)} LAND {msg.landed_state}")

    def flags(msg):
        values = (msg.attitude_status_flag, msg.velocity_horiz_status_flag,
                  msg.pos_horiz_rel_status_flag, msg.velocity_vert_status_flag)
        log.write("state", f"{timestamp(time.time_ns())} EKF " + " ".join(str(int(v)) for v in values))

    def rc(msg):
        log.write("state", f"{timestamp(time.time_ns())} RC " + " ".join(map(str, msg.channels)))

    def battery(msg):
        log.write("state", f"{timestamp(time.time_ns())} BAT {msg.voltage:.3f} {msg.current:.3f} {msg.percentage:.3f}")

    node.create_subscription(PoseStamped, "/mavros/setpoint_position/local",
                             lambda msg: log.write("setpoint", pose_line(msg, msg.pose)), qos)
    node.create_subscription(Imu, "/mavros/imu/data", imu, qos)
    node.create_subscription(State, "/mavros/state", state, qos)
    node.create_subscription(ExtendedState, "/mavros/extended_state", extended, qos)
    node.create_subscription(EstimatorStatus, "/mavros/estimator_status", flags, qos)
    node.create_subscription(RCIn, "/mavros/rc/in", rc, qos)
    node.create_subscription(BatteryState, "/mavros/battery", battery, qos)
    started = time.time_ns()
    event_topic = "/uav/mission_executor/record"

    def mission(msg):
        event = json.loads(msg.data)
        # Retain the latest phase for late joiners, never replay a completed run.
        if event["stamp_ns"] < started and event["phase"] in ("DONE", "ABORTED"):
            return
        log.event(event)

    events = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, event_topic, mission, events)

    missing_since = None

    def maintain():
        nonlocal missing_since
        log.flush()
        if log.outcome != "任务执行中" or node.count_publishers(event_topic):
            missing_since = None
        elif missing_since is None:
            missing_since = time.monotonic()
        elif time.monotonic() - missing_since >= 2:
            log.close()

    node.create_timer(1.0, maintain)


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    parser = argparse.ArgumentParser()
    parser.add_argument("session")
    parser.add_argument("source")
    parser.add_argument("config", nargs="?", default="")
    args = parser.parse_args()
    settings = {"state_source": args.source}
    if args.config:
        settings["source_config"] = yaml.safe_load(Path(args.config).read_text())
        if args.source in ("openvins", "nokov"):
            from ament_index_python.packages import get_package_share_directory
            other = "nokov" if args.source == "openvins" else "openvins"
            path = Path(get_package_share_directory("uav_system")) / "config/state_sources" / f"{other}.yaml"
            if path.is_file():
                settings[other + "_config"] = yaml.safe_load(path.read_text())
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("flight_recorder", start_parameter_services=False)
    log = FlightLog(args.session, settings)
    try:
        record(node, log)
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
