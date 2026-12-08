#!/usr/bin/env python3
"""Bridge raw VIO/MoCap odometry directly to PX4 via MAVROS2 /mavros/odometry/out."""
import math
import os
import signal
import time
import numpy as np
import yaml
from uav_system.geometry import OdometryAdapter, rotation

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    QOS_ODOM_IN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=32, reliability=ReliabilityPolicy.RELIABLE)
    QOS_ODOM_OUT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
except ImportError:  # Pure-Python unit tests without ROS 2 installed
    rclpy = None
    Node = object
    QOS_ODOM_IN = None
    QOS_ODOM_OUT = None


class OdomGate:
    """Rate limiter, monotonic timestamp guard, and non-deadlocking jump filter."""

    def __init__(
        self,
        ev_rate_hz=30.0,
        max_pos_step=0.5,
        max_rot_step=0.6,
        max_speed=8.0,
        max_omega=6.0,
        stale_reset_seconds=1.0,
    ):
        self.min_period = 1.0 / ev_rate_hz if ev_rate_hz > 0.0 else 0.0
        self.max_pos_step = float(max_pos_step)
        self.max_rot_step = float(max_rot_step)
        self.max_speed = float(max_speed)
        self.max_omega = float(max_omega)
        self.stale_reset_seconds = float(stale_reset_seconds)

        self._last_pub_mono = -1e9
        self._last_stamp_ns = None
        self._last_pose = None  # (p_ab, R_cur, now_mono)

    def should_process(self, now_mono):
        return (now_mono - self._last_pub_mono) >= self.min_period

    def check_stamp(self, stamp_ns, now_mono):
        if stamp_ns <= 0:
            return True, ""
        stale = (
            self._last_pose is not None
            and (now_mono - self._last_pose[2]) > self.stale_reset_seconds
        )
        if self._last_stamp_ns is not None and not stale and stamp_ns <= self._last_stamp_ns:
            return False, f"non-monotonic stamp: {stamp_ns} <= {self._last_stamp_ns}"
        return True, ""

    def accept_pose(self, p_ab, R_cur, stamp_ns, now_mono):
        if self._last_pose is None:
            self._last_pose = (p_ab, R_cur, now_mono)
            if stamp_ns > 0:
                self._last_stamp_ns = stamp_ns
            self._last_pub_mono = now_mono
            return True, ""

        prev_p, prev_R, prev_mono = self._last_pose
        dt = now_mono - prev_mono
        if dt > self.stale_reset_seconds:
            # Re-anchor after a perception outage so the bridge never deadlocks.
            self._last_pose = (p_ab, R_cur, now_mono)
            if stamp_ns > 0:
                self._last_stamp_ns = stamp_ns
            self._last_pub_mono = now_mono
            return True, f"re-anchored odom after {dt:.2f}s gap"

        dt_eff = max(1e-3, dt)
        dp = float(np.linalg.norm(p_ab - prev_p))
        cos_ang = float(np.clip((np.trace(prev_R.T @ R_cur) - 1.0) * 0.5, -1.0, 1.0))
        drot = float(math.acos(cos_ang))
        pos_limit = max(self.max_pos_step, self.max_speed * dt_eff)
        rot_limit = max(self.max_rot_step, self.max_omega * dt_eff)
        if dp > pos_limit or drot > rot_limit:
            return False, f"rejected odom jump: dp={dp:.3f}m (lim {pos_limit:.2f}) drot={drot:.3f}rad (lim {rot_limit:.2f})"

        self._last_pose = (p_ab, R_cur, now_mono)
        if stamp_ns > 0:
            self._last_stamp_ns = stamp_ns
        self._last_pub_mono = now_mono
        return True, ""


def _load_source_config(state_source, config_override=""):
    if config_override:
        path = config_override
    else:
        share = get_package_share_directory("uav_system")
        path = os.path.join(share, "config", "state_sources", f"{state_source}.yaml")
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f), path


class OdomBridgeNode(Node):
    def __init__(self):
        super().__init__("odom_bridge")
        state_source = str(self.declare_parameter("state_source", "openvins").value)
        config_path = str(self.declare_parameter("source_config", "").value)
        self.cfg, loaded_path = _load_source_config(state_source, config_path)
        self.adapter = OdometryAdapter(self.cfg)

        self.simulated = bool(self.cfg["source"].get("simulated", False))
        self.calibrated = bool(
            self.cfg["extrinsic"].get("calibrated", False)
            and self.cfg["world_alignment"].get("verified", False)
        )
        self.publish_mavros = (not self.simulated) and self.calibrated

        bridge = self.cfg["bridge"]
        self.gate = OdomGate(
            ev_rate_hz=float(bridge.get("ev_rate_hz", 30.0)),
            max_pos_step=float(bridge.get("max_position_step", 0.5)),
            max_rot_step=float(bridge.get("max_rotation_step_rad", 0.6)),
            max_speed=float(bridge.get("max_speed_mps", 8.0)),
            max_omega=float(bridge.get("max_omega_radps", 6.0)),
            stale_reset_seconds=float(bridge.get("stale_reset_seconds", 1.0)),
        )
        self._last_warn_mono = -1e9

        self.canonical_pub = self.create_publisher(Odometry, "/uav/odom", QOS_ODOM_OUT)
        self.mavros_pub = (
            self.create_publisher(Odometry, "/mavros/odometry/out", QOS_ODOM_OUT)
            if self.publish_mavros
            else None
        )
        self.create_subscription(Odometry, self.cfg["input"]["topic"], self._on_odom, QOS_ODOM_IN)

        self.get_logger().info(
            f"OdomBridge started: source={state_source} ({loaded_path}), "
            f"in={self.cfg['input']['topic']}, mavros_out={self.publish_mavros}"
        )
        if not self.simulated and not self.calibrated:
            self.get_logger().warn(
                "Source extrinsic.calibrated or world_alignment.verified is false; "
                "publishing /uav/odom only and blocking /mavros/odometry/out."
            )

    def _warn_throttled(self, message, period=2.0):
        now = time.monotonic()
        if now - self._last_warn_mono >= period:
            self._last_warn_mono = now
            self.get_logger().warn(message)

    def _on_odom(self, msg):
        now_mono = time.monotonic()
        if not self.gate.should_process(now_mono):
            return

        exp_world = self.cfg["input"]["world_frame"]
        exp_body = self.cfg["input"]["body_frame"]
        if msg.header.frame_id != exp_world or msg.child_frame_id != exp_body:
            self._warn_throttled(
                f"frame mismatch: got ({msg.header.frame_id}, {msg.child_frame_id}), "
                f"expected ({exp_world}, {exp_body})"
            )
            return

        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        ok_stamp, stamp_reason = self.gate.check_stamp(stamp_ns, now_mono)
        if not ok_stamp:
            self._warn_throttled(stamp_reason)
            return

        p_raw = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]
        q_raw = [
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        ]
        v_raw = [msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z]
        w_raw = [msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z]

        try:
            p_ab, q_ab, v_b, w_b, pc, tc = self.adapter.adapt(
                p_raw, q_raw, v_raw, w_raw, msg.pose.covariance, msg.twist.covariance
            )
        except ValueError as exc:
            self._warn_throttled(f"rejected raw odom: {exc}")
            return

        ok_pose, pose_note = self.gate.accept_pose(p_ab, rotation(q_ab), stamp_ns, now_mono)
        if not ok_pose:
            self._warn_throttled(pose_note)
            return
        if pose_note:
            self._warn_throttled(pose_note)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "odom"
        out.child_frame_id = "base_link"
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(float, p_ab)
        out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = map(float, q_ab)
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = map(float, v_b)
        out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = map(float, w_b)
        out.pose.covariance = pc.reshape(36).tolist()
        out.twist.covariance = tc.reshape(36).tolist()

        self.canonical_pub.publish(out)
        if self.mavros_pub is not None:
            self.mavros_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomBridgeNode()

    def _on_sigterm(_signum, _frame):
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
