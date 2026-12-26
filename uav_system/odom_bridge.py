#!/usr/bin/env python3
"""Bridge raw VIO/MoCap odometry directly to PX4 via MAVROS2 /mavros/odometry/out."""
import math
import os
import signal
import time
import numpy as np
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from uav_system.geometry import OdometryAdapter, rotation

QOS_ODOM_IN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=32, reliability=ReliabilityPolicy.RELIABLE)
QOS_ODOM_OUT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)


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
        ev_rate = float(bridge.get("ev_rate_hz", 30.0))
        self.min_period = 1.0 / ev_rate if ev_rate > 0.0 else 0.0
        self.max_pos_step = float(bridge.get("max_position_step", 0.5))
        self.max_rot_step = float(bridge.get("max_rotation_step_rad", 0.6))

        self._last_pub_mono = -1e9
        self._last_warn_mono = -1e9
        self._last_pose = None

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
        exp_world = self.cfg["input"]["world_frame"]
        exp_body = self.cfg["input"]["body_frame"]
        if msg.header.frame_id != exp_world or msg.child_frame_id != exp_body:
            self._warn_throttled(
                f"frame mismatch: got ({msg.header.frame_id}, {msg.child_frame_id}), "
                f"expected ({exp_world}, {exp_body})"
            )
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

        if self._last_pose is not None:
            prev_p, prev_R = self._last_pose
            R_cur = rotation(q_ab)
            dp = float(np.linalg.norm(p_ab - prev_p))
            cos_ang = float(np.clip((np.trace(prev_R.T @ R_cur) - 1.0) * 0.5, -1.0, 1.0))
            drot = float(math.acos(cos_ang))
            if dp > self.max_pos_step or drot > self.max_rot_step:
                self._warn_throttled(f"rejected odom jump: dp={dp:.3f}m drot={drot:.3f}rad")
                return
            self._last_pose = (p_ab, R_cur)
        else:
            self._last_pose = (p_ab, rotation(q_ab))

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
        now_mono = time.monotonic()
        if self.mavros_pub is not None and (now_mono - self._last_pub_mono) >= self.min_period:
            self._last_pub_mono = now_mono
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
