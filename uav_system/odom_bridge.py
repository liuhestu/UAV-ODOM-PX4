#!/usr/bin/env python3
"""Bridge raw VIO/MoCap odometry directly to PX4 via MAVROS2 /mavros/odometry/out."""
import math
import os
import signal
import time
import numpy as np
import yaml
from uav_system.geometry import OdometryAdapter, rotation
from uav_system.safety import FCU_TIMEOUT, GROUND_TIMEOUT, POSE_TIMEOUT, InputClock, claim

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from nav_msgs.msg import Odometry
    from mavros_msgs.msg import ExtendedState, State
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

    QOS_ODOM_IN = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=32, reliability=ReliabilityPolicy.RELIABLE)
    QOS_ODOM_OUT = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
except ImportError:  # Pure-Python unit tests without ROS 2 installed
    rclpy = None
    Node = object
    QOS_ODOM_IN = None
    QOS_ODOM_OUT = None


class OdomGate:
    """Bound each step against the last accepted pose, even across rejected frames."""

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
        self._last_input = None
        self._last_pose = None

    def should_process(self, now_mono):
        return now_mono - self._last_pub_mono >= self.min_period

    def accept_pose(self, position, attitude, now, *, ground_at=-math.inf):
        # Both DISARMED and ON_GROUND must have been observed during the input gap.
        reset = (self._last_input is not None and self._last_input < ground_at <= now
                 and now - self._last_input > self.stale_reset_seconds)
        self._last_input = now
        if self._last_pose is not None and not reset:
            prev_p, prev_R = self._last_pose
            dp = float(np.linalg.norm(position - prev_p))
            cosine = (np.trace(prev_R.T @ attitude) - 1.0) * 0.5
            angle = math.acos(float(np.clip(cosine, -1.0, 1.0)))
            if dp > self.max_pos_step or angle > self.max_rot_step:
                return False, f"rejected odom jump: dp={dp:.3f}m drot={angle:.3f}rad"
        self._last_pose = (position, attitude)
        self._last_pub_mono = now
        return True, "re-anchored after a ground outage" if reset else ""


def load_source_config(state_source, config_override=""):
    """Read the same source definition for launch and the odometry bridge."""
    path = config_override
    if not path:
        share = get_package_share_directory("uav_system")
        path = os.path.join(share, "config", "state_sources", f"{state_source}.yaml")
    path = os.path.abspath(os.path.expanduser(path))
    with open(path, encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    if not isinstance(cfg, dict) or not isinstance(cfg.get("source"), dict):
        raise ValueError(f"Missing source mapping in {path}")
    source = cfg["source"]
    if "launch" in source and "node" in source:
        raise ValueError(f"Specify only one of source.launch and source.node in {path}")

    # Check known drivers and topics, allowing renamed YAMLs and custom topic names.
    spec = source.get("launch", source.get("node", {}))
    topic = cfg.get("input", {}).get("topic", "")
    if not isinstance(spec, dict) or not isinstance(topic, str) or not topic.strip():
        raise ValueError(f"Invalid source definition or input.topic in {path}")
    if state_source in ("openvins", "nokov"):
        providers = {"ov_msckf": "openvins", "nokov_odometry": "nokov",
                     "/ov_msckf/odomimu": "openvins", "/nokov/odom": "nokov"}
        for value in (spec.get("package"), "/" + topic.lstrip("/")):
            if value in providers and providers[value] != state_source:
                raise ValueError(f"state_source={state_source} conflicts with {value} in {path}")
    return cfg, path


class OdomBridgeNode(Node):
    def __init__(self):
        super().__init__("odom_bridge")
        state_source = str(self.declare_parameter("state_source", "openvins").value)
        config_path = str(self.declare_parameter("source_config", "").value)
        self.cfg, loaded_path = load_source_config(state_source, config_path)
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
        self._clock_guard = InputClock(self.get_clock())
        self._disarmed_at = self._ground_at = -math.inf
        self.create_subscription(State, "/mavros/state", self._state, qos_profile_sensor_data)
        self.create_subscription(ExtendedState, "/mavros/extended_state", self._ground, qos_profile_sensor_data)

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

    def _state(self, msg):
        at = self._clock_guard.sample("state", msg, FCU_TIMEOUT)
        self._disarmed_at = at if at is not None and msg.connected and not msg.armed else -math.inf

    def _ground(self, msg):
        at = self._clock_guard.sample("ground", msg, GROUND_TIMEOUT)
        self._ground_at = at if at is not None and msg.landed_state == 1 else -math.inf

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

        if self._clock_guard.sample("odom", msg, POSE_TIMEOUT) is None:
            self._warn_throttled("invalid, stale or out-of-order odometry timestamp")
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

        if np.linalg.norm(v_b) > self.gate.max_speed or np.linalg.norm(w_b) > self.gate.max_omega:
            self._warn_throttled("odometry velocity exceeds limits")
            return
        ground_at = -math.inf
        if now_mono - self._disarmed_at <= FCU_TIMEOUT and now_mono - self._ground_at <= GROUND_TIMEOUT:
            ground_at = min(self._disarmed_at, self._ground_at)
        ok_pose, pose_note = self.gate.accept_pose(p_ab, rotation(q_ab), now_mono, ground_at=ground_at)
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
    with claim("odom_bridge"):
        _run(args)


def _run(args):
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
