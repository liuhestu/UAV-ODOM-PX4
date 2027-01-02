#!/usr/bin/env python3
"""Thin ROS 2 bridge converting NOKOV SDK rigid bodies to nav_msgs/Odometry.

This node only bridges raw motion-capture rigid body measurements:
- Converts SDK millimetres to metres (fixed 0.001 scale).
- Applies optional right-handed world_axis_map so nokov_world is Z-up.
- Estimates body-frame linear and angular velocities from consecutive valid frames.
- Leaves rigid-body-to-base_link extrinsics (T_SB), world alignment (T_AW),
  and flight gating exclusively to uav_system odom_bridge.
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry

try:
    from nokov import nokovsdk
except (ImportError, OSError) as exc:
    nokovsdk = None
    NOKOV_IMPORT_ERROR = exc
else:
    NOKOV_IMPORT_ERROR = None

POSITION_SCALE_M_PER_MM = 0.001


def _mat_transpose(matrix):
    return [[matrix[col][row] for col in range(3)] for row in range(3)]


def _mat_multiply(left, right):
    return [
        [sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3)]
        for row in range(3)
    ]


def _mat_vector(matrix, vector):
    return [sum(matrix[row][k] * vector[k] for k in range(3)) for row in range(3)]


def _determinant(matrix):
    return (
        matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0])
    )


def parse_axis_map(value, parameter_name="world_axis_map"):
    """Parse [x, z, -y] into a right-handed 3x3 orthogonal rotation matrix."""
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{parameter_name} must be a 3-item list such as [x, y, z]")
    axis_index = {"x": 0, "y": 1, "z": 2}
    matrix = [[0.0] * 3 for _ in range(3)]
    used = set()
    for out_axis, item in enumerate(value):
        token = str(item).strip().lower()
        sign = -1.0 if token.startswith("-") else 1.0
        src_axis = token[1:] if token[:1] in ("+", "-") else token
        if src_axis not in axis_index or src_axis in used:
            raise ValueError(f"{parameter_name}={value} invalid: x/y/z must each appear once")
        used.add(src_axis)
        matrix[out_axis][axis_index[src_axis]] = sign
    if _determinant(matrix) < 0.5:
        raise ValueError(f"{parameter_name}={value} is left-handed; use a right-handed mapping")
    return matrix


MAX_VALID_POS_MM = 100000.0  # Reject NOKOV 9999999.0 mm out-of-view sentinel (>100 m)


def normalize_quaternion(quaternion):
    if not all(math.isfinite(v) for v in quaternion):
        return None
    norm = math.sqrt(sum(v * v for v in quaternion))
    # Real NOKOV quaternions have unit norm; lost-tracking frames emit (9999999, 9999999, 9999999, 1).
    if norm < 0.5 or norm > 1.5:
        return None
    return [v / norm for v in quaternion]


def quaternion_to_matrix(quaternion):
    x, y, z, w = quaternion
    return [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ]


def matrix_to_quaternion(matrix):
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        q = [
            (matrix[2][1] - matrix[1][2]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
            (matrix[1][0] - matrix[0][1]) / scale,
            0.25 * scale,
        ]
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        q = [
            0.25 * scale,
            (matrix[0][1] + matrix[1][0]) / scale,
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[2][1] - matrix[1][2]) / scale,
        ]
    elif matrix[1][1] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        q = [
            (matrix[0][1] + matrix[1][0]) / scale,
            0.25 * scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            (matrix[0][2] - matrix[2][0]) / scale,
        ]
    else:
        scale = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        q = [
            (matrix[0][2] + matrix[2][0]) / scale,
            (matrix[1][2] + matrix[2][1]) / scale,
            0.25 * scale,
            (matrix[1][0] - matrix[0][1]) / scale,
        ]
    return normalize_quaternion(q)


def rotation_vector(prev_rotation, curr_rotation, dt):
    """Compute body-frame angular velocity (rad/s) from consecutive rotations."""
    relative = _mat_multiply(_mat_transpose(prev_rotation), curr_rotation)
    cosine = max(-1.0, min(1.0, (relative[0][0] + relative[1][1] + relative[2][2] - 1.0) / 2.0))
    angle = math.acos(cosine)
    if angle < 1.0e-7:
        return [0.0, 0.0, 0.0]
    sine = math.sin(angle)
    if abs(sine) < 1.0e-7:
        return [0.0, 0.0, 0.0]
    factor = angle / (2.0 * sine * dt)
    return [
        factor * (relative[2][1] - relative[1][2]),
        factor * (relative[0][2] - relative[2][0]),
        factor * (relative[1][0] - relative[0][1]),
    ]


def diagonal_covariance(linear_var, angular_var):
    result = [0.0] * 36
    for idx in (0, 7, 14):
        result[idx] = float(linear_var)
    for idx in (21, 28, 35):
        result[idx] = float(angular_var)
    return result


def transform_pose(world_matrix, raw_pos_mm, raw_quat_xyzw, max_abs_pos_mm=MAX_VALID_POS_MM):
    """Map raw SDK mm pose and xyzw quaternion into right-handed Z-up metres."""
    if not all(math.isfinite(v) for v in raw_pos_mm):
        return None
    if max(abs(v) for v in raw_pos_mm) > max_abs_pos_mm:
        return None
    quat = normalize_quaternion(raw_quat_xyzw)
    if quat is None:
        return None
    scaled = [v * POSITION_SCALE_M_PER_MM for v in raw_pos_mm]
    pos_world = _mat_vector(world_matrix, scaled)
    rot_world_body = _mat_multiply(world_matrix, quaternion_to_matrix(quat))
    quat_world_body = matrix_to_quaternion(rot_world_body)
    if quat_world_body is None:
        return None
    return pos_world, rot_world_body, quat_world_body


class NokovOdometryNode(Node):
    """Connect to NOKOV Seeker server and publish body-twist nav_msgs/Odometry."""

    def __init__(self):
        super().__init__("nokov_odometry")
        if nokovsdk is None:
            raise RuntimeError(
                f"Cannot import NOKOV Python SDK ({NOKOV_IMPORT_ERROR}); install nokovpy wheel first"
            )

        self.server_ip = str(self.declare_parameter("server_ip", "10.1.1.198").value)
        self.rigid_body_name = str(self.declare_parameter("rigid_body_name", "uav_jetson").value)
        self.rigid_body_id = int(self.declare_parameter("rigid_body_id", -1).value)
        world_map_param = list(self.declare_parameter("world_axis_map", ["x", "y", "z"]).value)
        self.world_matrix = parse_axis_map(world_map_param, "world_axis_map")

        self.output_topic = str(self.declare_parameter("output_topic", "/nokov/odom").value)
        self.frame_id = str(self.declare_parameter("frame_id", "nokov_world").value)
        self.child_frame_id = str(self.declare_parameter("child_frame_id", "rigid_body").value)

        self.alpha = float(self.declare_parameter("velocity_smoothing_alpha", 0.35).value)
        self.minimum_dt = float(self.declare_parameter("minimum_dt", 0.001).value)
        self.maximum_dt = float(self.declare_parameter("maximum_dt", 0.25).value)
        self.tracking_valid_mask = int(self.declare_parameter("tracking_valid_mask", 0).value)
        self.max_mean_error = float(self.declare_parameter("max_mean_error", 0.0).value)
        self.expected_rate = float(self.declare_parameter("expected_rate", 100.0).value)
        self.stale_timeout = float(self.declare_parameter("stale_timeout", 0.5).value)
        self.reject_zero_pose = bool(self.declare_parameter("reject_zero_pose", True).value)
        self.max_frozen_frames = int(self.declare_parameter("max_frozen_frames", 15).value)
        self.connect_retry_seconds = float(self.declare_parameter("connect_retry_seconds", 2.0).value)

        pos_std = float(self.declare_parameter("position_stddev", 0.005).value)
        ori_std = float(self.declare_parameter("orientation_stddev", 0.02).value)
        lin_std = float(self.declare_parameter("linear_velocity_stddev", 0.05).value)
        ang_std = float(self.declare_parameter("angular_velocity_stddev", 0.10).value)
        if not (0.0 < self.alpha <= 1.0):
            raise ValueError("velocity_smoothing_alpha must be in (0, 1]")
        if self.minimum_dt <= 0.0 or self.maximum_dt <= self.minimum_dt:
            raise ValueError("require 0 < minimum_dt < maximum_dt")

        self.pose_cov = diagonal_covariance(pos_std ** 2, ori_std ** 2)
        self.twist_cov = diagonal_covariance(lin_std ** 2, ang_std ** 2)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=32,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(Odometry, self.output_topic, qos)

        self.lock = threading.RLock()
        self.prev_time = None
        self.prev_pos = None
        self.prev_rot = None
        self.vel_body = [0.0, 0.0, 0.0]
        self.omega_body = [0.0, 0.0, 0.0]
        self.last_rx_monotonic = None
        self.rate_window_start = time.monotonic()
        self.rate_window_count = 0
        self._last_raw_sample = None
        self._frozen_count = 0
        self._frozen_warned = False
        self._waiting_warns = 0
        self._stale_warned = False

        self.client = nokovsdk.PySDKClient()
        version = self.client.PyNokovVersion()
        self.get_logger().info(
            f"NOKOV SDK {version[0]}.{version[1]}.{version[2]}.{version[3]}; connecting to {self.server_ip}"
        )
        resolved_name = self._connect_with_retry()
        self.data_callback = self._on_mocap_frame
        cb_rc = self.client.PySetDataCallback(self.data_callback, None)
        if cb_rc != 0:
            raise RuntimeError(f"PySetDataCallback failed (rc={cb_rc})")
        self.client.PySetVerbosityLevel(0)

        self.get_logger().info(
            f"NOKOV connected: body={resolved_name} (ID={self.rigid_body_id}), "
            f"topic={self.output_topic}, frames={self.frame_id}->{self.child_frame_id}"
        )
        self.status_timer = self.create_timer(1.0, self._status_callback)

    def _connect_with_retry(self):
        retry = max(0.2, self.connect_retry_seconds)
        max_warns = 3
        attempts = 0
        while rclpy.ok():
            attempts += 1
            result = self.client.Initialize(self.server_ip.encode("utf-8"))
            if result == 0:
                try:
                    return self._resolve_rigid_body()
                except RuntimeError as exc:
                    if attempts < max_warns:
                        self.get_logger().warn(f"NOKOV rigid body lookup pending ({exc}); retrying in {retry:.1f}s")
                    elif attempts == max_warns:
                        self.get_logger().warn(
                            f"NOKOV rigid body lookup still pending after {attempts} attempts ({exc}); retrying silently"
                        )
            else:
                if attempts < max_warns:
                    self.get_logger().warn(
                        f"NOKOV server {self.server_ip} connect failed (rc={result}); retrying in {retry:.1f}s"
                    )
                elif attempts == max_warns:
                    self.get_logger().warn(
                        f"NOKOV server {self.server_ip} unreachable after {attempts} attempts (rc={result}); retrying silently"
                    )
            time.sleep(retry)
        raise RuntimeError("Interrupted while connecting to NOKOV server")

    def _read_descriptions(self):
        pointer = nokovsdk.POINTER(nokovsdk.DataDescriptions)()
        result = self.client.PyGetDataDescriptions(pointer)
        if result != 0 or not pointer:
            if self.rigid_body_id >= 0:
                self.get_logger().warn(
                    f"NOKOV returned no descriptions (rc={result}); using rigid_body_id={self.rigid_body_id}"
                )
                return {}
            raise RuntimeError(f"PyGetDataDescriptions failed (rc={result})")
        descriptions = {}
        data = pointer.contents
        for idx in range(data.nDataDescriptions):
            desc = data.arrDataDescriptions[idx]
            if desc.type != nokovsdk.DataDescriptors.Descriptor_RigidBody.value:
                continue
            rb = desc.Data.RigidBodyDescription.contents
            name = bytes(rb.szName).split(b"\0", 1)[0].decode("utf-8", errors="replace")
            descriptions[int(rb.ID)] = name
        return descriptions

    def _resolve_rigid_body(self):
        descriptions = self._read_descriptions()
        if self.rigid_body_id >= 0:
            if descriptions and self.rigid_body_id not in descriptions:
                avail = ", ".join(f"{n}(ID={i})" for i, n in sorted(descriptions.items()))
                raise RuntimeError(f"rigid_body_id={self.rigid_body_id} not found; available: {avail}")
            return descriptions.get(self.rigid_body_id, "<id>")
        if not self.rigid_body_name:
            raise ValueError("rigid_body_name must be non-empty when rigid_body_id < 0")
        matches = [bid for bid, name in descriptions.items() if name == self.rigid_body_name]
        if not matches:
            avail = ", ".join(f"{n}(ID={i})" for i, n in sorted(descriptions.items())) or "none"
            raise RuntimeError(f"rigid_body_name={self.rigid_body_name!r} not found; available: {avail}")
        if len(matches) > 1:
            raise RuntimeError(f"rigid_body_name={self.rigid_body_name!r} matched IDs {matches}; specify rigid_body_id")
        self.rigid_body_id = matches[0]
        return self.rigid_body_name

    def _find_body(self, frame):
        for idx in range(frame.nRigidBodies):
            body = frame.RigidBodies[idx]
            if int(body.ID) == self.rigid_body_id:
                return body
        return None

    def _on_mocap_frame(self, data_ptr, _user_data):
        if not data_ptr or not rclpy.ok():
            return
        body = self._find_body(data_ptr.contents)
        if body is None:
            return
        if self.tracking_valid_mask and not (int(body.params) & self.tracking_valid_mask):
            return
        if self.max_mean_error > 0.0 and float(body.MeanError) > self.max_mean_error:
            return

        raw_sample = (
            float(body.x), float(body.y), float(body.z),
            float(body.qx), float(body.qy), float(body.qz), float(body.qw),
        )
        if self.reject_zero_pose and (abs(raw_sample[0]) + abs(raw_sample[1]) + abs(raw_sample[2])) < 1.0e-9:
            return
        if self.max_frozen_frames > 0:
            with self.lock:
                if raw_sample == self._last_raw_sample:
                    self._frozen_count += 1
                    if self._frozen_count >= self.max_frozen_frames:
                        if not self._frozen_warned:
                            self._frozen_warned = True
                            self.get_logger().warn(
                                f"NOKOV rigid body frozen for {self._frozen_count} frames (occluded?); suppressing output"
                            )
                        return
                else:
                    self._last_raw_sample = raw_sample
                    self._frozen_count = 0
                    self._frozen_warned = False

        transformed = transform_pose(
            self.world_matrix,
            raw_sample[:3],
            raw_sample[3:],
        )
        if transformed is None:
            return
        pos_w, rot_wb, quat_wb = transformed
        now_mono = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        with self.lock:
            if self.prev_time is not None:
                dt = now_mono - self.prev_time
                if dt < self.minimum_dt:
                    return
                if dt <= self.maximum_dt:
                    vel_w = [(pos_w[i] - self.prev_pos[i]) / dt for i in range(3)]
                    raw_vel_b = _mat_vector(_mat_transpose(rot_wb), vel_w)
                    raw_omega_b = rotation_vector(self.prev_rot, rot_wb, dt)
                    a = self.alpha
                    self.vel_body = [a * raw_vel_b[i] + (1.0 - a) * self.vel_body[i] for i in range(3)]
                    self.omega_body = [a * raw_omega_b[i] + (1.0 - a) * self.omega_body[i] for i in range(3)]
                else:
                    self.vel_body = [0.0, 0.0, 0.0]
                    self.omega_body = [0.0, 0.0, 0.0]
            self.prev_time = now_mono
            self.prev_pos = pos_w
            self.prev_rot = rot_wb
            self.last_rx_monotonic = now_mono
            self.rate_window_count += 1
            vel_b = list(self.vel_body)
            omega_b = list(self.omega_body)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = pos_w
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = quat_wb
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z = vel_b
        msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z = omega_b
        msg.pose.covariance = self.pose_cov
        msg.twist.covariance = self.twist_cov
        self.pub.publish(msg)

    def _status_callback(self):
        now = time.monotonic()
        with self.lock:
            last_rx = self.last_rx_monotonic
            elapsed = now - self.rate_window_start
            count = self.rate_window_count
            if elapsed >= 5.0:
                self.rate_window_start = now
                self.rate_window_count = 0
        if last_rx is None:
            self._waiting_warns += 1
            if self._waiting_warns < 3:
                self.get_logger().warn("Waiting for first valid NOKOV rigid body frame")
            elif self._waiting_warns == 3:
                self.get_logger().warn("No valid NOKOV rigid body frame after 3s; waiting silently")
        elif now - last_rx > self.stale_timeout:
            if not self._stale_warned:
                self._stale_warned = True
                self.get_logger().warn(f"NOKOV frame stale for {now - last_rx:.2f}s; waiting silently")
        else:
            if self._stale_warned or self._waiting_warns >= 3:
                self.get_logger().info("NOKOV valid rigid body frames active")
            self._waiting_warns = 0
            self._stale_warned = False
        if elapsed >= 5.0 and count > 0:
            rate = count / elapsed
            if self.expected_rate > 0.0 and rate < 0.8 * self.expected_rate:
                self.get_logger().warn(f"NOKOV publish rate {rate:.1f}Hz < expected {self.expected_rate:.1f}Hz")
            else:
                self.get_logger().info(f"NOKOV publish rate {rate:.1f}Hz")

    def destroy_node(self):
        try:
            if hasattr(self, "client") and hasattr(self.client, "Uninitialize"):
                self.client.Uninitialize()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NokovOdometryNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
