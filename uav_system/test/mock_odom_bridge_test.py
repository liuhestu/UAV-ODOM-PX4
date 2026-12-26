#!/usr/bin/env python3
"""Software-only end-to-end ROS 2 mock chain check for uav_system.launch.py + odom_bridge."""
import os
import signal
import subprocess
import tempfile
import time
import yaml
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

MOCK_CFG = {
    "source": {"simulated": True},
    "input": {
        "topic": "/mock/odom",
        "world_frame": "mock_world",
        "body_frame": "mock_body",
        "linear_velocity_frame": "body",
        "angular_velocity_frame": "body",
        "orientation_covariance_frame": "body",
    },
    "extrinsic": {
        "calibrated": True,
        "translation_xyz": [0.0, 0.0, -0.1],
        "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
    },
    "world_alignment": {
        "verified": True,
        "translation_xyz": [0.0, 0.0, 0.0],
        "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
    },
    "bridge": {
        "ev_rate_hz": 30.0,
        "max_position_step": 0.5,
        "max_rotation_step_rad": 0.6,
        "pose_variance_floor": [1e-4, 1e-4, 1e-4, 4e-4, 4e-4, 4e-4],
        "twist_variance_floor": [1e-3] * 6,
    },
}


def main():
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as tmp:
        yaml.safe_dump(MOCK_CFG, tmp)
        cfg_path = tmp.name

    proc = subprocess.Popen(
        [
            "ros2", "launch", "uav_system", "uav_system.launch.py",
            f"source_config:={cfg_path}",
            "start_source:=false",
            "start_mavros:=false",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )

    rclpy.init()
    node = Node("verify_mock_chain")
    qos_in = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=32, reliability=ReliabilityPolicy.RELIABLE)
    qos_out = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)

    pub = node.create_publisher(Odometry, "/mock/odom", qos_in)
    received = []
    mavros_leaked = [0]

    def on_uav(msg):
        received.append((
            msg.header.frame_id,
            msg.child_frame_id,
            round(msg.pose.pose.position.z, 3),
        ))

    node.create_subscription(Odometry, "/uav/odom", on_uav, qos_out)
    node.create_subscription(Odometry, "/mavros/odometry/out", lambda _: mavros_leaked.__setitem__(0, mavros_leaked[0] + 1), qos_out)

    cov_pose = [0.0] * 36
    cov_twist = [0.0] * 36
    for i in range(6):
        cov_pose[i * 7] = 1e-4
        cov_twist[i * 7] = 1e-3

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0 and len(received) < 10:
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "mock_world"
            msg.child_frame_id = "mock_body"
            msg.pose.pose.position.z = 1.0
            msg.pose.pose.orientation.w = 1.0
            msg.pose.covariance = cov_pose
            msg.twist.covariance = cov_twist
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

        assert len(received) >= 10, f"Expected >=10 /uav/odom messages, got {len(received)}"
        assert received[-1] == ("odom", "base_link", 0.9), f"Unexpected adapted pose: {received[-1]}"
        assert mavros_leaked[0] == 0, f"Simulated source leaked {mavros_leaked[0]} msgs to /mavros/odometry/out"
        print(f"VERIFY_MOCK_CHAIN_PASS: count={len(received)}, last={received[-1]}, mavros_leaked={mavros_leaked[0]}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except Exception:
                pass
        os.unlink(cfg_path)


if __name__ == "__main__":
    main()
