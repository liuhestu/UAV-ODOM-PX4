#!/usr/bin/env python3
"""Own configured ROS 2 source launches and direct nodes. No shell commands or flight services."""
import fcntl
import hashlib
import os
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import yaml
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from uav_system.msg import SourceStatus
from uav_core.source_config import load_source
from uav_core.runtime import (
    QOS_ODOM_STREAM,
    QOS_RELIABLE_LATEST,
    now_msg,
    stamp_to_sec,
    wall_loop,
)


def _node_fqn(name, namespace):
    ns = (namespace or "/").rstrip("/")
    return f"{ns}/{name}" if ns else f"/{name}"


def _terminate_children(children):
    for _, proc in children:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 3.0
    for _, proc in children:
        remaining = max(0.0, deadline - time.monotonic())
        try:
            proc.wait(timeout=remaining)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
    for _, proc in children:
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass


def main(args=None):
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    key = hashlib.sha256(f"ros2-domain-{domain}".encode()).hexdigest()[:16]
    lock_file = open(f"/tmp/uav-source-{key}.lock", "w")
    fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)

    rclpy.init(args=args)
    node = Node("state_source_manager")
    temp_files = []
    children = []
    try:
        source_config = str(node.declare_parameter("source_config", "").value)
        start_source = bool(node.declare_parameter("start_source", True).value)
        if not source_config:
            raise ValueError("source_config parameter is required")
        cfg = load_source(source_config)

        pub = node.create_publisher(SourceStatus, "/uav/source/status", QOS_RELIABLE_LATEST)
        session = str(uuid.uuid4())
        last_raw = [None]
        failure = [""]
        mutex = threading.RLock()

        def received(msg):
            with mutex:
                last_raw[0] = (time.monotonic(), msg.header.stamp)

        node.create_subscription(Odometry, cfg["input"]["topic"], received, QOS_ODOM_STREAM)

        if start_source:
            # Give DDS graph brief discovery window before duplicate check.
            deadline = time.monotonic() + 0.3
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            existing = {_node_fqn(n, ns) for n, ns in node.get_node_names_and_namespaces()}
            owned_nodes = set(cfg["source"].get("owned_nodes", []))
            owned_nodes.update("/" + item["name"] for item in cfg["source"].get("nodes", []))
            conflicts = existing.intersection(owned_nodes)
            if conflicts:
                raise RuntimeError("source nodes already running: " + str(sorted(conflicts)))

            for item in cfg["source"]["launches"]:
                cmd = ["ros2", "launch", item["package"], item["file"]]
                for k, v in item.get("args", {}).items():
                    val = str(v).lower() if isinstance(v, bool) else str(v)
                    cmd.append(f"{k}:={val}")
                proc = subprocess.Popen(cmd, start_new_session=True)
                children.append((f"{item['package']}/{item['file']}", proc))

            for item in cfg["source"].get("nodes", []):
                cmd = [
                    "ros2", "run", item["package"], item["executable"],
                    "--ros-args", "-r", f"__node:={item['name']}",
                ]
                params = item.get("params", {})
                if params:
                    tf = tempfile.NamedTemporaryFile("w", suffix=".yaml", prefix="uav_src_", delete=False)
                    yaml.safe_dump({item["name"]: {"ros__parameters": params}}, tf, sort_keys=False)
                    tf.close()
                    temp_files.append(tf.name)
                    cmd.extend(["--params-file", tf.name])
                proc = subprocess.Popen(cmd, start_new_session=True)
                children.append((item["name"], proc))

        def tick():
            now = now_msg(node)
            now_s = stamp_to_sec(now)
            for label, proc in children:
                rc = proc.poll()
                if rc is not None and not failure[0]:
                    failure[0] = f"source process exited: {label} ({rc})"
            with mutex:
                raw = last_raw[0]
            timeout = cfg["adapter"]["stale_timeout"]
            fresh = bool(
                raw
                and time.monotonic() - raw[0] <= timeout
                and stamp_to_sec(raw[1]) > 0
                and -0.05 <= (now_s - stamp_to_sec(raw[1])) <= timeout
            )
            msg = SourceStatus()
            msg.header.stamp = now
            msg.session_id = session
            msg.simulated = cfg["source"]["simulated"]
            msg.calibrated = cfg["extrinsic"]["calibrated"] and cfg["world_alignment"]["verified"]
            msg.healthy = bool(fresh and not failure[0])
            msg.detail = failure[0] or ("raw odometry fresh" if fresh else "waiting for fresh raw odometry")
            pub.publish(msg)

        wall_loop(node, 10, tick)
    finally:
        _terminate_children(children)
        for path in temp_files:
            try:
                os.unlink(path)
            except OSError:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock_file.close()


if __name__ == "__main__":
    main()
