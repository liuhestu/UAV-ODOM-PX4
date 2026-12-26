#!/usr/bin/env python3
"""PX4 single-EKF listener observer through MAVROS2 SERIAL_CONTROL.

Only five fixed read-only listener commands are permitted. Unsupported firmware,
missing output, multi-EKF, shell interference, or stale fields -> no evidence.
No new serial connection, parameter writes, arming, or mode commands.
"""
from pathlib import Path
import struct
import re
import threading
import time
import yaml
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.srv import GetParameters
from mavros_msgs.msg import Mavlink, State
from mavros_msgs.srv import ParamPull
from uav_system.msg import SourceStatus, EvStatus
from flight_supervisor.checks import (
    TOPICS,
    SINGLE_EKF_PARAMETERS,
    parse_listener,
    inspect_listener,
    verify_single_ekf_parameters,
)
from uav_core.runtime import (
    Inbox,
    QOS_BEST_EFFORT_LATEST,
    QOS_MAVLINK_STREAM,
    QOS_MAVLINK_TX,
    QOS_RELIABLE_LATEST,
    call_service,
    extract_parameter_value,
    now_msg,
)


def encode(data, seq, system, component, flags=6):
    raw = data.encode("ascii")
    if len(raw) > 70:
        raise ValueError("SERIAL_CONTROL data exceeds 70 bytes")
    payload = struct.pack("<IHBBB70s", 0, 0, 10, flags, len(raw), raw.ljust(70, b"\0"))
    header = bytes([79, seq, system, component, 126])
    crc = 0xFFFF
    for b in header + payload + bytes([220]):
        tmp = b ^ (crc & 255)
        tmp ^= (tmp << 4) & 255
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 65535
    return payload, crc


def encode_v2(data, seq, system, component, target_system=1, target_component=1, flags=6):
    raw = data.encode("ascii")
    if len(raw) > 70:
        raise ValueError("SERIAL_CONTROL data exceeds 70 bytes")
    payload = struct.pack(
        "<IHBBB70sBB", 0, 0, 10, flags, len(raw), raw.ljust(70, b"\0"),
        int(target_system), int(target_component),
    )
    trimmed = payload.rstrip(b"\0") or b"\0"
    header = bytes([len(trimmed), 0, 0, seq, system, component, 126, 0, 0])
    crc = 0xFFFF
    for b in header + trimmed + bytes([220]):
        tmp = b ^ (crc & 255)
        tmp ^= (tmp << 4) & 255
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 65535
    return trimmed, crc


def _default_config():
    return str(Path(get_package_share_directory("uav_system")) / "config/system/flight_supervisor.yaml")


def main(args=None):
    rclpy.init(args=args)
    node = Node("px4_ev_observer")
    cb_group = ReentrantCallbackGroup()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    seq = [0]
    to_pub = None
    p = None

    def send(command, flags=6):
        payload, crc = encode_v2(
            command, seq[0], p["sender_system_id"], p["sender_component_id"],
            p["target_system_id"], p["target_component_id"], flags=flags,
        )
        padded = payload.ljust(((len(payload) + 7) // 8) * 8, b"\0")
        msg = Mavlink()
        msg.header.stamp = now_msg(node)
        msg.framing_status = Mavlink.FRAMING_OK
        msg.magic = Mavlink.MAVLINK_V20
        msg.len = len(payload)
        msg.incompat_flags = 0
        msg.compat_flags = 0
        msg.seq = seq[0]
        msg.sysid = p["sender_system_id"]
        msg.compid = p["sender_component_id"]
        msg.msgid = 126
        msg.checksum = crc
        msg.payload64 = list(struct.unpack(f"<{len(padded) // 8}Q", padded))
        seq[0] = (seq[0] + 1) % 256
        to_pub.publish(msg)

    try:
        cfg_file = str(node.declare_parameter("config_file", "").value) or _default_config()
        p = yaml.safe_load(Path(cfg_file).read_text(encoding="utf-8"))["observer"]
        mavlink_source = str(node.declare_parameter("mavlink_source_topic", "/uas1/mavlink_source").value)
        mavlink_sink = str(node.declare_parameter("mavlink_sink_topic", "/uas1/mavlink_sink").value)

        box = Inbox(node)
        box.subscribe("/uav/source/status", SourceStatus, "source", qos=QOS_RELIABLE_LATEST)
        box.subscribe("/mavros/state", State, "fcu", qos=QOS_BEST_EFFORT_LATEST)
        pub = node.create_publisher(EvStatus, "/uav/px4/ev_status", QOS_RELIABLE_LATEST)
        to_pub = node.create_publisher(Mavlink, mavlink_sink, QOS_MAVLINK_TX)
        pull_client = node.create_client(ParamPull, "/mavros/param/pull", callback_group=cb_group)
        param_get_client = node.create_client(GetParameters, "/mavros/param/get_parameters", callback_group=cb_group)

        cv = threading.Condition()
        received = {"text": ""}

        def serial(msg):
            if (
                msg.framing_status != Mavlink.FRAMING_OK
                or msg.msgid != 126
                or msg.sysid != p["target_system_id"]
                or msg.compid != p["target_component_id"]
            ):
                return
            payload = b"".join(struct.pack("<Q", n) for n in msg.payload64)[:msg.len]
            payload = payload.ljust(79, b"\0")
            device, count = payload[6], payload[8]
            if device != 10 or count > 70:
                return
            with cv:
                received["text"] = (received["text"] + payload[9:9 + count].decode("utf-8", errors="replace"))[-16000:]
                cv.notify_all()

        node.create_subscription(Mavlink, mavlink_source, serial, QOS_MAVLINK_STREAM, callback_group=cb_group)
        parameters_ready = False

        def verify_single_ekf():
            nonlocal parameters_ready
            if not parameters_ready:
                node.get_logger().info("PX4 EV observer: waiting for MAVROS parameter download")
                reply = call_service(pull_client, ParamPull.Request(force_pull=False), timeout=15.0)
                if not reply.success or reply.param_received <= 0:
                    raise ValueError("waiting for complete MAVROS parameter download")
                parameters_ready = True
                node.get_logger().info(f"PX4 EV observer: MAVROS parameter download ready ({reply.param_received} parameters)")
            req = GetParameters.Request(names=list(SINGLE_EKF_PARAMETERS))
            reply = call_service(param_get_client, req, timeout=2.0)
            if len(reply.values) != len(SINGLE_EKF_PARAMETERS):
                parameters_ready = False
                raise ValueError("single EKF parameter response size mismatch")
            parameters = {}
            for name, pval in zip(SINGLE_EKF_PARAMETERS, reply.values):
                val = extract_parameter_value(pval)
                if val is None:
                    parameters_ready = False
                    raise ValueError("single EKF parameter unavailable after MAVROS parameter download: " + name)
                parameters[name] = int(val)
            verify_single_ekf_parameters(parameters)

        def query(topic):
            with cv:
                received["text"] = ""
            send("listener " + topic + " -n 1 -i 0\n")
            deadline = time.monotonic() + p["query_timeout"]
            with cv:
                while rclpy.ok() and time.monotonic() < deadline:
                    clean = re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", received["text"])
                    if re.search(r"nsh>\s*$", clean) and ("TOPIC:" in clean or "never published" in clean or "not found" in clean):
                        return parse_listener(topic, received["text"])
                    cv.wait(timeout=min(0.1, max(0.0, deadline - time.monotonic())))
            raise ValueError("PX4 listener timeout: " + topic)

        send("\n")
        previous = None
        previous_reset = None
        while rclpy.ok():
            start = time.monotonic()
            msg = EvStatus()
            msg.header.stamp = now_msg(node)
            try:
                with box.lock:
                    source = box.get("source", p["source_timeout"])
                    fcu = box.get("fcu", p["source_timeout"])
                if not fcu or not fcu.connected:
                    parameters_ready = False
                    raise ValueError("source/FCU unavailable")
                if not source or not source.healthy:
                    raise ValueError("source/FCU unavailable")
                if to_pub.get_subscription_count() == 0:
                    raise ValueError("MAVROS raw MAVLink bridge unavailable")
                verify_single_ekf()
                samples = {topic: query(topic) for topic in TOPICS}
                msg.header.stamp = now_msg(node)
                msg.source_session_id = source.session_id
                msg.received, msg.fused, msg.reset_counter, failures = inspect_listener(samples, p["max_px4_age"])
                msg.reset_valid = True
                msg.detail = "single EKF instance 0: " + ("; ".join(failures) if failures else "EV position/height fusion observed")
                if previous_reset is not None and previous_reset != msg.reset_counter:
                    local = samples.get("vehicle_local_position", {})
                    flags = samples.get("estimator_status_flags", {})
                    node.get_logger().warn(
                        "PX4 estimator reset: counters=%s->%s heading=%s delta_heading=%s heading_reset_counter=%s EV_pos=%s EV_hgt=%s EV_yaw=%s reject_yaw=%s" % (
                            previous_reset, msg.reset_counter, local.get("heading"), local.get("delta_heading"),
                            local.get("heading_reset_counter"), flags.get("cs_ev_pos"), flags.get("cs_ev_hgt"),
                            flags.get("cs_ev_yaw"), flags.get("reject_yaw"),
                        )
                    )
                previous_reset = msg.reset_counter
            except (ValueError, KeyError, TypeError, RuntimeError) as exc:
                msg.detail = str(exc)
            snapshot = (msg.received, msg.fused, msg.reset_valid, msg.detail)
            if snapshot != previous:
                if msg.received and msg.fused:
                    node.get_logger().info("PX4 EV evidence: " + msg.detail)
                else:
                    node.get_logger().warn("PX4 EV evidence: " + msg.detail)
                previous = snapshot
            pub.publish(msg)
            time.sleep(max(0.01, p["poll_seconds"] - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        if to_pub is not None and p is not None:
            try:
                send("", 0)
            except Exception:
                pass
        try:
            executor.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
