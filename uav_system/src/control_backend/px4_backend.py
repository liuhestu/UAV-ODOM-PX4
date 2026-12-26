#!/usr/bin/env python3
"""MAVROS2 boundary. No controller math, firmware writes, or automatic arm."""
import copy
import math
from pathlib import Path
import time
import numpy as np
import yaml
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
import tf2_ros
from rcl_interfaces.srv import GetParameters
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from mavros_msgs.msg import State, ExtendedState, AttitudeTarget
from mavros_msgs.srv import SetMode, CommandBool
from uav_system.msg import SourceStatus, SystemStatus
from uav_core.geometry import rotation, covariance
from uav_core.validation import positive, attitude_target
from uav_core.runtime import (
    Inbox,
    QOS_BEST_EFFORT_LATEST,
    QOS_ODOM_STREAM,
    QOS_RELIABLE_LATEST,
    ThrottleLogger,
    call_service,
    extract_parameter_value,
    now_msg,
    now_sec,
    stamp_to_sec,
    wall_loop,
    xyz,
    xyzw,
)


def _default_config():
    return str(Path(get_package_share_directory("uav_system")) / "config/system/px4.yaml")


def main(args=None):
    rclpy.init(args=args)
    node = Node("control_backend")
    cb_group = ReentrantCallbackGroup()
    try:
        cfg_file = str(node.declare_parameter("config_file", "").value) or _default_config()
        params = yaml.safe_load(Path(cfg_file).read_text(encoding="utf-8"))
        p = dict(params["backend"])
        p["output_enabled"] = bool(node.declare_parameter("output_enabled", p.get("output_enabled", True)).value)
        p["simulation_transport"] = bool(node.declare_parameter("simulation_transport", p.get("simulation_transport", False)).value)
        positive(p, ("max_attitude_thrust",))
        if p["max_attitude_thrust"] > 1:
            raise ValueError("invalid max_attitude_thrust")

        box = Inbox(node)
        for topic, cls, key, qos in [
            ("/uav/state/odom", Odometry, "odom", QOS_ODOM_STREAM),
            ("/uav/state/health", SourceStatus, "health", QOS_RELIABLE_LATEST),
            ("/uav/command/trajectory", PoseStamped, "command", QOS_RELIABLE_LATEST),
            ("/uav/command/attitude", AttitudeTarget, "attitude", QOS_RELIABLE_LATEST),
            ("/uav/system/status", SystemStatus, "system", QOS_RELIABLE_LATEST),
            ("/mavros/state", State, "fcu", QOS_BEST_EFFORT_LATEST),
            ("/mavros/extended_state", ExtendedState, "extended", QOS_BEST_EFFORT_LATEST),
        ]:
            box.subscribe(topic, cls, key, qos=qos)

        ev_pub = node.create_publisher(Odometry, "/mavros/odometry/out", QOS_RELIABLE_LATEST)
        setpoint_pub = node.create_publisher(PoseStamped, "/mavros/setpoint_position/local", QOS_RELIABLE_LATEST)
        attitude_pub = node.create_publisher(AttitudeTarget, "/mavros/setpoint_raw/attitude", QOS_RELIABLE_LATEST)
        sent_pub = node.create_publisher(Bool, "/uav/backend/ev_sent", QOS_RELIABLE_LATEST)

        set_mode_client = node.create_client(SetMode, "/mavros/set_mode", callback_group=cb_group)
        arming_client = node.create_client(CommandBool, "/mavros/cmd/arming", callback_group=cb_group)
        mavros_param_client = node.create_client(GetParameters, "/mavros/mavros_node/get_parameters", callback_group=cb_group)
        setpoint_raw_param_client = node.create_client(GetParameters, "/mavros/setpoint_raw/get_parameters", callback_group=cb_group)

        tf_buffer = tf2_ros.Buffer()
        tf_listener = tf2_ros.TransformListener(tf_buffer, node)  # noqa: F841
        throttle = ThrottleLogger(node.get_logger())
        last_ev = [None]
        last_tx = [None]
        stream_start = [None]
        last_stream = [None]
        stream_kind = [None]
        ev_link = [None]
        cached_params = {"fcu_url": (None, 0.0), "thrust_scaling": (None, 0.0)}

        def read_remote_param(client, cache_key, param_name, ttl=2.0):
            val, ts = cached_params[cache_key]
            now_m = time.monotonic()
            if val is not None and now_m - ts < ttl:
                return val
            try:
                reply = call_service(client, GetParameters.Request(names=[param_name]), timeout=0.5)
                if reply.values:
                    parsed = extract_parameter_value(reply.values[0])
                    cached_params[cache_key] = (parsed, now_m)
                    return parsed
            except RuntimeError:
                pass
            return None

        def transport_ok():
            if not p["simulation_transport"]:
                return True
            return read_remote_param(mavros_param_client, "fcu_url", "fcu_url") == "udp://:14540@127.0.0.1:14557"

        def eligible():
            status = box.get("system", p["status_timeout"])
            return bool(
                p["output_enabled"]
                and transport_ok()
                and status
                and status.arm_ready
                and status.backend_output_enabled
                and status.simulation_transport == p["simulation_transport"]
                and (not status.simulated or p["simulation_transport"])
            )

        def mode(req, res):
            with box.lock:
                fcu = box.get("fcu", p["telemetry_timeout"])
                valid = bool(p["output_enabled"] and transport_ok() and fcu and fcu.connected)
                if req.custom_mode == "OFFBOARD":
                    ext = box.get("extended", p["telemetry_timeout"])
                    valid = bool(
                        valid
                        and ext
                        and ext.landed_state == 1
                        and eligible()
                        and stream_start[0] is not None
                        and last_stream[0] is not None
                        and time.monotonic() - last_stream[0] < 0.2
                        and time.monotonic() - stream_start[0] >= p["prestream_seconds"]
                    )
                elif req.custom_mode == "AUTO.LAND":
                    valid = bool(valid and fcu.armed and fcu.mode == "OFFBOARD")
                else:
                    valid = False
            if not valid:
                res.mode_sent = False
                return res
            try:
                reply = call_service(set_mode_client, SetMode.Request(base_mode=0, custom_mode=req.custom_mode), timeout=2.0)
                res.mode_sent = bool(reply.mode_sent)
                return res
            except RuntimeError:
                res.mode_sent = False
                return res

        def arm(req, res):
            with box.lock:
                fcu = box.get("fcu", p["telemetry_timeout"])
                ext = box.get("extended", p["telemetry_timeout"])
                valid = bool(p["output_enabled"] and transport_ok() and fcu and fcu.connected)
                if req.value and valid and fcu.armed:
                    node.get_logger().info("Backend ARM: already armed; no MAVROS request")
                    res.success = True
                    res.result = 0
                    return res
                if req.value:
                    valid = bool(valid and eligible() and fcu.mode == "OFFBOARD" and ext and ext.landed_state == 1)
                else:
                    valid = bool(valid and ext and ext.landed_state == 1)
                if not valid:
                    status = box.get("system", p["status_timeout"])
                    node.get_logger().warn(
                        "Backend %s rejected locally: output=%s transport=%s connected=%s mode=%s landed=%s arm_ready=%s backend_output=%s reasons=%s" % (
                            "ARM" if req.value else "DISARM", p["output_enabled"], transport_ok(),
                            bool(fcu and fcu.connected), getattr(fcu, "mode", None),
                            getattr(ext, "landed_state", None), getattr(status, "arm_ready", None),
                            getattr(status, "backend_output_enabled", None), getattr(status, "reasons", None),
                        )
                    )
                    res.success = False
                    res.result = 1
                    return res
            try:
                node.get_logger().info("Backend %s: forwarding request to MAVROS" % ("ARM" if req.value else "DISARM"))
                reply = call_service(arming_client, CommandBool.Request(value=bool(req.value)), timeout=2.0)
                node.get_logger().info(
                    "Backend %s: MAVROS success=%s result=%s" % ("ARM" if req.value else "DISARM", reply.success, reply.result)
                )
                res.success = bool(reply.success)
                res.result = int(reply.result)
                return res
            except RuntimeError as exc:
                node.get_logger().error("Backend %s: MAVROS service exception: %s" % ("ARM" if req.value else "DISARM", exc))
                res.success = False
                res.result = 4
                return res

        node.create_service(SetMode, "/uav/backend/set_mode", mode, callback_group=cb_group)
        node.create_service(CommandBool, "/uav/backend/arming", arm, callback_group=cb_group)

        def tick():
            with box.lock:
                odom = box.get("odom", p["state_timeout"])
                health = box.get("health", p["state_timeout"])
                fcu = box.get("fcu", p["telemetry_timeout"])
                can_tx = bool(
                    p["output_enabled"]
                    and transport_ok()
                    and fcu
                    and fcu.connected
                    and health
                    and health.healthy
                    and (not health.simulated or p["simulation_transport"])
                )
                if can_tx and odom and stamp_to_sec(odom.header.stamp) != last_ev[0]:
                    try:
                        if odom.header.frame_id != "odom" or odom.child_frame_id != "base_link":
                            raise ValueError("wrong canonical frames")
                        rotation(xyzw(odom.pose.pose.orientation))
                        covariance(odom.pose.covariance)
                        covariance(odom.twist.covariance)
                        if not np.isfinite(xyz(odom.pose.pose.position) + xyz(odom.twist.twist.linear) + xyz(odom.twist.twist.angular)).all():
                            raise ValueError("nonfinite canonical odometry")
                        transforms_ok = tf_buffer.can_transform("odom_ned", "odom", Time()) and tf_buffer.can_transform("base_link_frd", "base_link", Time())
                        ev_ready = bool(transforms_ok and ev_pub.get_subscription_count() > 0)
                        if ev_ready != ev_link[0]:
                            yaw = math.atan2(rotation(xyzw(odom.pose.pose.orientation))[1, 0], rotation(xyzw(odom.pose.pose.orientation))[0, 0])
                            stamp_s = stamp_to_sec(odom.header.stamp)
                            node.get_logger().info(
                                "EV link edge: ready=%s can_tx=%s tf_ready=%s subscribers=%s stamp=%.9f age=%.6f yaw=%.6f z=%.6f pose_diag=%s twist_diag=%s" % (
                                    ev_ready, can_tx, transforms_ok, ev_pub.get_subscription_count(),
                                    stamp_s, now_sec(node) - stamp_s, yaw,
                                    odom.pose.pose.position.z, [odom.pose.covariance[i] for i in (0, 7, 14, 21, 28, 35)],
                                    [odom.twist.covariance[i] for i in (0, 7, 14, 21, 28, 35)],
                                )
                            )
                            ev_link[0] = ev_ready
                        if ev_ready:
                            ev_pub.publish(odom)
                            last_ev[0] = stamp_to_sec(odom.header.stamp)
                            last_tx[0] = time.monotonic()
                    except ValueError as exc:
                        throttle.warn("ev", 2.0, str(exc))
                sent_pub.publish(Bool(data=bool(can_tx and last_tx[0] is not None and time.monotonic() - last_tx[0] < p["state_timeout"])))

                command = box.get("command", p["command_timeout"])
                attitude = box.get("attitude", p["command_timeout"])
                stream = False
                kind = None
                if command and attitude:
                    throttle.warn("conflict", 2.0, "conflicting position/attitude commands; output stopped")
                stopping = bool(
                    p["output_enabled"]
                    and transport_ok()
                    and attitude
                    and attitude.thrust == 0
                    and fcu
                    and fcu.connected
                    and fcu.armed
                    and fcu.mode == "OFFBOARD"
                )
                if (eligible() or stopping) and fcu and fcu.connected and not (command and attitude):
                    try:
                        if attitude:
                            if attitude.header.frame_id != "px4_local" or attitude.type_mask != 7:
                                raise ValueError("invalid attitude command frame or mask")
                            attitude_target(xyzw(attitude.orientation), attitude.thrust, p["max_attitude_thrust"])
                            if not np.isfinite(xyz(attitude.body_rate)).all() or any(xyz(attitude.body_rate)):
                                raise ValueError("body rates must be zero and ignored")
                            scaling = read_remote_param(setpoint_raw_param_client, "thrust_scaling", "thrust_scaling")
                            if type(scaling) not in (int, float) or scaling != 1.0:
                                raise ValueError("attitude output requires MAVROS thrust_scaling=1.0")
                            if not fcu.armed and attitude.thrust != 0:
                                raise ValueError("positive attitude thrust before ARM")
                            if attitude.thrust > 0 and fcu.mode != "OFFBOARD":
                                raise ValueError("attitude command after mode takeover")
                            if attitude_pub.get_subscription_count() > 0:
                                output = copy.deepcopy(attitude)
                                output.header.stamp = now_msg(node)
                                output.header.frame_id = "map"
                                attitude_pub.publish(output)
                                stream = True
                                kind = "attitude"
                        elif command and command.header.frame_id == "px4_local":
                            rotation(xyzw(command.pose.orientation))
                            if not np.isfinite(xyz(command.pose.position)).all():
                                raise ValueError("nonfinite command")
                            output = copy.deepcopy(command)
                            output.header.frame_id = "map"
                            output.header.stamp = now_msg(node)
                            setpoint_pub.publish(output)
                            stream = True
                            kind = "position"
                    except ValueError as exc:
                        throttle.warn("cmd", 2.0, str(exc))
                now = time.monotonic()
                if stream:
                    if last_stream[0] is None or now - last_stream[0] > 0.2 or kind != stream_kind[0]:
                        stream_start[0] = now
                    last_stream[0] = now
                    stream_kind[0] = kind
                else:
                    stream_start[0] = None
                    last_stream[0] = None
                    stream_kind[0] = None

        wall_loop(node, p["rate_hz"], tick)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
