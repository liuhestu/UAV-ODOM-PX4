#!/usr/bin/env python3
"""Mission Executor entry point, ROS 2 communication and execution loop."""
import sys
import math
import struct
import threading
import time
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from mavros_msgs.msg import State, ExtendedState, Mavlink, AttitudeTarget
from mavros_msgs.srv import SetMode, CommandBool
from uav_system.msg import SystemStatus
from uav_core.geometry import rotation
from mission_executor.execution import ExecutionController, FcuGuard, AttitudeCommand
from uav_core.runtime import (
    Inbox,
    QOS_BEST_EFFORT_LATEST,
    QOS_MAVLINK_STREAM,
    QOS_RELIABLE_LATEST,
    assign,
    call_service,
    now_msg,
    wall_loop,
    xyz,
    xyzw,
)
from mission_executor.mission_loader import ExecutorLock, load_task


def run(node, cfg, task):
    cb_group = ReentrantCallbackGroup()
    mission = ExecutionController(cfg, task)
    box = Inbox(node)
    guard = FcuGuard(cfg.get("fcu_system_id", 1), cfg.get("fcu_component_id", 1))
    mavlink_source = str(cfg.get("mavlink_source_topic", "/uas1/mavlink_source"))

    for topic, cls, key, qos in [
        ("/uav/system/status", SystemStatus, "status", QOS_RELIABLE_LATEST),
        ("/mavros/state", State, "fcu", QOS_BEST_EFFORT_LATEST),
        ("/mavros/extended_state", ExtendedState, "extended", QOS_BEST_EFFORT_LATEST),
        ("/mavros/local_position/odom", Odometry, "local", QOS_BEST_EFFORT_LATEST),
    ]:
        box.subscribe(topic, cls, key, qos=qos)

    def on_fcu_state(msg):
        with box.lock:
            guard.observe_connection(bool(msg.connected))

    def on_mavlink(msg):
        if msg.framing_status != Mavlink.FRAMING_OK or msg.len < 4:
            return
        raw = struct.pack(f"<{len(msg.payload64)}Q", *msg.payload64)[:msg.len]
        boot_ms = struct.unpack("<I", raw[:4])[0]
        with box.lock:
            guard.observe_boot(msg.sysid, msg.compid, msg.msgid, boot_ms)

    node.create_subscription(State, "/mavros/state", on_fcu_state, QOS_BEST_EFFORT_LATEST, callback_group=cb_group)
    node.create_subscription(Mavlink, mavlink_source, on_mavlink, QOS_MAVLINK_STREAM, callback_group=cb_group)

    pub = node.create_publisher(PoseStamped, "/uav/command/trajectory", QOS_RELIABLE_LATEST)
    attitude_pub = node.create_publisher(AttitudeTarget, "/uav/command/attitude", QOS_RELIABLE_LATEST)
    state_pub = node.create_publisher(String, "/uav/mission_executor/state", QOS_RELIABLE_LATEST)

    set_mode_client = node.create_client(SetMode, "/uav/backend/set_mode", callback_group=cb_group)
    arming_client = node.create_client(CommandBool, "/uav/backend/arming", callback_group=cb_group)

    result_lock = threading.Lock()
    pending = dict(action=None, result=None, start=None)
    previous = [None]
    result_reported = [False]
    last_local = [None]
    jump_fault = [False]
    offboard_sent_at = [None]

    def request(action):
        with result_lock:
            if pending["action"] is not None:
                return
            pending.update(action=action, result=None, start=time.monotonic())

        def worker():
            ok = False
            try:
                with box.lock:
                    if guard.fault and action in ("OFFBOARD", "ARM"):
                        raise RuntimeError(guard.fault)
                    fcu = box.get("fcu", cfg["telemetry_timeout"])
                    if action == "ARM" and fcu and fcu.armed:
                        node.get_logger().info("Mission Executor: already armed before ARM call; skipping")
                        ok = True
                if not ok:
                    if action in ("OFFBOARD", "LAND"):
                        mode_name = "OFFBOARD" if action == "OFFBOARD" else "AUTO.LAND"
                        if action == "OFFBOARD":
                            offboard_sent_at[0] = time.monotonic()
                        reply = call_service(set_mode_client, SetMode.Request(base_mode=0, custom_mode=mode_name), timeout=cfg["transition_timeout"])
                        ok = bool(reply.mode_sent)
                    elif action in ("ARM", "DISARM"):
                        reply = call_service(arming_client, CommandBool.Request(value=(action == "ARM")), timeout=cfg["transition_timeout"])
                        ok = bool(reply.success)
            except RuntimeError as exc:
                node.get_logger().warn(f"Mission Executor service {action} failed: {exc}")
                ok = False
            with result_lock:
                if pending["action"] == action:
                    pending["result"] = (action, ok)

        threading.Thread(target=worker, daemon=True).start()

    def tick():
        with box.lock:
            status = box.get("status", cfg["status_timeout"])
            fcu = box.get("fcu", cfg["telemetry_timeout"])
            ext = box.get("extended", cfg["telemetry_timeout"])
            odom = box.get("local", cfg["state_timeout"])
            ready = bool(status and status.ready and (not cfg["auto_arm"] or status.arm_ready))
            if guard.fault and mission.state not in mission.TERMINAL and mission.state != "WAIT_SYSTEM":
                mission.enter("ABORTED", time.monotonic(), guard.fault)
            local = None
            if odom:
                try:
                    R = rotation(xyzw(odom.pose.pose.orientation))
                    pos = xyz(odom.pose.pose.position)
                    if not np.isfinite(pos).all():
                        raise ValueError("invalid local position")
                    if (
                        (mission.is_active or mission.state in ("PRESTREAM", "WAIT_OFFBOARD", "WAIT_ARM"))
                        and not jump_fault[0]
                        and last_local[0]
                        and np.linalg.norm(np.asarray(pos) - last_local[0]) > cfg["max_local_position_step"]
                    ):
                        jump_fault[0] = True
                        with result_lock:
                            busy = pending["action"] is not None
                        can_stop = mission.is_active and fcu and fcu.armed and fcu.mode == "OFFBOARD" and not busy
                        if can_stop and mission.command_kind == "attitude":
                            mission.stop_attitude(time.monotonic(), "PX4 local position jump", abort=True)
                        else:
                            mission.enter("ABORT_LAND_MODE" if can_stop else "ABORTED", time.monotonic(), "PX4 local position jump")
                        if mission.state == "ABORT_LAND_MODE":
                            request("LAND")
                    last_local[0] = pos
                    local = tuple(pos) + (math.atan2(R[1, 0], R[0, 0]),)
                except ValueError:
                    ready = False
            with result_lock:
                result = pending["result"]
                busy = pending["action"] is not None and result is None
                if result:
                    pending.update(action=None, result=None, start=None)
                elif pending["action"] and time.monotonic() - pending["start"] > cfg["transition_timeout"]:
                    mission.enter("ABORTED", time.monotonic(), "flight service timeout; inspect actual FCU state")
            cmd, action = mission.step(
                time.monotonic(),
                ready,
                status.source_session_id if status else "",
                (fcu.connected, fcu.armed, fcu.mode) if fcu else None,
                local,
                ext.landed_state if ext else 0,
                result,
                busy,
                bool(fcu and offboard_sent_at[0] is not None and box.data["fcu"][1] > offboard_sent_at[0]),
            )
        if action:
            request(action)
        if cmd is not None:
            if isinstance(cmd, AttitudeCommand):
                msg = AttitudeTarget()
                msg.header.stamp = now_msg(node)
                msg.header.frame_id = "px4_local"
                msg.type_mask = 7
                assign(msg.orientation, cmd.orientation)
                assign(msg.body_rate, (0.0, 0.0, 0.0))
                msg.thrust = float(cmd.thrust)
                attitude_pub.publish(msg)
            else:
                msg = PoseStamped()
                msg.header.stamp = now_msg(node)
                msg.header.frame_id = "px4_local"
                assign(msg.pose.position, cmd[:3])
                assign(msg.pose.orientation, [0.0, 0.0, math.sin(cmd[3] / 2.0), math.cos(cmd[3] / 2.0)])
                pub.publish(msg)
        text = mission.state + (": " + mission.reason if mission.reason else "")
        if status and not ready and status.reasons and mission.state == "WAIT_SYSTEM":
            text += "; checks: " + "; ".join(status.reasons)
        state_pub.publish(String(data=text))
        if text != previous[0]:
            log_text = text.replace("; checks: ", "\n  Checks:\n    - ").replace("; ", "\n    - ")
            node.get_logger().info("Mission Executor: " + log_text)
            previous[0] = text
        if mission.state in mission.TERMINAL and not result_reported[0]:
            node.get_logger().info("MISSION SUCCESSFUL" if mission.state == "DONE" else "MISSION FAILED")
            result_reported[0] = True

    wall_loop(node, cfg["rate_hz"], tick)


def main(args=None):
    lock = ExecutorLock()
    node = None
    try:
        rclpy.init(args=args)
        node = Node("mission_executor")
        loaded = load_task(
            get_package_share_directory("uav_system"),
            source=str(node.declare_parameter("mission_source", "propellerless_motor_check").value),
            config=str(node.declare_parameter("mission_config", "").value),
            executor_config=str(node.declare_parameter("executor_config", "").value),
            auto_arm=str(node.declare_parameter("auto_arm_override", "").value),
            arm_method=str(node.declare_parameter("arm_method_override", "").value),
            warn=node.get_logger().warn,
        )
        cfg = dict(loaded.executor_config)
        cfg["mavlink_source_topic"] = str(node.declare_parameter("mavlink_source_topic", "/uas1/mavlink_source").value)
        node.get_logger().info(
            "Mission Executor:\n  source=%s\n  mission_config=%s\n  executor_config=%s\n  auto_arm=%s" % (
                loaded.source_path, loaded.mission_config_path, loaded.executor_config_path, cfg["auto_arm"]
            )
        )
        run(node, cfg, loaded.task)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print("Mission Executor startup failed: " + str(exc), file=sys.stderr)
        sys.exit(1)
