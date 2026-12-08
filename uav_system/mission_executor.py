#!/usr/bin/env python3
"""Minimal PX4 Offboard position-loop mission executor directly using MAVROS2."""
from dataclasses import dataclass
import importlib.util
import math
import os
import signal
import threading
import time
import yaml
from uav_system.geometry import yaw_from_quaternion

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, State
    from mavros_msgs.srv import CommandBool, SetMode
    from nav_msgs.msg import Odometry
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    QOS_BE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    QOS_REL = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
except ImportError:  # Pure-Python unit tests without ROS 2 installed
    rclpy = None
    Node = object
    QOS_BE = None
    QOS_REL = None
ON_GROUND = 1


@dataclass
class StepAction:
    state: str
    target: tuple = None  # (x, y, z, yaw) in PX4 local ENU
    request_mode: str = None
    request_arm: bool = None
    detail: str = ""


class MissionRunner:
    """Pure state machine for PX4 Offboard position missions (no auto-rearm on fault)."""

    def __init__(
        self,
        task,
        auto_arm=True,
        ready_stable_seconds=1.5,
        prestream_seconds=2.0,
        transition_timeout=8.0,
        landing_timeout=60.0,
        disarm_delay_seconds=1.5,
        retry_period=1.0,
    ):
        self.task = task
        self.auto_arm = bool(auto_arm)
        self.ready_stable_seconds = float(ready_stable_seconds)
        self.prestream_seconds = float(prestream_seconds)
        self.transition_timeout = float(transition_timeout)
        self.landing_timeout = float(landing_timeout)
        self.disarm_delay_seconds = float(disarm_delay_seconds)
        self.retry_period = float(retry_period)

        self.state = "WAIT_FCU"
        self.detail = ""
        self.phase = "WAIT_FCU"
        self._since = None
        self._ready_since = None
        self._ground_since = None
        self._hold_pose = None
        self._last_target = None
        self._last_req_at = -1e9
        self._land_confirmed = False

    def _abort(self, reason):
        self.state = "ABORTED"
        self.phase = "ABORTED"
        self.detail = reason
        return StepAction(state=self.state, detail=reason)

    def _due_retry(self, now):
        if (now - self._last_req_at) >= self.retry_period:
            self._last_req_at = now
            return True
        return False

    def _enter_land(self, now, reason="", hold_target=None):
        self.state = "WAIT_LAND"
        self.phase = "WAIT_LAND"
        self.detail = reason
        self._since = now
        self._ground_since = None
        self._land_confirmed = False
        self._last_req_at = now
        if hold_target is not None:
            self._last_target = tuple(hold_target)
        return StepAction(
            state=self.state,
            target=self._last_target,
            request_mode="AUTO.LAND",
            detail=reason,
        )

    def tick(self, now, connected, armed, mode, landed_state, local_pose, estimator_valid=True, system_status=3):
        if self.state in ("DONE", "ABORTED"):
            return StepAction(state=self.state, detail=self.detail)

        if self.state == "WAIT_FCU":
            if not connected:
                self._ready_since = None
                return StepAction(state=self.state, detail="waiting for MAVROS FCU connection")
            if not estimator_valid:
                self._ready_since = None
                return StepAction(state=self.state, detail="waiting for PX4 EKF2 local position valid")
            if local_pose is None:
                self._ready_since = None
                return StepAction(state=self.state, detail="waiting for fresh /mavros/local_position/odom")
            if landed_state != ON_GROUND:
                self._ready_since = None
                return StepAction(state=self.state, detail="waiting for ON_GROUND confirmation")
            if armed:
                self._ready_since = None
                return StepAction(state=self.state, detail="FCU already armed; waiting for disarmed start")
            if self._ready_since is None:
                self._ready_since = now
            if (now - self._ready_since) < self.ready_stable_seconds:
                return StepAction(state=self.state, detail="confirming stable ground state")
            self._hold_pose = tuple(local_pose)
            self._last_target = self._hold_pose
            self._since = now
            self.state = "PRESTREAM"
            self.phase = "PRESTREAM"
            return StepAction(state=self.state, target=self._hold_pose)

        if not connected:
            return self._abort("FCU disconnected")

        if self.state == "PRESTREAM":
            if armed:
                return self._abort("FCU armed unexpectedly during prestream")
            if local_pose is None:
                return self._abort("local_position/odom lost during prestream")
            if (now - self._since) >= self.prestream_seconds:
                self.state = "WAIT_OFFBOARD"
                self.phase = "WAIT_OFFBOARD"
                self._since = now
                self._last_req_at = now
                return StepAction(state=self.state, target=self._hold_pose, request_mode="OFFBOARD")
            return StepAction(state=self.state, target=self._hold_pose)

        if self.state == "WAIT_OFFBOARD":
            if armed:
                return self._abort("FCU armed unexpectedly before OFFBOARD confirmation")
            if mode == "OFFBOARD":
                self.state = "WAIT_ARM"
                self.phase = "WAIT_ARM"
                self._since = now
                self._last_req_at = -1e9
                return StepAction(state=self.state, target=self._hold_pose)
            if (now - self._since) > self.transition_timeout:
                return self._abort("OFFBOARD mode confirmation timeout (check PX4 preflight / EV fusion)")
            req_mode = "OFFBOARD" if self._due_retry(now) else None
            return StepAction(state=self.state, target=self._hold_pose, request_mode=req_mode)

        if self.state == "WAIT_ARM":
            if mode != "OFFBOARD":
                return self._abort(f"mode left OFFBOARD ({mode}) while waiting for ARM")
            if armed:
                if local_pose is None:
                    return self._enter_land(now, "local pose unavailable at mission start", self._hold_pose)
                target, self.phase, done = self.task.start(now, local_pose)
                self._last_target = tuple(target)
                self.state = "ACTIVE"
                if done:
                    return self._enter_land(now, hold_target=self._last_target)
                return StepAction(state=self.phase, target=target)
            if self.auto_arm and system_status == 3 and self._due_retry(now):
                return StepAction(state=self.state, target=self._hold_pose, request_arm=True)
            if self.auto_arm and (now - self._since) > self.transition_timeout:
                return self._abort("ARM confirmation timeout (check PX4 preflight checks)")
            return StepAction(state=self.state, target=self._hold_pose)

        if self.state == "ACTIVE":
            if mode != "OFFBOARD":
                return self._abort(f"manual takeover or failsafe: mode={mode}")
            if not armed:
                return self._abort("FCU disarmed during mission")
            if local_pose is None:
                return self._enter_land(now, "local_position/odom stale during mission", self._last_target)
            try:
                target, self.phase, done = self.task.step(now, local_pose)
            except ValueError as exc:
                return self._enter_land(now, str(exc), local_pose)
            self._last_target = tuple(target)
            if done:
                return self._enter_land(now, hold_target=self._last_target)
            return StepAction(state=self.phase, target=target)

        if self.state == "WAIT_LAND":
            if not armed:
                self.state = "DONE"
                self.phase = "DONE"
                return StepAction(state="DONE", detail=self.detail)
            if (now - self._since) > self.landing_timeout:
                return self._abort("landing/disarm timeout")
            if mode == "AUTO.LAND":
                if not self._land_confirmed:
                    self._land_confirmed = True
                    self._last_req_at = -1e9
                if landed_state == ON_GROUND:
                    if self._ground_since is None:
                        self._ground_since = now
                    elif (now - self._ground_since) >= self.disarm_delay_seconds and self._due_retry(now):
                        return StepAction(state=self.state, request_arm=False, detail=self.detail)
                else:
                    self._ground_since = None
                return StepAction(state=self.state, detail=self.detail)

            # Pilot switched out of AUTO.LAND (or left OFFBOARD before AUTO.LAND engaged).
            if self._land_confirmed or mode != "OFFBOARD":
                return self._abort(f"manual takeover during landing: mode={mode}")

            # Still in OFFBOARD waiting for AUTO.LAND acknowledgement: keep setpoint alive and retry.
            hold = tuple(local_pose) if local_pose is not None else self._last_target
            req_mode = "AUTO.LAND" if self._due_retry(now) else None
            return StepAction(state=self.state, target=hold, request_mode=req_mode, detail=self.detail)

        return self._abort(f"unknown state: {self.state}")


def load_mission_from_yaml(yaml_path, base_dir=None):
    """Load mission YAML and dynamically instantiate create_task(cfg) from its `mission` path."""
    yaml_path = os.path.abspath(str(yaml_path))
    with open(yaml_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    rel = str(cfg.get("mission", "")).strip()
    if not rel:
        raise ValueError(f"Mission YAML missing required `mission` script path: {yaml_path}")

    candidates = [rel] if os.path.isabs(rel) else []
    if not os.path.isabs(rel):
        if base_dir:
            candidates.append(os.path.join(str(base_dir), rel))
        pkg_root = os.path.dirname(os.path.dirname(os.path.dirname(yaml_path)))
        candidates.append(os.path.join(pkg_root, rel))
        candidates.append(os.path.join(os.path.dirname(yaml_path), rel))

    script_path = next((os.path.abspath(c) for c in candidates if os.path.isfile(c)), None)
    if script_path is None:
        raise FileNotFoundError(f"Mission script `{rel}` not found (searched: {candidates})")

    spec = importlib.util.spec_from_file_location("uav_mission_module", script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    if not hasattr(mod, "create_task"):
        raise ValueError(f"Mission script missing create_task(config): {script_path}")
    return mod.create_task(cfg), cfg, script_path


def _parse_optional_bool(text):
    s = str(text).strip().lower()
    if not s:
        return None
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    raise ValueError(f"invalid boolean value: {text}")


class MissionExecutorNode(Node):
    def __init__(self):
        super().__init__("mission_executor")
        mission_source = str(self.declare_parameter("mission_source", "propellerless_motor_check").value)
        mission_config = str(self.declare_parameter("mission_config", "").value)
        auto_arm_override = _parse_optional_bool(self.declare_parameter("auto_arm", "").value)

        share = get_package_share_directory("uav_system")
        if not mission_config:
            mission_config = os.path.join(share, "config", "mission", f"{mission_source}.yaml")
        task, cfg, mission_script = load_mission_from_yaml(mission_config, base_dir=share)
        auto_arm = bool(cfg.get("auto_arm", True)) if auto_arm_override is None else auto_arm_override
        self.runner = MissionRunner(task, auto_arm=auto_arm)

        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._fcu_state = None
        self._fcu_state_at = -1e9
        self._landed_state = 0
        self._landed_at = -1e9
        self._local_pose = None
        self._local_at = -1e9
        self._estimator_valid = False
        self._estimator_at = -1e9
        self._last_log_state = None
        self._terminal_logged = False

        self.create_subscription(State, "/mavros/state", self._on_state, QOS_BE, callback_group=self.cb_group)
        self.create_subscription(ExtendedState, "/mavros/extended_state", self._on_ext, QOS_BE, callback_group=self.cb_group)
        self.create_subscription(Odometry, "/mavros/local_position/odom", self._on_odom, QOS_BE, callback_group=self.cb_group)
        self.create_subscription(EstimatorStatus, "/mavros/estimator_status", self._on_est, QOS_BE, callback_group=self.cb_group)

        self.setpoint_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", QOS_REL)
        self.state_pub = self.create_publisher(String, "/uav/mission_executor/state", QOS_REL)
        self.mode_client = self.create_client(SetMode, "/mavros/set_mode", callback_group=self.cb_group)
        self.arm_client = self.create_client(CommandBool, "/mavros/cmd/arming", callback_group=self.cb_group)

        self.get_logger().info(
            f"Mission Executor started: config={mission_config}, script={mission_script}, auto_arm={auto_arm}"
        )

    def _on_state(self, msg):
        with self._lock:
            self._fcu_state = msg
            self._fcu_state_at = time.monotonic()

    def _on_ext(self, msg):
        with self._lock:
            self._landed_state = int(msg.landed_state)
            self._landed_at = time.monotonic()

    def _on_est(self, msg):
        with self._lock:
            self._estimator_valid = bool(
                msg.attitude_status_flag
                and msg.pos_horiz_rel_status_flag
                and msg.velocity_horiz_status_flag
            )
            self._estimator_at = time.monotonic()

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in vals):
            return
        try:
            yaw = yaw_from_quaternion((q.x, q.y, q.z, q.w))
        except ValueError:
            return
        with self._lock:
            self._local_pose = (float(p.x), float(p.y), float(p.z), yaw)
            self._local_at = time.monotonic()

    def _call_mode_async(self, custom_mode):
        if not self.mode_client.service_is_ready():
            self.get_logger().warn(f"/mavros/set_mode not ready for {custom_mode}")
            return
        req = SetMode.Request()
        req.custom_mode = custom_mode
        fut = self.mode_client.call_async(req)

        def _done(f):
            try:
                res = f.result()
                self.get_logger().info(f"MAVROS SetMode({custom_mode}) -> mode_sent={res.mode_sent}")
            except Exception as exc:
                self.get_logger().warn(f"MAVROS SetMode({custom_mode}) failed: {exc}")

        fut.add_done_callback(_done)

    def _call_arm_async(self, value):
        label = "ARM" if value else "DISARM"
        if not self.arm_client.service_is_ready():
            self.get_logger().warn(f"/mavros/cmd/arming not ready for {label}")
            return
        req = CommandBool.Request()
        req.value = bool(value)
        fut = self.arm_client.call_async(req)

        def _done(f):
            try:
                res = f.result()
                self.get_logger().info(f"MAVROS {label} -> success={res.success} result={res.result}")
            except Exception as exc:
                self.get_logger().warn(f"MAVROS {label} failed: {exc}")

        fut.add_done_callback(_done)

    def tick(self):
        now = time.monotonic()
        with self._lock:
            fcu_fresh = self._fcu_state is not None and (now - self._fcu_state_at) <= 4.0
            connected = bool(fcu_fresh and self._fcu_state.connected)
            armed = bool(fcu_fresh and self._fcu_state.armed)
            mode = str(self._fcu_state.mode) if fcu_fresh else ""
            sys_status = int(self._fcu_state.system_status) if fcu_fresh else 0
            landed = self._landed_state if (now - self._landed_at) <= 2.0 else 0
            local_pose = self._local_pose if (now - self._local_at) <= 0.5 else None
            estimator_valid = bool(self._estimator_valid and (now - self._estimator_at) <= 2.0)

        action = self.runner.tick(now, connected, armed, mode, landed, local_pose, estimator_valid, sys_status)

        if action.target is not None:
            x, y, z, yaw = action.target
            sp = PoseStamped()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.header.frame_id = "odom"
            sp.pose.position.x = float(x)
            sp.pose.position.y = float(y)
            sp.pose.position.z = float(z)
            sp.pose.orientation.x = 0.0
            sp.pose.orientation.y = 0.0
            sp.pose.orientation.z = math.sin(yaw * 0.5)
            sp.pose.orientation.w = math.cos(yaw * 0.5)
            self.setpoint_pub.publish(sp)

        if action.request_mode is not None:
            self._call_mode_async(action.request_mode)
        if action.request_arm is not None:
            self._call_arm_async(action.request_arm)

        state_text = f"{action.state}: {action.detail}" if action.detail else action.state
        msg = String()
        msg.data = state_text
        self.state_pub.publish(msg)

        if state_text != self._last_log_state:
            self._last_log_state = state_text
            self.get_logger().info(f"Mission Executor: {state_text}")

        if action.state in ("DONE", "ABORTED") and not self._terminal_logged:
            self._terminal_logged = True
            if action.state == "DONE":
                self.get_logger().info("MISSION SUCCESSFUL")
            else:
                self.get_logger().error(f"MISSION FAILED: {action.detail}")


def main(args=None):
    rclpy.init(args=args)
    node = MissionExecutorNode()
    stop = threading.Event()

    def _on_sigterm(_signum, _frame):
        stop.set()
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _on_sigterm)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok() and not stop.is_set():
            node.tick()
            time.sleep(0.05)  # 20 Hz setpoint & state-machine loop
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop.set()
        try:
            executor.remove_node(node)
            executor.shutdown()
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
