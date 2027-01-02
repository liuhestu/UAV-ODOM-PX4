#!/usr/bin/env python3
"""Minimal PX4 Offboard position-loop mission executor directly using MAVROS2."""
from dataclasses import dataclass
import importlib.util
import json
import math
import os
import signal
import threading
import time
import yaml
from uav_system.geometry import rotation, vector
from uav_system.odom_bridge import OdomGate
from uav_system.common import (
    EKF_TIMEOUT, FCU_TIMEOUT, GROUND_TIMEOUT, POSE_TIMEOUT, RC_TIMEOUT, InputClock, claim,
)

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseStamped
    from mavros_msgs.msg import EstimatorStatus, ExtendedState, RCIn, State
    from mavros_msgs.srv import CommandBool, SetMode
    from nav_msgs.msg import Odometry
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    QOS_BE = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    QOS_REL = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE)
except ImportError:  # Pure-Python unit tests without ROS 2 installed
    rclpy = None
    Node = object
    QOS_BE = None
    QOS_REL = None
ON_GROUND = 1
IN_AIR = 2
MAX_GROUND_DRIFT_M = 0.25
MAX_GROUND_YAW_RAD = math.radians(15)
PREFLIGHT_STANDBY_MODES = frozenset({"AUTO.LAND", "MANUAL", "STABILIZED", "ALTCTL", "POSCTL", "AUTO.LOITER"})


def rc_switches(channels):
    """Configured transmitter: SWB=CH5 (UP/low is Unassigned standby, MID/DOWN is Land), SWD=CH7 (high is Kill)."""
    def channel(index):
        if len(channels) > index and 800 <= channels[index] <= 2200:
            return channels[index]
        return None

    mode, kill = channel(4), channel(6)
    return mode is not None and mode >= 1250, kill is not None and kill >= 1500


def rc_arm_switch(channels):
    """Return UP (False), DOWN (True), or None for missing/unsafe RC input."""
    if len(channels) < 7 or not all(800 <= channels[i] <= 2200 for i in (2, 4, 5, 6)):
        return None
    if channels[2] > 1100 or channels[4] >= 1250 or channels[6] >= 1500:
        return None
    if channels[5] <= 1250:
        return False
    if channels[5] >= 1750:
        return True
    return None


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
        auto_arm=False,
        ready_stable_seconds=1.5,
        prestream_seconds=2.0,
        transition_timeout=8.0,
        landing_timeout=30.0,
        disarm_delay_seconds=1.5,
        retry_period=1.0,
        handover_timeout=3.0,
    ):
        self.task = task
        if _parse_optional_bool(auto_arm):
            raise ValueError("auto_arm=true is disabled. Use auto_arm=false and trigger SWA after WAIT_ARM.")
        self.ready_stable_seconds = float(ready_stable_seconds)
        self.prestream_seconds = float(prestream_seconds)
        self.transition_timeout = float(transition_timeout)
        self.landing_timeout = float(landing_timeout)
        self.handover_timeout = float(handover_timeout)
        self.disarm_delay_seconds = float(disarm_delay_seconds)
        self.retry_period = float(retry_period)

        self.state = "WAIT_FCU"
        self.detail = ""
        self.arm_result = None
        self._position_lost = False
        self._since = None
        self._ground_since = None
        self._hold_pose = None
        self._last_target = None
        self._last_req_at = -1e9
        self._ground_sample_at = None
        self._swa_up_seen = False
        self._preflight_mode = None

    def _abort(self, reason):
        self.state = "ABORTED"
        self.detail = reason
        return StepAction(state=self.state, detail=reason)

    def _due_retry(self, now):
        if (now - self._last_req_at) >= self.retry_period:
            self._last_req_at = now
            return True
        return False

    def _enter_land(self, now, reason="", hold_target=None):
        self.state = "WAIT_LAND"
        self.detail = reason
        self._since = self._last_req_at = now
        self._last_target = tuple(hold_target) if hold_target is not None else None
        return StepAction(self.state, target=hold_target, request_mode="AUTO.LAND", detail=reason)

    def _handover(self, now, armed, mode, pose):
        """Stop the trajectory immediately. Only FCU feedback confirms a change of mode."""
        pilot = self.state == "WAIT_TAKEOVER"
        if not armed:
            return self._abort("disarmed before handover confirmation")
        if mode != "OFFBOARD":
            if pilot:
                return self._abort(f"RC takeover: FCU left OFFBOARD ({mode})")
            if mode != "AUTO.LAND":
                return self._abort(f"unexpected mode during landing request: {mode}")
            self.state = "LANDING"
            self._since = now
            self._last_req_at = -1e9
            return StepAction(self.state, detail=self.detail)

        if now - self._since >= self.handover_timeout:
            requested = "RC takeover" if pilot else "AUTO.LAND"
            return self._abort(f"{requested} timeout: still OFFBOARD; stopping setpoints")

        # A lost estimate permanently releases the stream to PX4's loss handling.
        if pose is None and self._last_target is not None:
            self._last_target = None
            self.detail = "position invalid during handover; setpoints stopped"
        retry = not pilot and self._last_target is not None and self._due_retry(now)
        return StepAction(self.state, target=self._last_target,
                          request_mode="AUTO.LAND" if retry else None, detail=self.detail)

    def _landing(self, now, armed, mode, landed_state, landed_at, pilot):
        # Count distinct ground reports received after AUTO.LAND, not 20 Hz timer ticks.
        on_ground = (landed_state == ON_GROUND and self._since < landed_at <= now
                     and now - landed_at <= GROUND_TIMEOUT)
        new_report = self._ground_sample_at != landed_at
        if not on_ground:
            self._ground_since = self._ground_sample_at = None
        elif new_report:
            if self._ground_since is None or not 0 < landed_at - self._ground_sample_at <= GROUND_TIMEOUT:
                self._ground_since = landed_at
            self._ground_sample_at = landed_at
        touchdown = self._ground_since is not None and landed_at - self._ground_since >= self.disarm_delay_seconds

        if not armed:
            if self.detail:
                return self._abort(self.detail)
            if not touchdown:
                return self._abort("disarmed without confirmed touchdown")
            # PX4 may restore the pre-landing OFFBOARD mode when it disarms.
            if mode == "OFFBOARD" and not pilot:
                self.state = "WAIT_STANDBY"
                self._since = now
                return StepAction(self.state, request_mode="AUTO.LOITER")
            self.state = "DONE"
            return StepAction(self.state)
        if mode != "AUTO.LAND":
            return self._abort(f"mode left AUTO.LAND: {mode}")
        if now - self._since >= self.landing_timeout:
            return self._abort("landing/disarm timeout")
        if not pilot and new_report and touchdown and self._due_retry(now):
            return StepAction(self.state, request_arm=False, detail=self.detail)
        return StepAction(self.state, detail=self.detail)

    def _start(self, now, local_pose):
        target, phase, done = self.task.start(now, local_pose)
        self.state = "ACTIVE"
        if done:
            return self._enter_land(now, hold_target=local_pose)
        return StepAction(state=phase, target=target)

    def _ground_issue(self, pose, landed):
        if pose is None:
            return "EKF or local pose unavailable"
        if landed != ON_GROUND:
            return "ground state unconfirmed"
        if self._hold_pose is not None:
            distance = math.dist(pose[:3], self._hold_pose[:3])
            yaw = math.remainder(pose[3] - self._hold_pose[3], math.tau)
            if distance > MAX_GROUND_DRIFT_M or abs(yaw) > MAX_GROUND_YAW_RAD:
                return "ground pose changed during preflight"
        return ""

    def _preflight(self, now, connected, armed, mode, landed, pose, takeover, rc_arm):
        if armed:
            return self._abort("unexpected ARM before mission authorization")
        issue = self._ground_issue(pose, landed)
        if not connected:
            issue = "waiting for MAVROS FCU connection"
        elif takeover:
            issue = "waiting for SWB UP"
        elif mode not in PREFLIGHT_STANDBY_MODES or self._preflight_mode not in (None, mode):
            issue = f"waiting for stable ground mode (got {mode})"
        if issue:
            self._since = self._hold_pose = self._preflight_mode = None
            self._swa_up_seen = False
            self.state = "WAIT_FCU"
            return StepAction(self.state, detail=issue)

        # Stream only a validated ground pose while confirming stability.
        if self._since is None:
            self._since, self._hold_pose, self._preflight_mode = now, tuple(pose), mode
        elapsed = now - self._since
        if elapsed < self.ready_stable_seconds:
            return StepAction(self.state, target=pose, detail="confirming stable ground state")
        if elapsed < self.prestream_seconds:
            return StepAction("PRESTREAM", target=pose)
        if self.state != "WAIT_ARM":
            self.state = "WAIT_ARM"
            return StepAction(self.state, target=pose, detail="waiting for fresh SWA UP")
        if rc_arm is not True:
            self._swa_up_seen = rc_arm is False
            note = "SWA UP confirmed; waiting for DOWN" if self._swa_up_seen else "check RC and low throttle"
            return StepAction(self.state, target=pose, detail=note)
        if not self._swa_up_seen:
            return StepAction(self.state, target=pose, detail="return SWA to UP first")
        self.state, self._since = "WAIT_OFFBOARD", now
        return StepAction(self.state, target=pose, request_mode="OFFBOARD")

    def _arming(self, now, connected, armed, mode, landed, pose, rc_arm, takeover):
        # A sent command cannot be recalled. Invalidate once and watch for late ARM.
        expired = now - self._since >= self.transition_timeout
        self._position_lost |= pose is None
        if not self.detail:
            if not connected or mode != "OFFBOARD":
                self.detail = "OFFBOARD feedback lost during ARM"
            elif takeover or rc_arm is not True:
                self.detail = "ARM authorization no longer valid"
            elif self.arm_result is False:
                self.detail = "ARM service failed or rejected"
            elif expired:
                self.detail = "ARM confirmation timeout"
            else:
                self.detail = self._ground_issue(pose, landed)
        if connected and armed:
            if takeover or mode != "OFFBOARD":
                return self._abort(f"ARM cancelled; FCU mode={mode}, check arming state")
            if self.detail:
                return self._enter_land(now, self.detail, None if self._position_lost else pose)
            if self.arm_result is True:
                return self._start(now, pose)
        if expired:
            return self._abort(f"{self.detail}; verify FCU arming state")
        return StepAction(self.state, target=None if self.detail else pose, detail=self.detail)

    def tick(self, now, connected, armed, mode, landed_state, local_pose, estimator_valid=True,
             system_status=3, rc_takeover=False, kill=False, rc_arm=None, landed_at=None):
        if self.state in ("DONE", "ABORTED"):
            return StepAction(self.state, detail=self.detail)
        if kill:
            return self._abort("RC Kill observed")
        if not estimator_valid or (local_pose is not None and not all(math.isfinite(v) for v in local_pose)):
            local_pose = None

        if self.state in ("WAIT_FCU", "WAIT_ARM"):
            return self._preflight(now, connected, armed, mode, landed_state, local_pose, rc_takeover, rc_arm)
        if self.state == "ARMING":
            return self._arming(now, connected, armed, mode, landed_state, local_pose, rc_arm, rc_takeover)
        if not connected:
            return self._abort("FCU disconnected")
        if self.state == "WAIT_OFFBOARD":
            if armed or mode not in (self._preflight_mode, "OFFBOARD"):
                return self._abort(f"unexpected ARM or mode while waiting for OFFBOARD: {mode}")
            if rc_takeover or rc_arm is not True:
                return self._abort("authorization no longer valid before ARM")
            issue = self._ground_issue(local_pose, landed_state)
            if issue:
                return self._abort(issue)
            if now - self._since >= self.transition_timeout:
                return self._abort("OFFBOARD readiness timeout")
            if mode != "OFFBOARD" or system_status != 3:
                return StepAction(self.state, target=local_pose)
            self.state, self._since = "ARMING", now
            return StepAction(self.state, target=local_pose, request_arm=True)

        if self.state == "WAIT_STANDBY":
            if armed or landed_state != ON_GROUND:
                return self._abort("disarmed ground state lost during standby reset")
            if not rc_takeover and mode == "OFFBOARD" and now - self._since < self.handover_timeout:
                return StepAction(self.state)
            self.state = "DONE"
            if mode != "AUTO.LOITER":
                self.detail = f"landed and disarmed; standby reset unconfirmed (mode={mode})"
            return StepAction(self.state, detail=self.detail)
        if self.state == "LANDING":
            sample = now if landed_at is None else landed_at
            return self._landing(now, armed, mode, landed_state, sample, rc_takeover)

        if rc_takeover and self.state in ("ACTIVE", "WAIT_LAND"):
            if self.state == "ACTIVE":
                self._since, self._last_target = now, local_pose
            self.state = "WAIT_TAKEOVER"
            self.detail = "SWB requested; waiting for FCU to leave OFFBOARD"
        if self.state in ("WAIT_LAND", "WAIT_TAKEOVER"):
            return self._handover(now, armed, mode, local_pose)

        if self.state == "ACTIVE":
            if mode != "OFFBOARD":
                return self._abort(f"manual takeover or failsafe: mode={mode}")
            if not armed:
                return self._abort("FCU disarmed during mission")
            if local_pose is None:
                return self._enter_land(now, "local pose or estimator invalid; setpoints stopped")
            if getattr(self.task, "requires_airborne", False) and landed_state != IN_AIR:
                return self._enter_land(now, "airborne state unconfirmed", local_pose)
            try:
                target, phase, done = self.task.step(now, local_pose)
            except ValueError as exc:
                return self._enter_land(now, str(exc), local_pose)
            if done:
                return self._enter_land(now, hold_target=local_pose)
            return StepAction(state=phase, target=target)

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
        auto_arm = cfg.get("auto_arm", False) if auto_arm_override is None else auto_arm_override
        self.runner = MissionRunner(task, auto_arm=auto_arm)

        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._clock_guard = InputClock(self.get_clock())
        self._rc_after = self._feedback_after = 0
        self._fcu_state = None
        self._fcu_state_at = -1e9
        self._landed_state = 0
        self._landed_at = -1e9
        self._odom_gate = OdomGate(ev_rate_hz=0.0)
        self._odom_fault = False
        self._odom_fault_reason = ""
        self._last_odom_warn_at = -1e9
        self._local_pose = None
        self._local_at = -1e9
        self._estimator_valid = False
        self._estimator_at = -1e9
        self._kill_seen = False
        self._rc_takeover = self._swb_down = False
        self._rc_arm = None
        self._rc_at = -1e9
        self._authorization_interrupted = False
        self._last_log_state = None
        self.finished = False
        self.exit_code = 1  # Only DONE confirms mission success.

        self.create_subscription(RCIn, "/mavros/rc/in", self._on_rc, QOS_BE)
        self.create_subscription(State, "/mavros/state", self._on_state, QOS_BE)
        self.create_subscription(ExtendedState, "/mavros/extended_state", self._on_ext, QOS_BE)
        self.create_subscription(Odometry, "/mavros/local_position/odom", self._on_odom, QOS_BE)
        self.create_subscription(EstimatorStatus, "/mavros/estimator_status", self._on_est, QOS_BE, callback_group=self.cb_group)

        self.setpoint_pub = self.create_publisher(PoseStamped, "/mavros/setpoint_position/local", QOS_REL)
        self.state_pub = self.create_publisher(String, "/uav/mission_executor/state", QOS_REL)
        # A late recorder can identify this run even if it missed the first transition.
        self.record_pub = self.create_publisher(
            String, "/uav/mission_executor/record",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.record_info = {
            "id": time.time_ns(),
            "mission_source": os.path.splitext(os.path.basename(mission_script))[0],
            "mission_config": dict(cfg, auto_arm=auto_arm),
        }
        self.mode_client = self.create_client(SetMode, "/mavros/set_mode", callback_group=self.cb_group)
        self.arm_client = self.create_client(CommandBool, "/mavros/cmd/arming", callback_group=self.cb_group)

        self.get_logger().info(
            f"Mission Executor started: config={mission_config}, script={mission_script}, auto_arm={auto_arm}"
        )

    def _on_rc(self, msg):
        takeover, kill = rc_switches(msg.channels)
        arm_sw = rc_arm_switch(msg.channels)
        with self._lock:
            self._kill_seen |= kill
            at = self._clock_guard.sample("rc", msg, RC_TIMEOUT, self._rc_after)
            if at is None:
                self._rc_arm = None
                self._authorization_interrupted = True
                return
            self._swb_down = takeover
            self._rc_takeover |= takeover
            # Preserve short interruptions even between two ticks.
            if arm_sw is None or at - self._rc_at > RC_TIMEOUT:
                self._authorization_interrupted = True
            if self.runner.state in ("WAIT_OFFBOARD", "ARMING") and arm_sw is not True:
                self._authorization_interrupted = True
            self._rc_arm, self._rc_at = arm_sw, at

    def _invalidate_authorization(self):
        # A transient failure must survive recovery between two mission ticks.
        if self.runner.state in ("WAIT_ARM", "WAIT_OFFBOARD", "ARMING"):
            self._authorization_interrupted = True

    def _on_state(self, msg):
        with self._lock:
            at = self._clock_guard.sample("state", msg, FCU_TIMEOUT, self._feedback_after)
            if at is not None:
                self._fcu_state, self._fcu_state_at = msg, at
                if not msg.connected or (self.runner.state == "ARMING" and msg.mode != "OFFBOARD"):
                    self._invalidate_authorization()

    def _on_ext(self, msg):
        with self._lock:
            at = self._clock_guard.sample("ground", msg, GROUND_TIMEOUT)
            if at is not None:
                self._landed_state, self._landed_at = int(msg.landed_state), at
                if self._landed_state != ON_GROUND:
                    self._invalidate_authorization()

    def _on_est(self, msg):
        with self._lock:
            at = self._clock_guard.sample("est", msg, EKF_TIMEOUT)
            if at is None:
                return
            self._estimator_valid = bool(
                msg.attitude_status_flag
                and msg.pos_horiz_rel_status_flag
                and msg.velocity_horiz_status_flag
                and msg.velocity_vert_status_flag
            )
            self._estimator_at = at
            if not self._estimator_valid:
                self._invalidate_authorization()

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        now = time.monotonic()
        with self._lock:
            at = self._clock_guard.sample("odom", msg, POSE_TIMEOUT)
            if at is None:
                return
            try:
                position = vector((p.x, p.y, p.z))
                attitude = rotation((q.x, q.y, q.z, q.w))
                speed = math.hypot(v.x, v.y, v.z)
                if not math.isfinite(speed) or speed > self._odom_gate.max_speed:
                    raise ValueError("invalid local velocity")
                ok, reason = self._odom_gate.accept_pose(position, attitude, now)
                if not ok:
                    raise ValueError(reason)
            except ValueError as exc:
                self._local_pose = None
                self._odom_fault = True
                self._odom_fault_reason = str(exc)
                if hasattr(self, "get_logger") and (now - getattr(self, "_last_odom_warn_at", -1e9)) >= 1.0:
                    self._last_odom_warn_at = now
                    self.get_logger().warn(f"Rejected /mavros/local_position/odom: {exc}")
                return
            yaw = math.atan2(attitude[1, 0], attitude[0, 0])
            self._local_pose = (p.x, p.y, p.z, yaw)
            self._local_at = at

    def _request(self, client, req, label):
        def complete(ok, note):
            if isinstance(req, CommandBool.Request) and req.value:
                with self._lock:
                    self.runner.arm_result = ok
            message = f"MAVROS {label}: {note}"
            if ok:
                self.get_logger().info(message)
            else:
                self.get_logger().warn(message)

        def done(future):
            try:
                response = future.result()
                if isinstance(req, SetMode.Request):
                    complete(response.mode_sent, f"sent={response.mode_sent}, awaiting FCU mode")
                else:
                    complete(response.success, f"success={response.success} result={response.result}")
            except Exception as exc:
                complete(False, str(exc))

        try:
            if not client.service_is_ready():
                return complete(False, "service unavailable")
            client.call_async(req).add_done_callback(done)
        except Exception as exc:
            complete(False, str(exc))

    def _dispatch(self, action):
        # Dispatch under the same lock as tick so a switch callback cannot split the decision and request.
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

        if action.request_mode == "OFFBOARD" or action.request_arm is True:
            self._feedback_after = self.get_clock().now().nanoseconds
        if action.request_mode is not None:
            self._request(self.mode_client, SetMode.Request(custom_mode=action.request_mode), action.request_mode)
        if action.request_arm is not None:
            label = "ARM" if action.request_arm else "DISARM"
            self._request(self.arm_client, CommandBool.Request(value=action.request_arm), label)

    def tick(self):
        with self._lock:
            now = time.monotonic()
            fcu_fresh = self._fcu_state is not None and (now - self._fcu_state_at) <= FCU_TIMEOUT
            connected = bool(fcu_fresh and self._fcu_state.connected)
            armed = bool(fcu_fresh and self._fcu_state.armed)
            mode = str(self._fcu_state.mode) if fcu_fresh else ""
            sys_status = int(self._fcu_state.system_status) if fcu_fresh else 0
            landed = self._landed_state if now - self._landed_at <= GROUND_TIMEOUT else 0
            local_pose = self._local_pose if not self._odom_fault and now - self._local_at <= POSE_TIMEOUT else None
            self._odom_fault = False
            estimator_valid = bool(self._estimator_valid and (now - self._estimator_at) <= EKF_TIMEOUT)

            rc_arm = self._rc_arm
            if self._authorization_interrupted or now - self._rc_at > RC_TIMEOUT:
                rc_arm = None
            self._authorization_interrupted = False
            previous = self.runner.state
            action = self.runner.tick(now, connected, armed, mode, landed, local_pose, estimator_valid,
                                      sys_status, self._rc_takeover, self._kill_seen, rc_arm, self._landed_at)

            if action.state == "WAIT_ARM" and previous != "WAIT_ARM":
                self._rc_arm = None
                self._rc_after = self.get_clock().now().nanoseconds
            self._dispatch(action)
            kill, takeover = self._kill_seen, self._rc_takeover
            if action.state == "WAIT_FCU" and takeover:
                self._rc_takeover = self._swb_down

        state_text = f"{action.state}: {action.detail}" if action.detail else action.state
        if action.state == "ABORTED":
            arming = ("ARMED" if armed else "DISARMED") if connected else "UNKNOWN"
            state_text += f" | FCU={arming}, mode={mode or 'UNKNOWN'}"
        msg = String()
        msg.data = state_text
        self.state_pub.publish(msg)

        if state_text != self._last_log_state:
            self._last_log_state = state_text
            # rclpy Humble requires one fixed severity per logging call site.
            message = f"Mission Executor: {state_text}"
            if action.state == "ABORTED" and not action.detail.startswith("RC takeover:"):
                self.get_logger().error(message)
            elif action.state == "ABORTED" or (action.state == "DONE" and action.detail):
                self.get_logger().warn(message)
            else:
                self.get_logger().info(message)
            event = dict(self.record_info, stamp_ns=time.time_ns(), phase=action.state, detail=action.detail,
                         connected=connected, armed=armed, landed=landed, mode=mode,
                         kill=kill, takeover=takeover)
            try:
                self.record_pub.publish(String(data=json.dumps(event, default=str)))
            except Exception as exc:
                self.get_logger().warn(f"Flight log event skipped: {exc}")

        if action.state in ("DONE", "ABORTED"):
            self.finished = True
            self.exit_code = 0 if action.state == "DONE" else 1


def main(args=None):
    with claim("mission"):
        _run(args)


def _run(args):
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
        while rclpy.ok() and not stop.is_set() and not node.finished:
            node.tick()
            if node.finished:
                time.sleep(0.2)  # allow final /uav/mission_executor/state message to flush
                break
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
    if node.exit_code:
        raise SystemExit(node.exit_code)


if __name__ == "__main__":
    main()
