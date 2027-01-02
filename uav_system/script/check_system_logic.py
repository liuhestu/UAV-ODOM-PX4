"""Unified unit tests for uav_system: geometry, mission runner, configs, and layout."""
import ast
import math
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
from pathlib import Path
import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
WORKSPACE = PKG.parent
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))

from uav_system.geometry import OdometryAdapter, covariance, quaternion, rotation, yaw_from_quaternion
from uav_system.mission_executor import (
    MissionExecutorNode, MissionRunner, ON_GROUND, load_mission_from_yaml, rc_arm_switch, rc_switches,
)
from uav_system.odom_bridge import OdomGate
from uav_system.common import InputClock, claim, claim_serial


def _sample_adapter_cfg():
    return {
        "input": {
            "linear_velocity_frame": "body",
            "angular_velocity_frame": "body",
            "orientation_covariance_frame": "body",
        },
        "extrinsic": {
            "translation_xyz": [0.1, -0.2, 0.3],
            "rotation_xyzw": [0.5, -0.5, 0.5, 0.5],
        },
        "world_alignment": {
            "translation_xyz": [1.0, 2.0, -0.5],
            "rotation_xyzw": [0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)],
        },
        "bridge": {
            "pose_variance_floor": [1e-4, 1e-4, 1e-4, 4e-4, 4e-4, 4e-4],
            "twist_variance_floor": [1e-3] * 6,
        },
    }


class GeometryTests(unittest.TestCase):
    def test_quaternion_roundtrip_near_pi(self):
        for axis in ([1, 0, 0], [0, 1, 0], [0, 0, 1]):
            a = np.asarray(axis, dtype=float)
            q = np.array([a[0] * math.sin(math.pi / 2), a[1] * math.sin(math.pi / 2), a[2] * math.sin(math.pi / 2), 0.0])
            R = rotation(q)
            np.testing.assert_allclose(rotation(quaternion(R)), R, atol=1e-10)

    def test_extrinsic_lever_arm_and_covariance_psd(self):
        cfg = _sample_adapter_cfg()
        adapter = OdometryAdapter(cfg)
        pc = np.diag([1e-3, 2e-3, 3e-3, 1e-4, 1e-4, 1e-4])
        tc = np.diag([1e-5] * 6)
        p, q, v, w, pc_out, tc_out = adapter.adapt(
            [0.5, -0.5, 1.0], [0.0, 0.0, 0.0, 1.0],
            [0.2, 0.0, 0.0], [0.0, 0.0, 1.0], pc, tc,
        )
        self.assertTrue(np.isfinite(p).all())
        self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=9)
        self.assertGreaterEqual(float(np.linalg.eigvalsh(pc_out).min()), 0.0)
        self.assertGreaterEqual(float(np.linalg.eigvalsh(tc_out).min()), 0.0)
        self.assertTrue((np.diag(tc_out) >= 1e-3 - 1e-12).all())
        R_bs = rotation(cfg["extrinsic"]["rotation_xyzw"]).T
        np.testing.assert_allclose(v, R_bs @ np.array([0.4, 0.1, 0.0]), atol=1e-10)
        np.testing.assert_allclose(w, R_bs @ np.array([0.0, 0.0, 1.0]), atol=1e-10)

    def test_rejects_bad_inputs(self):
        with self.assertRaises(ValueError):
            rotation([0, 0, 0, 0])
        with self.assertRaises(ValueError):
            covariance(np.diag([-1.0, 1, 1, 1, 1, 1]))
        bad_asym = np.eye(6)
        bad_asym[0, 1] = 0.1
        with self.assertRaises(ValueError):
            covariance(bad_asym)

    def test_yaw_extraction(self):
        yaw = 0.75
        self.assertAlmostEqual(yaw_from_quaternion([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]), yaw, places=9)


class MissionExecutorTests(unittest.TestCase):
    def _advance_to_active(self, runner, origin=(0.0, 0.0, 0.0, 0.2)):
        for t, state in ((0, "WAIT_FCU"), (1.6, "PRESTREAM"), (3.7, "WAIT_ARM")):
            action = runner.tick(t, True, False, "STABILIZED", ON_GROUND, origin)
            self.assertEqual(action.state, state)
            self.assertIsNone(action.request_arm)
        runner.tick(3.8, True, False, "STABILIZED", ON_GROUND, origin, rc_arm=False)
        switch = runner.tick(3.9, True, False, "STABILIZED", ON_GROUND, origin, rc_arm=True)
        self.assertEqual(switch.request_mode, "OFFBOARD")
        self.assertIsNone(switch.request_arm)
        request = runner.tick(4.1, True, False, "OFFBOARD", ON_GROUND, origin, rc_arm=True)
        self.assertTrue(request.request_arm)
        runner.arm_result = True
        return runner.tick(4.5, True, True, "OFFBOARD", ON_GROUND, origin, rc_arm=True)

    def test_propellerless_motor_check_full_lifecycle(self):
        task, cfg, script = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
        self.assertTrue(script.endswith("mission/propellerless_motor_check.py"))
        dur = float(cfg["duration_seconds"])
        runner = MissionRunner(task)
        self.assertEqual(self._advance_to_active(runner).state, "LINK_TEST")
        self.assertEqual(runner.tick(4.5 + dur - 0.5, True, True, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2)).state, "LINK_TEST")
        act = runner.tick(4.5 + dur + 0.1, True, True, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2))
        self.assertEqual(act.state, "WAIT_LAND")
        self.assertEqual(act.request_mode, "AUTO.LAND")
        pose = (0.0, 0.0, 0.0, 0.2)
        runner.tick(4.5 + dur + 0.3, True, True, "AUTO.LAND", ON_GROUND, pose)
        for offset in (0.5, 1.0, 1.5, 2.1):
            runner.tick(4.5 + dur + offset, True, True, "AUTO.LAND", ON_GROUND, pose)
        reset_at = 4.5 + dur + 2.4
        reset = runner.tick(reset_at, True, False, "OFFBOARD", ON_GROUND, pose)
        self.assertEqual(reset.state, "WAIT_STANDBY")
        self.assertEqual(reset.request_mode, "AUTO.LOITER")
        self.assertIsNone(reset.target)
        self.assertIsNone(reset.request_arm)
        done = runner.tick(reset_at + 1, True, False, "AUTO.LOITER", ON_GROUND, pose)
        self.assertEqual(done.state, "DONE")
        self.assertIsNone(done.request_mode)

    def test_next_hover_requires_new_swa_edge_after_successful_landing(self):
        runner, start, pose = self._landing_runner()
        for dt in (0.2, 0.5, 1.0, 1.5, 2.1):
            action = runner.tick(start + dt, True, True, "AUTO.LAND", ON_GROUND, pose)
            self.assertIsNone(action.request_mode)
        reset = runner.tick(start + 2.2, True, False, "OFFBOARD", ON_GROUND, pose)
        self.assertEqual(reset.request_mode, "AUTO.LOITER")
        mode = reset.request_mode
        self.assertEqual(runner.tick(start + 3, True, False, mode, ON_GROUND, pose).state, "DONE")

        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        next_run = MissionRunner(task)
        for t in (0, 1.6, 3.7, 4.0):
            action = next_run.tick(t, True, False, mode, ON_GROUND, pose, rc_arm=True)
            self.assertIsNone(action.request_mode)
            self.assertIsNone(action.request_arm)
        self.assertEqual(action.state, "WAIT_ARM")
        next_run.tick(4.1, True, False, mode, ON_GROUND, pose, rc_arm=False)
        switch = next_run.tick(4.2, True, False, mode, ON_GROUND, pose, rc_arm=True)
        self.assertEqual(switch.request_mode, "OFFBOARD")
        self.assertIsNone(switch.request_arm)
        arm = next_run.tick(4.3, True, False, "OFFBOARD", ON_GROUND, pose, rc_arm=True)
        self.assertIs(arm.request_arm, True)

    def test_standby_reset_requires_feedback_and_respects_interlocks(self):
        for change in (dict(armed=True), dict(landed_state=0), dict(rc_takeover=True),
                       dict(kill=True), dict(connected=False), dict(mode="AUTO.RTL"), {}):
            with self.subTest(change=change):
                runner, start, pose = self._landing_runner()
                for dt in (0.2, 0.5, 1.0, 1.5, 2.1):
                    runner.tick(start + dt, True, True, "AUTO.LAND", ON_GROUND, pose)
                reset_at = start + 2.2
                reset = runner.tick(reset_at, True, False, "OFFBOARD", ON_GROUND, pose)
                self.assertEqual(reset.state, "WAIT_STANDBY")
                inputs = dict(connected=True, armed=False, mode="OFFBOARD",
                              landed_state=ON_GROUND, local_pose=pose)
                inputs.update(change)
                delay = 0.1 if change else runner.handover_timeout + 0.1
                result = runner.tick(reset_at + delay, **inputs)
                warning = not change or "mode" in change or "rc_takeover" in change
                self.assertEqual(result.state, "DONE" if warning else "ABORTED")
                if warning:
                    self.assertIn("standby reset unconfirmed", result.detail)
                self.assertIsNone(result.request_mode)
                self.assertIsNone(result.request_arm)
                self.assertIsNone(result.target)


    def test_takeoff_hover_land_lifecycle(self):
        task, cfg, script = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        self.assertTrue(script.endswith("mission/takeoff_hover_land.py"))
        runner = MissionRunner(task)
        self.assertEqual(self._advance_to_active(runner, origin=(1.0, 2.0, 0.1, 0.0)).state, "TAKEOFF")
        act = runner.tick(6.0, True, True, "OFFBOARD", 2, (1.0, 2.0, 0.38, 0.0))
        self.assertEqual(act.state, "TAKEOFF")
        self.assertAlmostEqual(act.target[2], 0.1 + cfg["climb_rate"] * 1.5, places=6)
        target_h = 0.1 + cfg["height"]
        self.assertEqual(runner.tick(8.0, True, True, "OFFBOARD", 2, (1.0, 2.0, target_h - 0.01, 0.0)).state, "HOVER")
        act = runner.tick(8.0 + cfg["hover_seconds"] + 0.1, True, True, "OFFBOARD", 2, (1.0, 2.0, target_h, 0.0))
        self.assertEqual(act.state, "WAIT_LAND")
        self.assertEqual(act.request_mode, "AUTO.LAND")

    def test_manual_takeover_and_disconnect_never_rearm(self):
        for mode, conn in (("POSCTL", True), ("", False)):
            task, _, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
            runner = MissionRunner(task)
            self._advance_to_active(runner)
            act = runner.tick(6.0, conn, conn, mode, ON_GROUND, (0.0, 0.0, 0.0, 0.2) if conn else None)
            self.assertEqual(act.state, "ABORTED")
            self.assertIsNone(act.target)
            act2 = runner.tick(7.0, True, False, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2))
            self.assertEqual(act2.state, "ABORTED")
            self.assertIsNone(act2.request_arm)
            self.assertIsNone(act2.request_mode)


    def test_retries_landing_and_aborts_on_takeover(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
        runner = MissionRunner(task)
        origin = (0.0, 0.0, 0.0, 0.0)
        self._advance_to_active(runner, origin)
        t_land = 4.5 + task.duration + 0.5
        act_land = runner.tick(t_land, True, True, "OFFBOARD", ON_GROUND, origin)
        self.assertEqual(act_land.state, "WAIT_LAND")
        self.assertEqual(act_land.request_mode, "AUTO.LAND")
        # While AUTO.LAND not yet acked, setpoint continues and AUTO.LAND retries
        act_retry = runner.tick(t_land + 1.1, True, True, "OFFBOARD", ON_GROUND, origin)
        self.assertIsNotNone(act_retry.target)
        self.assertEqual(act_retry.request_mode, "AUTO.LAND")
        # Once AUTO.LAND confirmed, setpoint stops; pilot takeover aborts immediately
        act_ack = runner.tick(t_land + 1.5, True, True, "AUTO.LAND", 2, origin)
        self.assertIsNone(act_ack.target)
        act_takeover = runner.tick(t_land + 2.0, True, True, "STABILIZED", 2, origin)
        self.assertEqual(act_takeover.state, "ABORTED")

    def _landing_runner(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
        runner = MissionRunner(task)
        self._advance_to_active(runner)
        start = 4.5 + task.duration + 0.1
        pose = (0, 0, 0.4, 0)
        first = runner.tick(start, True, True, "OFFBOARD", 2, pose)
        self.assertEqual(first.request_mode, "AUTO.LAND")
        return runner, start, pose

    def test_landing_confirmation_timeout_and_fixed_hold(self):
        runner, start, pose = self._landing_runner()
        retry = runner.tick(start + 1.1, True, True, "OFFBOARD", 2, (0.1, 0, 0.3, 0))
        self.assertEqual(retry.target, pose)
        self.assertEqual(retry.request_mode, "AUTO.LAND")
        expired = runner.tick(start + 3.1, True, True, "OFFBOARD", 2, pose)
        self.assertEqual(expired.state, "ABORTED")
        self.assertIsNone(expired.target)
        self.assertIsNone(expired.request_mode)
        self.assertIsNone(expired.request_arm)

    def test_land_mode_and_descent_have_separate_deadlines(self):
        runner, start, pose = self._landing_runner()
        confirmed = start + 2.5
        for dt in (0, 29.99):
            action = runner.tick(confirmed + dt, True, True, "AUTO.LAND", 2, pose)
            self.assertEqual(action.state, "LANDING")
            self.assertIsNone(action.target)
            self.assertIsNone(action.request_arm)
        timeout = runner.tick(confirmed + 30, True, True, "AUTO.LAND", 2, pose)
        self.assertEqual(timeout.state, "ABORTED")
        self.assertIsNone(timeout.target)
        self.assertIsNone(timeout.request_mode)
        self.assertIsNone(timeout.request_arm)

    def test_position_loss_during_hover_and_after_land_confirmation(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        runner = MissionRunner(task)
        self._advance_to_active(runner, origin=(0, 0, 0, 0))
        pose = (0, 0, task.height, 0)
        now = 4.5 + task.height / task.climb_rate + 0.1
        self.assertEqual(runner.tick(now, True, True, "OFFBOARD", 2, pose).state, "HOVER")
        fault = runner.tick(now + 0.1, True, True, "OFFBOARD", 2, None)
        self.assertEqual(fault.state, "WAIT_LAND")
        self.assertEqual(fault.request_mode, "AUTO.LAND")
        self.assertIsNone(fault.target)
        for dt in (0.5, 1.5):
            action = runner.tick(now + dt, True, True, "AUTO.LAND", 2, None, estimator_valid=False)
            self.assertEqual(action.state, "LANDING")
            self.assertIsNone(action.target)
            self.assertIsNone(action.request_mode)
            self.assertIsNone(action.request_arm)

    def test_swb_waits_for_feedback_without_reclaiming_control(self):
        for mode in ("POSCTL", "AUTO.LAND", "STABILIZED", "OFFBOARD"):
            task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
            runner = MissionRunner(task)
            self._advance_to_active(runner)
            pose = (0, 0, 0.2, 0)
            first = runner.tick(5, True, True, "OFFBOARD", 2, pose, rc_takeover=True)
            self.assertEqual(first.state, "WAIT_TAKEOVER")
            self.assertIsNone(first.request_mode)
            pending = runner.tick(6.1, True, True, "OFFBOARD", 2, (0.1, 0, 0.2, 0))
            self.assertEqual(pending.target, pose)
            self.assertIsNone(pending.request_mode)
            observed_at = 8.1 if mode == "OFFBOARD" else 6.2
            result = runner.tick(observed_at, True, True, mode, 2, pose, rc_takeover=True)
            self.assertEqual(result.state, "ABORTED")
            self.assertEqual("timeout" in result.detail, mode == "OFFBOARD")
            self.assertIsNone(result.target)
            self.assertIsNone(result.request_mode)
            self.assertIsNone(result.request_arm)

    def test_swb_preempts_land_retries_and_kill_is_immediate(self):
        runner, start, pose = self._landing_runner()
        pending = runner.tick(start + 1.1, True, True, "OFFBOARD", 2, pose, rc_takeover=True)
        self.assertEqual(pending.state, "WAIT_TAKEOVER")
        self.assertIsNone(pending.request_mode)
        killed = runner.tick(start + 1.2, True, True, "OFFBOARD", 2, pose, kill=True)
        self.assertEqual(killed.state, "ABORTED")
        self.assertIsNone(killed.target)
        self.assertIsNone(killed.request_arm)

    def test_untrusted_position_never_resumes_output(self):
        for takeover in (True, False):
            runner, start, pose = self._landing_runner()
            invalid = runner.tick(start + 0.1, True, True, "OFFBOARD", 2, (50, 50, 5, 0),
                                  estimator_valid=False, rc_takeover=takeover)
            self.assertIsNone(invalid.target)
            recovered = runner.tick(start + 1.2, True, True, "OFFBOARD", 2, pose)
            self.assertIsNone(recovered.target)
            self.assertIsNone(recovered.request_mode)
            self.assertIsNone(recovered.request_arm)

    def test_disarm_requires_confirmed_landing_and_fresh_ground(self):
        for mode, landed in (("OFFBOARD", 1), ("AUTO.LAND", 1), ("AUTO.LAND", 2)):
            runner, start, pose = self._landing_runner()
            result = runner.tick(start + 0.3, True, False, mode, landed, pose)
            self.assertEqual(result.state, "ABORTED")
        runner, start, pose = self._landing_runner()
        runner.tick(start + 1, True, True, "AUTO.LAND", 2, pose)
        self.assertEqual(runner.tick(start + 2, True, False, "AUTO.LAND", 2, pose).state, "ABORTED")

        runner, start, pose = self._landing_runner()
        runner.tick(start + 1, True, True, "AUTO.LAND", 2, pose)
        runner.tick(start + 1.2, True, True, "AUTO.LAND", 1, pose)
        self.assertEqual(runner.tick(start + 1.4, True, False, "AUTO.LAND", 1, pose).state, "ABORTED")

    def test_ground_timer_requires_new_samples_and_resets_on_bounce(self):
        runner, start, pose = self._landing_runner()
        runner.tick(start + 0.5, True, True, "AUTO.LAND", 2, pose)
        runner.tick(start + 1, True, True, "AUTO.LAND", 1, pose)
        stale = runner.tick(start + 2.6, True, True, "AUTO.LAND", 1, pose, landed_at=start + 1)
        self.assertIsNone(stale.request_arm)
        runner.tick(start + 2.7, True, True, "AUTO.LAND", 2, pose)
        for dt in (3, 3.5, 4, 4.4):
            self.assertIsNone(runner.tick(start + dt, True, True, "AUTO.LAND", 1, pose).request_arm)
        self.assertIs(runner.tick(start + 4.6, True, True, "AUTO.LAND", 1, pose).request_arm, False)
        self.assertEqual(runner.tick(start + 5, True, False, "AUTO.LAND", 1, pose).state, "DONE")

    def test_fcu_pose_jump_and_excess_speed_block_invalid_targets(self):
        import threading

        def sample(x, speed):
            point = SimpleNamespace(x=x, y=0., z=0.)
            q = SimpleNamespace(x=0., y=0., z=0., w=1.)
            return SimpleNamespace(
                header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0 if x == 0 else 33000000)),
                pose=SimpleNamespace(pose=SimpleNamespace(position=point, orientation=q)),
                twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=speed, y=0., z=0.))),
            )

        for position, velocity in ((2., 0.), (0.01, 12.), (0.01, float("nan"))):
            node = SimpleNamespace(_lock=threading.RLock(), _odom_gate=OdomGate(), _odom_fault=False)
            node._clock_guard = InputClock(SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_050_000_000)))
            MissionExecutorNode._on_odom(node, sample(0., 0.))
            self.assertIsNotNone(node._local_pose)
            MissionExecutorNode._on_odom(node, sample(position, velocity))
            self.assertTrue(node._odom_fault)
            self.assertTrue(node._odom_fault_reason)
            self.assertIsNone(node._local_pose)

    def test_only_done_exits_successfully(self):
        import threading
        from uav_system.mission_executor import StepAction

        def run_terminal(detail, phase="ABORTED", logger=None):
            logger = logger or Mock()
            node = SimpleNamespace(
                _lock=threading.RLock(),
                _fcu_state=SimpleNamespace(connected=True, armed=True, mode="AUTO.LAND", system_status=4),
                _fcu_state_at=1e9,
                _landed_state=2,
                _landed_at=1e9,
                _odom_fault=False,
                _local_pose=(0.0, 0.0, 0.5, 0.0),
                _local_at=1e9,
                _estimator_valid=True,
                _estimator_at=1e9,
                _rc_arm=True,
                _rc_at=1e9,
                _authorization_interrupted=False,
                _rc_takeover=True,
                _kill_seen=False,
                _last_log_state=None,
                finished=False,
                exit_code=None,
                runner=SimpleNamespace(state="LANDING"),
                state_pub=Mock(),
                record_pub=Mock(),
                record_info={},
                _dispatch=lambda action: None,
                get_logger=lambda: logger,
            )
            with patch("uav_system.mission_executor.String", lambda **kw: SimpleNamespace(**kw), create=True):
                node.runner.tick = lambda *args: StepAction(state="LANDING")
                MissionExecutorNode.tick(node)
                node.runner.tick = lambda *args: StepAction(state=phase, detail=detail)
                MissionExecutorNode.tick(node)
            return node, logger

        done_node, _ = run_terminal("", "DONE")
        self.assertTrue(done_node.finished)
        self.assertEqual(done_node.exit_code, 0)

        takeover_node, takeover_log = run_terminal("RC takeover: FCU left OFFBOARD (AUTO.LAND)")
        self.assertTrue(takeover_node.finished)
        self.assertEqual(takeover_node.exit_code, 1)
        takeover_log.warn.assert_called_once()
        takeover_log.error.assert_not_called()

        timeout_node, timeout_log = run_terminal("RC takeover timeout: still OFFBOARD; stopping setpoints")
        self.assertTrue(timeout_node.finished)
        self.assertEqual(timeout_node.exit_code, 1)
        timeout_log.error.assert_called_once()
        timeout_log.warn.assert_not_called()

        # Humble caches logging severity by call site. Mocks alone do not catch a change.
        try:
            from rclpy.logging import get_logger
        except ImportError:
            return
        import json
        for phase, detail in (("ABORTED", "horizontal tracking error 0.30 m"),
                              ("ABORTED", "RC takeover: FCU left OFFBOARD (AUTO.LAND)"),
                              ("DONE", "standby reset unconfirmed")):
            node, _ = run_terminal(detail, phase, get_logger("offline_mission_test"))
            self.assertTrue(node.finished)
            self.assertEqual(node.exit_code, 0 if phase == "DONE" else 1)
            events = [json.loads(c.args[0].data) for c in node.record_pub.publish.call_args_list]
            self.assertEqual([e["phase"] for e in events], ["LANDING", phase])
            self.assertEqual(events[-1]["detail"], detail)


    def test_service_log_severity_can_change(self):
        import threading
        try:
            from mavros_msgs.srv import CommandBool
            from rclpy.logging import get_logger
        except ImportError:
            self.skipTest("requires ROS 2 logging and MAVROS service types")

        logger = get_logger("offline_service_test")
        node = SimpleNamespace(_lock=threading.RLock(), runner=SimpleNamespace(),
                               get_logger=lambda: logger)
        client = Mock()
        req = CommandBool.Request(value=True)
        for ok in (True, False, True):
            client.call_async.return_value.add_done_callback.side_effect = (
                lambda done: done(SimpleNamespace(result=lambda: SimpleNamespace(success=ok, result=0))))
            MissionExecutorNode._request(node, client, req, "mock ARM")
            self.assertIs(node.runner.arm_result, ok)

    def test_fault_landing_stays_aborted_after_disarm(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        runner = MissionRunner(task)
        self._advance_to_active(runner)
        pose = (0., 0., 0.2, 0.)
        request = runner.tick(5, True, True, "OFFBOARD", 2, pose, estimator_valid=False)
        self.assertEqual(request.request_mode, "AUTO.LAND")
        self.assertIsNone(request.target)
        retry = runner.tick(6.1, True, True, "OFFBOARD", 2, pose)
        self.assertIsNone(retry.target)
        self.assertIsNone(retry.request_mode)
        runner.tick(6.5, True, True, "AUTO.LAND", 2, pose)
        runner.tick(7, True, True, "AUTO.LAND", 1, pose)
        self.assertEqual(runner.tick(8, True, False, "AUTO.LAND", 1, pose).state, "ABORTED")

    def test_start_down_requires_up_then_down_after_ready(self):
        runner = MissionRunner(None)
        pose = (0, 0, 0, 0)
        for t, down in ((0, True), (1.6, True), (3.7, True), (4, True), (5, True),
                        (6, False), (7, None), (8, True), (9, False)):
            action = runner.tick(t, True, False, "STABILIZED", 1, pose, rc_arm=down)
            self.assertIsNone(action.request_mode)
            self.assertIsNone(action.request_arm)
        request = runner.tick(10, True, False, "STABILIZED", 1, pose, rc_arm=True)
        self.assertEqual(request.request_mode, "OFFBOARD")
        self.assertIsNone(request.request_arm)
        pending = runner.tick(10.5, True, False, "OFFBOARD", 1, pose, system_status=0, rc_arm=True)
        self.assertIsNone(pending.request_arm)
        self.assertTrue(runner.tick(11, True, False, "OFFBOARD", 1, pose, rc_arm=True).request_arm)
        self.assertIsNone(runner.tick(13, True, False, "OFFBOARD", 1, pose, rc_arm=True).request_arm)

    def test_swa_invalid_or_unsafe_input_is_not_up(self):
        valid = [1500, 1500, 1000, 1500, 1000, 1000, 1000]
        self.assertIs(rc_arm_switch(valid), False)
        self.assertIsNone(rc_arm_switch(valid[:6]))
        for index, value in ((2, 1800), (4, 1500), (5, 1500), (5, 65535), (6, 2000)):
            channels = valid.copy()
            channels[index] = value
            self.assertIsNone(rc_arm_switch(channels))
        valid[5] = 2000
        self.assertIs(rc_arm_switch(valid), True)

    def test_unsafe_or_withdrawn_authorization_cannot_survive_recovery(self):
        pose = (0, 0, 0, 0)
        for failure in (dict(rc_arm=False), dict(rc_arm=None), dict(estimator_valid=False),
                        dict(kill=True), dict(rc_takeover=True)):
            runner = self._manual_wait()
            runner.tick(4, True, False, "STABILIZED", 1, pose, rc_arm=True)
            inputs = dict(rc_arm=True)
            inputs.update(failure)
            action = runner.tick(4.2, True, False, "OFFBOARD", 1, pose, **inputs)
            self.assertEqual(action.state, "ABORTED")
            self.assertIsNone(action.request_arm)
            for t in (5, 6.7, 8.9, 12):
                action = runner.tick(t, True, False, "STABILIZED", 1, pose, rc_arm=False)
                self.assertIsNone(action.request_arm)
                self.assertIsNone(action.request_mode)

    def test_unexpected_external_arm_never_starts_task(self):
        runner = self._manual_wait()
        action = runner.tick(5, True, True, "STABILIZED", 1, (0, 0, 0, 0), rc_arm=True)
        self.assertEqual(action.state, "ABORTED")
        self.assertIsNone(action.request_mode)
        self.assertIsNone(action.request_arm)
        self.assertIsNone(action.target)
        with self.assertRaises(ValueError):
            MissionRunner(None, auto_arm=True)

    def _manual_wait(self):
        runner = MissionRunner(None)
        for t in (0, 1.6, 3.7):
            runner.tick(t, True, False, "STABILIZED", ON_GROUND, (0, 0, 0, 0))
        self.assertEqual(runner.state, "WAIT_ARM")
        runner.tick(3.8, True, False, "STABILIZED", 1, (0, 0, 0, 0), rc_arm=False)
        return runner

    def test_manual_wait_requires_ground_pose_and_ekf(self):
        pose = (0, 0, 0, 0)
        for local, valid, landed in ((None, True, 1), (pose, False, 1), (pose, True, 2),
                                     ((0.3, 0, 0, 0), True, 1), ((0, 0, 0, 0.4), True, 1)):
            for armed in (True, False):
                with self.subTest(local=local, valid=valid, landed=landed, armed=armed):
                    runner = self._manual_wait()
                    action = runner.tick(20, True, armed, "STABILIZED", landed, local, valid)
                    self.assertEqual(action.state, "ABORTED" if armed else "WAIT_FCU")
                    self.assertIsNone(action.target)
                    self.assertIsNone(action.request_mode)
                    self.assertIsNone(action.request_arm)

    def test_manual_transition_never_retries_or_overrides_pilot(self):
        pose = (0.1, 0, 0, 0)
        for mode in ("AUTO.LAND", "POSCTL", "AUTO.RTL", "STABILIZED"):
            runner = self._manual_wait()
            request = runner.tick(10, True, False, "STABILIZED", 1, pose, rc_arm=True)
            self.assertEqual(request.target, pose)
            self.assertEqual(request.request_mode, "OFFBOARD")
            action = runner.tick(11.1, True, False, mode, 1, pose, rc_arm=True)
            self.assertIsNone(action.request_mode)
            if mode == "STABILIZED":
                self.assertEqual(action.state, "WAIT_OFFBOARD")
                action = runner.tick(18.1, True, False, mode, 1, pose, rc_arm=True)
            self.assertEqual(action.state, "ABORTED")
            self.assertIsNone(action.target)
            self.assertIsNone(action.request_arm)
            self.assertEqual(runner.tick(19, True, True, "OFFBOARD", 1, pose).state, "ABORTED")

    def test_manual_reacquisition_and_mode_checks(self):
        runner = self._manual_wait()
        pose = (0, 0, 0, 0)
        self.assertEqual(runner.tick(5, True, False, "STABILIZED", 1, None).state, "WAIT_FCU")
        for t, state in ((6, "WAIT_FCU"), (7.6, "PRESTREAM"), (9.7, "WAIT_ARM")):
            self.assertEqual(runner.tick(t, True, False, "STABILIZED", 1, pose).state, state)
        self.assertEqual(runner.tick(10, True, True, "AUTO.LAND", 1, pose).state, "ABORTED")
        self.assertEqual(MissionRunner(None, auto_arm="false").state, "WAIT_FCU")

    def test_rc_interlocks_and_ekf_loss_before_confirmation(self):
        self.assertEqual(rc_switches([1000] * 7), (False, False))
        self.assertEqual(rc_switches([1000] * 4 + [1500, 1000, 1000]), (True, False))
        self.assertEqual(rc_switches([1000] * 6 + [2000]), (False, True))
        self.assertEqual(rc_switches([65535] * 7), (False, False))
        pose = (0, 0, 0, 0)
        for event in (dict(kill=True), dict(rc_takeover=True), dict(estimator_valid=False)):
            runner = self._manual_wait()
            runner.tick(4, True, False, "STABILIZED", 1, pose, rc_arm=True)
            action = runner.tick(4.2, True, False, "STABILIZED", 1, pose, rc_arm=True, **event)
            self.assertEqual(action.state, "ABORTED")
            self.assertIsNone(action.request_mode)
        runner = self._manual_wait()
        runner.tick(4, True, False, "STABILIZED", 1, pose, rc_arm=True)
        runner.tick(4.1, True, False, "OFFBOARD", 1, pose, rc_arm=True)
        action = runner.tick(4.2, True, True, "OFFBOARD", 1, pose, estimator_valid=False)
        self.assertEqual(action.request_mode, "AUTO.LAND")

    def test_preflight_allows_land_and_manual_standby_but_rejects_offboard(self):
        pose = (0.0, 0.0, 0.0, 0.0)
        # OFFBOARD is never accepted as an initial ground standby mode
        r_bad = MissionRunner(None)
        for t in (0.0, 2.0):
            act = r_bad.tick(t, True, False, "OFFBOARD", ON_GROUND, pose)
            self.assertEqual(act.state, "WAIT_FCU")
        # AUTO.LAND (after previous flight) and MANUAL (cold boot with SWB UP=Unassigned) work end-to-end
        for standby_mode in ("AUTO.LAND", "MANUAL"):
            task, cfg, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
            runner = MissionRunner(task)
            for t in (0.0, 1.6, 3.7):
                runner.tick(t, True, False, standby_mode, ON_GROUND, pose)
            self.assertEqual(runner.state, "WAIT_ARM")
            runner.tick(3.8, True, False, standby_mode, ON_GROUND, pose, rc_arm=False)
            sw = runner.tick(3.9, True, False, standby_mode, ON_GROUND, pose, rc_arm=True)
            self.assertEqual(sw.state, "WAIT_OFFBOARD")
            self.assertEqual(sw.request_mode, "OFFBOARD")
            arm = runner.tick(4.1, True, False, "OFFBOARD", ON_GROUND, pose, rc_arm=True)
            self.assertIs(arm.request_arm, True)
            runner.arm_result = True
            confirmed = runner.tick(4.2, True, True, "OFFBOARD", ON_GROUND, pose, rc_arm=True)
            self.assertEqual(confirmed.state, "LINK_TEST")
            # Before authorization, SWB clears readiness and any previously seen UP.
            r_swb = MissionRunner(None)
            for t in (0.0, 1.6, 3.7):
                r_swb.tick(t, True, False, standby_mode, ON_GROUND, pose)
            r_swb.tick(3.75, True, False, standby_mode, ON_GROUND, pose, rc_arm=False)
            reset = r_swb.tick(3.8, True, False, standby_mode, ON_GROUND, pose, rc_takeover=True)
            self.assertEqual(reset.state, "WAIT_FCU")
            self.assertIsNone(reset.target)
            for now in (4, 5.5, 6, 6.1):
                action = r_swb.tick(now, True, False, standby_mode, 1, pose, rc_arm=True)
                self.assertIsNone(action.request_mode)
            self.assertEqual(action.state, "WAIT_ARM")

    def test_arming_rechecks_authorization_before_start(self):
        pose = (0, 0, 0, 0)
        for rc_arm, delay, late_feedback in (
            (False, 0.1, False), (None, 0.1, False), (True, 8.0, False), (None, 0.1, True),
        ):
            with self.subTest(rc_arm=rc_arm, delay=delay, late_feedback=late_feedback):
                runner = self._manual_wait()
                runner.task = Mock()
                runner.tick(4.0, True, False, "STABILIZED", 1, pose, rc_arm=True)
                arm = runner.tick(5.0, True, False, "OFFBOARD", 1, pose, rc_arm=True)
                self.assertIs(arm.request_arm, True)
                if late_feedback:
                    pending = runner.tick(5.05, True, False, "OFFBOARD", 1, pose, rc_arm=False)
                    self.assertIsNone(pending.request_arm)
                    self.assertIsNone(pending.target)
                    rc_arm = True
                action = runner.tick(5.0 + delay, True, True, "OFFBOARD", 1, pose, rc_arm=rc_arm)
                runner.task.start.assert_not_called()
                self.assertEqual(action.state, "WAIT_LAND")
                self.assertEqual(action.request_mode, "AUTO.LAND")
                self.assertEqual(action.target, pose)
                self.assertIsNone(action.request_arm)
                self.assertTrue(action.detail)

    def _pending_arm(self):
        runner = self._manual_wait()
        runner.task = Mock()
        pose = (0, 0, 0, 0)
        runner.tick(4, True, False, "STABILIZED", 1, pose, rc_arm=True)
        self.assertTrue(runner.tick(5, True, False, "OFFBOARD", 1, pose, rc_arm=True).request_arm)
        return runner, dict(connected=True, mode="OFFBOARD", landed_state=1, local_pose=pose, rc_arm=True)

    def test_pending_arm_invalidated_even_if_inputs_recover(self):
        for change in (dict(connected=False), dict(local_pose=None), dict(estimator_valid=False),
                       dict(landed_state=0), dict(local_pose=(0.3, 0, 0, 0)), dict(mode="AUTO.LAND"),
                       dict(rc_arm=None), {}):
            with self.subTest(change=change):
                runner, args = self._pending_arm()
                runner.arm_result = bool(change)
                pending = runner.tick(5.1, armed=False, **dict(args, **change))
                self.assertEqual(pending.state, "ARMING")
                self.assertIsNone(pending.target)
                self.assertIsNone(pending.request_arm)
                late = runner.tick(6, armed=True, **args)
                self.assertEqual(late.request_mode, "AUTO.LAND")
                if change.get("local_pose", ()) is None or "estimator_valid" in change:
                    self.assertIsNone(late.target)
                self.assertIsNone(late.request_arm)
                runner.task.start.assert_not_called()

    def test_arming_requires_both_ack_and_heartbeat(self):
        runner, args = self._pending_arm()
        pending = runner.tick(5.1, armed=True, **args)
        self.assertEqual(pending.state, "ARMING")
        self.assertIsNone(pending.request_arm)
        runner.arm_result = False
        self.assertEqual(runner.tick(5.2, armed=True, **args).state, "WAIT_LAND")
        runner.task.start.assert_not_called()
        for pilot in ("kill", "rc_takeover"):
            runner, args = self._pending_arm()
            runner.arm_result = True
            abort = runner.tick(5.1, armed=True, **args, **{pilot: True})
            self.assertEqual(abort.state, "ABORTED")
            self.assertIsNone(abort.request_mode)
            self.assertIsNone(abort.target)
        runner, args = self._pending_arm()
        runner.arm_result = True
        for t in (5.1, 6, 12.99, 13):
            action = runner.tick(t, armed=False, **args)
            self.assertIsNone(action.request_arm)
        self.assertEqual(action.state, "ABORTED")

    def test_swb_during_confirmed_land_only_monitors(self):
        runner, start, pose = self._landing_runner()
        runner.tick(start + 0.1, True, True, "AUTO.LAND", 2, pose)
        for dt in (0.2, 1, 1.8, 2):
            action = runner.tick(start + dt, True, True, "AUTO.LAND", 1, pose, rc_takeover=True)
            self.assertEqual(action.state, "LANDING")
            self.assertIsNone(action.target)
            self.assertIsNone(action.request_mode)
            self.assertIsNone(action.request_arm)
        done = runner.tick(start + 2.1, True, False, "OFFBOARD", 1, pose, rc_takeover=True)
        self.assertEqual(done.state, "DONE")
        self.assertIsNone(done.request_mode)

    def _eight(self):
        task, cfg, _ = load_mission_from_yaml(PKG / "config/mission/figure_eight.yaml")
        self.assertIs(cfg["auto_arm"], False)
        return task, cfg

    def test_eight_matches_hover_until_motion(self):
        eight, cfg = self._eight()
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        hover = type(task)(dict(cfg, hover_seconds=cfg["hold_seconds"]))
        pose = (1.13, -0.77, 0.16, -3.05)
        self.assertEqual(eight.start(0, pose), hover.start(0, pose))
        for i in range(1, 500):
            target, phase, _ = eight.step(i/20, pose)
            self.assertEqual(target, hover.step(i/20, pose)[0])
            pose = target
            if phase == "FIGURE_EIGHT":
                break
        self.assertEqual(phase, "FIGURE_EIGHT")

    def test_eight_position_only_dispatch(self):
        try:
            from geometry_msgs.msg import PoseStamped
            from builtin_interfaces.msg import Time
        except ImportError:
            self.skipTest("requires ROS 2 message types")
        node = Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=42)
        runner, start, local = self._eight_in_air(-3.05)
        for i in range(1, 81):
            action = runner.tick(start+i/20, True, True, "OFFBOARD", 2, local)
            MissionExecutorNode._dispatch(node, action)
            msg = node.setpoint_pub.publish.call_args.args[0]
            self.assertIsInstance(msg, PoseStamped)
            self.assertEqual(msg.header.frame_id, "odom")
            p, q = msg.pose.position, msg.pose.orientation
            self.assertEqual((p.x, p.y, p.z), action.target[:3])
            self.assertAlmostEqual(2 * math.atan2(q.z, q.w), local[3])
            local = action.target
        self.assertEqual(node.setpoint_pub.publish.call_count, 80)
        node._request.assert_not_called()

    def test_eight_geometry_and_speed(self):
        task, cfg = self._eight()
        t = np.linspace(0, task.duration, 6001)
        points = np.array([task.offset(sec) for sec in t])
        np.testing.assert_allclose(points[[0, 3000, -1]], 0, atol=1e-10)
        np.testing.assert_allclose(np.ptp(points, axis=0), [cfg["depth"], cfg["width"]], atol=1e-5)
        self.assertGreater(points[1500, 1], 0)
        self.assertLess(points[4500, 1], 0)
        self.assertAlmostEqual(np.linalg.norm(points, axis=1).max(), task.max_radius, places=5)
        self.assertLessEqual(task.max_radius + task.max_track, task.max_xy)
        velocity = np.diff(points, axis=0) / t[1]
        self.assertLessEqual(np.linalg.norm(velocity, axis=1).max(), task.peak_speed+1e-8)
        np.testing.assert_allclose(velocity[[0, -1]], 0, atol=1e-4)
        for change in (dict(width=4), dict(depth=0), dict(height=math.nan),
                       dict(duration_seconds=5), dict(hold_seconds=15), dict(center_tolerance=0.8)):
            with self.assertRaises(ValueError):
                type(task)(dict(cfg, **change))

    def test_eight_fence_includes_tracking_margin(self):
        task, cfg = self._eight()
        # Cover both tip and off-axis maxima, including the previous profile.
        for width, depth, radius in [(2.4, 1.2, 1.2), (1.6, 0.8, 0.8),
                                     (1.6, 1.6, 1.0), (2.0, 0.8, 1.0)]:
            params = dict(cfg, width=width, depth=depth, duration_seconds=44.0,
                          max_tracking_error=0.3, max_xy_deviation=radius+0.3)
            path = type(task)(params)
            self.assertAlmostEqual(path.max_radius, radius)
            actual = max(math.hypot(*path.offset(t)) for t in np.linspace(0, 44, 4401))
            self.assertAlmostEqual(actual, radius, places=5)
            with self.assertRaisesRegex(ValueError, "fence"):
                type(task)(dict(params, max_xy_deviation=radius+0.299))

    def _eight_in_air(self, yaw=0):
        task, _ = self._eight()
        runner = MissionRunner(task)
        pose = (0.6, -0.3, 0.17, yaw)
        self._advance_to_active(runner, origin=pose)
        for i in range(1, 400):
            now = 4.5 + i/20
            action = runner.tick(now, True, True, "OFFBOARD", 2, pose)
            self.assertIsNone(action.request_mode)
            self.assertIsNone(action.request_arm)
            pose = action.target
            if action.state == "FIGURE_EIGHT":
                return runner, now, pose
        self.fail("figure eight never started")

    def test_eight_full_cycle_with_lag_and_nonzero_yaw(self):
        runner, start, center = self._eight_in_air(math.pi/2)
        local = center
        steps = math.ceil(runner.task.duration * 20)
        for i in range(1, steps + 1):
            target = runner.tick(start+i/20, True, True, "OFFBOARD", 2, local)
            self.assertIsNone(target.request_mode)
            self.assertIsNone(target.request_arm)
            x, y, z, yaw = target.target
            np.testing.assert_allclose([z, yaw], center[2:])
            if i == steps//4:
                self.assertLess(x, center[0]-0.9*runner.task.a)
            if i == 3*steps//4:
                self.assertGreater(x, center[0]+0.9*runner.task.a)
            local = tuple(a + 0.06*(b-a) for a, b in zip(local, target.target))
        self.assertEqual(target.state, "HOLD_END")
        np.testing.assert_allclose(target.target, center)
        for i in range(steps + 1, steps + 1 + math.ceil(runner.task.center_timeout * 20)):
            action = runner.tick(start+i/20, True, True, "OFFBOARD", 2, center)
            if action.request_mode:
                self.assertGreaterEqual(i, steps + runner.task.hold * 20)
                self.assertEqual(action.request_mode, "AUTO.LAND")
                break
        else:
            self.fail("no landing request")

    def test_eight_takeover_kill_and_faults(self):
        for changes, phase in ((dict(rc_takeover=True), "WAIT_TAKEOVER"), (dict(kill=True), "ABORTED"),
                               (dict(estimator_valid=False), "WAIT_LAND"), (dict(landed_state=0), "WAIT_LAND"),
                               (dict(landed_state=1), "WAIT_LAND")):
            runner, now, pose = self._eight_in_air()
            args = dict(connected=True, armed=True, mode="OFFBOARD", local_pose=pose, landed_state=2)
            act = runner.tick(now+0.05, **dict(args, **changes))
            self.assertEqual(act.state, phase)
            self.assertIsNone(act.request_arm)
            self.assertEqual(act.request_mode, "AUTO.LAND" if phase == "WAIT_LAND" else None)
            self.assertNotEqual(runner.tick(now+0.1, **args).state, "FIGURE_EIGHT")
        for kind, dt in (("xy", 0.05), ("track", 0.05), ("z_hi", 0.05), ("z_lo", 0.05), ("clock", 0.6)):
            runner, now, (x,y,z,yaw) = self._eight_in_air()
            dx = runner.task.max_xy + 0.1 if kind == "xy" else (runner.task.max_track + 0.02 if kind == "track" else 0.0)
            dz = runner.task.max_z + 0.02 if kind == "z_hi" else (-(runner.task.max_z + 0.02) if kind == "z_lo" else 0.0)
            act = runner.tick(now+dt, True, True, "OFFBOARD", 2, (x+dx,y,z+dz,yaw))
            self.assertEqual(act.request_mode, "AUTO.LAND")
            self.assertTrue(act.detail)

    def test_eight_cannot_complete_without_tracking(self):
        runner, start, center = self._eight_in_air()
        for i in range(1, math.ceil(runner.task.duration * 20)):
            action = runner.tick(start+i/20, True, True, "OFFBOARD", 2, center)
            if action.request_mode:
                break
        self.assertEqual(action.request_mode, "AUTO.LAND")
        self.assertIn("tracking error", action.detail)

    def test_eight_center_hold_is_continuous(self):
        task, _ = self._eight()
        pose = (0,0,task.height,0)
        task.start(0, (0,0,0,0))
        for i in range(1, 89):
            now = i/10
            _, phase, done = task.step(now, (0.24 if i==58 else 0, 0, min(task.height, now*task.climb_rate), 0))
            self.assertNotEqual(phase, "FIGURE_EIGHT")
            self.assertFalse(done)
        self.assertEqual(task.step(9, pose)[1], "FIGURE_EIGHT")

    def test_eight_timeouts_and_landing(self):
        task, _ = self._eight()
        task.start(0, (0, 0, 0, 0))
        with self.assertRaisesRegex(ValueError, "takeoff timeout"):
            for i in range(1, 1 + math.ceil(task.flight_timeout * 20)):
                task.step(i / 20, (0, 0, 0, 0))
        runner, start, center = self._eight_in_air()
        local = center
        steps = math.ceil(runner.task.duration * 20)
        for i in range(1, steps + 1):
            local = runner.tick(start+i/20, True, True, "OFFBOARD", 2, local).target
        off = (center[0]+0.25, *center[1:])
        for i in range(steps + 1, steps + 6 + math.ceil(runner.task.center_timeout * 20)):
            action = runner.tick(start+i/20, True, True, "OFFBOARD", 2, off)
            if action.request_mode:
                break
        self.assertEqual(action.request_mode, "AUTO.LAND")
        self.assertIn("center hold timeout", action.detail)
        self.assertEqual(action.target, off)

    def test_eight_recorder(self):
        from tempfile import TemporaryDirectory
        from uav_system.recorder.flight_recorder import FlightLog

        with TemporaryDirectory() as folder:
            log = FlightLog(folder, {"state_source": "nokov"})
            for sec, phase in [(1,"HOLD_START"), (4,"FIGURE_EIGHT"), (64,"HOLD_END"), (70,"DONE")]:
                log.event(dict(id=1, stamp_ns=sec*10**9, phase=phase, detail="", connected=True,
                               armed=phase!="DONE", mode="OFFBOARD", landed=1 if phase=="DONE" else 2,
                               kill=False, takeover=False, mission_source="figure_eight", mission_config={}))
                if phase != "DONE":
                    log.write("nokov", f"{sec} 0 0 0 0 0 0 1")
            self.assertEqual(log.active_truth, 3)
            self.assertIn("八字时长    60.00 s", (log.path / "00_飞行成功.txt").read_text())

    def test_height_guard_during_climb_and_hover(self):
        origin = (1.0, 2.0, 3.0, 0.0)
        for phase, dz in (("TAKEOFF", 0.5), ("TAKEOFF", -0.4), ("HOVER", 1.36), ("HOVER", 0.2)):
            with self.subTest(phase=phase, dz=dz):
                task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
                runner = MissionRunner(task)
                self._advance_to_active(runner, origin)
                now = 5.0
                if phase == "HOVER":
                    target = (1.0, 2.0, origin[2] + task.height, 0.0)
                    self.assertEqual(runner.tick(8, True, True, "OFFBOARD", 2, target).state, "HOVER")
                    now = 9.0
                pose = (1.0, 2.0, origin[2] + dz, 0.0)
                action = runner.tick(now, True, True, "OFFBOARD", 2, pose)
                self.assertEqual(action.request_mode, "AUTO.LAND")
                self.assertEqual(action.target, pose)
                self.assertIsNone(action.request_arm)
                self.assertIn("height", action.detail)
                retry = runner.tick(now + 1.1, True, True, "OFFBOARD", 2, origin)
                self.assertEqual(retry.state, "WAIT_LAND")
                self.assertEqual(retry.target, pose)

    def test_height_limit_is_configurable_and_allows_takeoff_lag(self):
        task, cfg, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        for bad in (0, -0.1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                type(task)(dict(cfg, max_z_deviation=bad))
        task = type(task)(dict(cfg, max_z_deviation=0.2))
        task.start(0, (0, 0, 0, 0))
        self.assertEqual(task.step(4, (0, 0, 0, 0))[1], "TAKEOFF")
        self.assertEqual(task.step(5, (0, 0, task.height, 0))[1], "HOVER")
        self.assertEqual(task.step(6, (0, 0, task.height + 0.19, 0))[1], "HOVER")
        with self.assertRaisesRegex(ValueError, "height"):
            task.step(7, (0, 0, task.height + 0.21, 0))

    def test_takeoff_horizontal_deviation_triggers_land(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        runner = MissionRunner(task)
        self._advance_to_active(runner, origin=(0.0, 0.0, 0.0, 0.0))
        act = runner.tick(6.0, True, True, "OFFBOARD", 2, (2.5, 0.0, 0.3, 0.0))
        self.assertEqual(act.state, "WAIT_LAND")
        self.assertEqual(act.request_mode, "AUTO.LAND")
        self.assertIn("horizontal deviation", act.detail)
        self.assertEqual(runner.tick(8, True, False, "AUTO.LAND", 1, None).state, "ABORTED")

    def test_active_kill_and_estimator_failure(self):
        for event, expected in ((dict(kill=True), "ABORTED"), (dict(estimator_valid=False), "WAIT_LAND")):
            task, _, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
            runner = MissionRunner(task)
            self._advance_to_active(runner)
            action = runner.tick(6, True, True, "OFFBOARD", 1, (0, 0, 0, 0), **event)
            self.assertEqual(action.state, expected)
            self.assertEqual(action.request_mode, "AUTO.LAND" if expected == "WAIT_LAND" else None)


class FlightRecorderTests(unittest.TestCase):
    def test_rounds_and_terminal_results(self):
        from tempfile import TemporaryDirectory
        from uav_system.recorder.flight_recorder import FlightLog

        with TemporaryDirectory() as folder:
            log = FlightLog(folder, {"state_source": "openvins"})
            self.assertTrue((log.path / "00_未执行任务.txt").exists())
            outcomes = [
                ("DONE", {}, "飞行成功"),
                ("DONE", {"detail": "standby reset unconfirmed"}, "飞行成功"),
                ("ABORTED", {"detail": "height exceeded"}, "飞行失败"),
                ("ABORTED", {"takeover": True}, "应急降落"),
                ("ABORTED", {"kill": True, "takeover": True}, "紧急停桨"),
                ("DONE", {"connected": False}, "任务中断"),
                ("DONE", {"armed": True}, "任务中断"),
                ("DONE", {"landed": 2}, "任务中断"),
                ("HOVER", {}, "任务中断"),
            ]
            paths = []
            for index, (phase, changes, outcome) in enumerate(outcomes, 1):
                stamp = index * 100_000_000_000
                event = dict(id=stamp, stamp_ns=stamp, phase="TAKEOFF", detail="", armed=True,
                             landed=2, mode="OFFBOARD", mission_source="takeoff_hover_land",
                             mission_config={"height": 0.6}, connected=True, kill=False, takeover=False)
                log.event(event)
                log.write("nokov", f"{index} 0 0 0 0 0 0 1")
                log.event(dict(event, phase="HOVER", stamp_ns=stamp + 2_000_000_000))
                event.update(stamp_ns=stamp + 17_000_000_000, phase=phase,
                             armed=False, mode="AUTO.LAND", landed=1)
                if phase == "DONE" and outcome == "飞行成功":
                    log.event(dict(event, phase="WAIT_STANDBY", mode="OFFBOARD"))
                log.event({**event, **changes})
                paths.append((log.path, outcome))
            log.close()
            self.assertEqual(len(set(path for path, _ in paths)), len(outcomes))
            for index, (path, outcome) in enumerate(paths, 1):
                marker = path / f"00_{outcome}.txt"
                self.assertEqual(list(path.glob("00_*.txt")), [marker])
                self.assertIn("1 帧", marker.read_text())
                self.assertEqual((path / "nokov.txt").read_text().splitlines()[-1].split()[0], str(index))
            self.assertIn("15.00 s", (paths[0][0] / "00_飞行成功.txt").read_text())
            self.assertIn("待机复位    已确认", (paths[0][0] / "00_飞行成功.txt").read_text())
            self.assertIn("待机复位    未确认", (paths[1][0] / "00_飞行成功.txt").read_text())


class DeviceGuardTests(unittest.TestCase):
    def test_serial_selection_and_overrides(self):
        from tempfile import TemporaryDirectory
        from uav_system.common import detect_serial, resolve_fcu_url

        with TemporaryDirectory() as temp:
            dev = Path(temp)
            ids = dev / "serial/by-id"
            ids.mkdir(parents=True)
            (ids / "missing_PX4").symlink_to(dev / "missing")
            with self.assertRaises(RuntimeError):
                detect_serial(dev)
            usb = dev / "ttyUSB1"
            usb.touch()
            self.assertEqual(detect_serial(dev), (str(usb), 921600))
            alias = ids / "usb-CP2102"
            alias.symlink_to(usb)
            self.assertEqual(detect_serial(dev), (str(alias), 921600))
            acm = dev / "ttyACM0"
            acm.touch()
            with self.assertRaisesRegex(RuntimeError, "Multiple serial"):
                detect_serial(dev)
            px4 = ids / "usb-Pixhawk"
            px4.symlink_to(acm)
            self.assertEqual(detect_serial(dev), (str(px4), 57600))
        with patch("uav_system.common.detect_serial", return_value=("/dev/demo", 921600)) as detect:
            self.assertEqual(resolve_fcu_url("udp://:14540@"), "udp://:14540@")
            detect.assert_not_called()
            self.assertEqual(resolve_fcu_url("auto"), "/dev/demo:921600")

    def test_source_override_uses_driver_and_topic(self):
        from tempfile import TemporaryDirectory
        from uav_system.odom_bridge import load_source_config

        with TemporaryDirectory() as temp:
            override = Path(temp) / "custom.yaml"
            for name, other in (("openvins", "nokov"), ("nokov", "openvins")):
                cfg = yaml.safe_load((PKG / f"config/state_sources/{name}.yaml").read_text())
                override.write_text(yaml.safe_dump(cfg))
                self.assertEqual(load_source_config(name, override)[0], cfg)
                with self.assertRaisesRegex(ValueError, "conflicts"):
                    load_source_config(other, override)
                cfg["input"]["topic"] = "/nokov/odom" if name == "openvins" else "/ov_msckf/odomimu"
                override.write_text(yaml.safe_dump(cfg))
                with self.assertRaisesRegex(ValueError, "conflicts"):
                    load_source_config(name, override)

    def test_camera_requires_continuous_recent_samples(self):
        from uav_system.recorder import dataset_recorder as mod

        window = mod.StreamWindow(0.15, 10)
        window.observe(116, 100)
        self.assertFalse(window.ready(100))
        for i in range(20):
            stamp = 100 + i / 30
            window.observe(stamp, stamp)
        self.assertTrue(window.ready(stamp))
        self.assertFalse(window.ready(stamp + 1))
        window.observe(100, 100)
        self.assertFalse(window.ready(100))
        expected = {
            "all": (True, True, True),
            "infra_imu": (True, False, True),
            "infra": (True, False, False),
            "color_imu": (False, True, True),
            "color": (False, True, False),
        }
        for mode, flags in expected.items():
            self.assertEqual(mod.resolve_camera_profile(mode), flags)
            topics = mod.build_dataset_topics(*flags)
            self.assertIn("/nokov/odom", topics)
            self.assertEqual("/camera/infra1/image_rect_raw" in topics, flags[0])
            self.assertEqual("/camera/color/image_raw" in topics, flags[1])
            self.assertEqual("/camera/imu" in topics, flags[2])
        with self.assertRaises(RuntimeError):
            mod.resolve_camera_profile("invalid_mode")

    def test_reboot_refuses_armed_and_rejected_responses(self):
        import importlib.util
        _spec = importlib.util.spec_from_file_location("reboot_px4", PKG / "script/reboot_px4.py")
        reboot_px4 = importlib.util.module_from_spec(_spec)
        _spec.loader.exec_module(reboot_px4)
        import sys
        self.assertFalse(reboot_px4._accepted(SimpleNamespace(success=False, result=0)))
        self.assertFalse(reboot_px4._accepted(SimpleNamespace(success=True, result=2)))
        self.assertTrue(reboot_px4._accepted(SimpleNamespace(success=True, result=0)))
        link = Mock()
        hb = link.recv_match.return_value
        hb.autopilot = 12
        hb.get_srcComponent.return_value = 1
        hb.base_mode = 128
        mavutil = Mock()
        mavutil.mavlink.MAV_AUTOPILOT_PX4 = 12
        mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED = 128
        mavutil.mavlink_connection.return_value = link
        with patch.dict(sys.modules, {"pymavlink": SimpleNamespace(mavutil=mavutil)}), \
                patch.object(reboot_px4.subprocess, "run", return_value=SimpleNamespace(returncode=1)):
            with self.assertRaisesRegex(RuntimeError, "armed"):
                reboot_px4._reboot_via_serial("mock", 921600, False)
            link.mav.command_long_send.assert_not_called()
            link.close.assert_called_once()


class OdomGateTests(unittest.TestCase):
    def test_persistent_jump_and_outage(self):
        eye = np.eye(3)
        for pos, attitude in (([1, 0, 0], eye), ([0, 0, 0], np.diag([-1., -1., 1.]))):
            gate = OdomGate(ev_rate_hz=20.0)
            self.assertTrue(gate.accept_pose(np.zeros(3), eye, 1)[0])
            self.assertFalse(gate.should_process(1.02))
            self.assertTrue(gate.should_process(1.06))
            for t in (1.06, 1.16, 1.5, 2.1, 2.5):
                self.assertFalse(gate.accept_pose(np.array(pos), attitude, t, ground_at=t)[0])
            self.assertFalse(gate.accept_pose(np.array(pos), attitude, 4)[0])
            self.assertTrue(gate.accept_pose(np.zeros(3), eye, 4.1)[0])
            self.assertTrue(gate.accept_pose(np.array(pos), attitude, 6, ground_at=5.9)[0])

    def test_source_age_order_and_authorization_boundary(self):
        clock = InputClock(SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=20_000_000_000)))
        def sample(ns, barrier=0):
            sec, nanosec = divmod(ns, 10**9)
            stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
            return clock.sample("rc", SimpleNamespace(header=SimpleNamespace(stamp=stamp)), 0.5, barrier)

        for ns in (0, 5_000_000_000, 20_000_000_001):
            self.assertIsNone(sample(ns))
        self.assertIsNone(sample(19_900_000_000, 19_900_000_001))
        with patch("uav_system.common.time.monotonic", return_value=10):
            self.assertAlmostEqual(sample(19_900_000_000), 9.9)
        self.assertIsNone(sample(19_900_000_000))
        self.assertIsNone(sample(19_800_000_000))

    def test_exclusive_ownership_and_serial_alias(self):
        import os
        from tempfile import TemporaryDirectory

        with patch.dict(os.environ, ROS_DOMAIN_ID="74"):
            for role in ("mission", "terminal1", "odom_bridge"):
                with claim(role), self.assertRaises(RuntimeError):
                    claim(role)
                claim(role).close()
            with TemporaryDirectory() as folder:
                port = Path(folder) / "mock"
                port.touch()
                alias = Path(folder) / "alias"
                alias.symlink_to(port)
                with claim("serial", port), patch.dict(os.environ, ROS_DOMAIN_ID="75"):
                    with self.assertRaises(RuntimeError):
                        claim("serial", alias)
            with patch("uav_system.common.subprocess.run", return_value=SimpleNamespace(returncode=0)):
                with self.assertRaisesRegex(RuntimeError, "busy"):
                    claim_serial("serial:///dev/test_mock:921600")


class StructureAndConfigTests(unittest.TestCase):
    def test_workspace_layout(self):
        for forbidden in (WORKSPACE / "src", PKG / "uav_system", PKG / "msg", PKG / "scripts",
                          PKG / "mock_odom_node.py", PKG / "config/state_sources/mock.yaml"):
            self.assertFalse(forbidden.exists(), f"Unexpected path exists: {forbidden}")
        for required in (PKG / "mission_executor.py", PKG / "odom_bridge.py",
                         PKG / "launch/uav_system.launch.py", PKG / "launch/mission_executor.launch.py", PKG / "launch/record_flight.launch.py",
                         PKG / "mission/takeoff_hover_land.py", WORKSPACE / "perception/nokov/package.xml",
                         WORKSPACE / "perception/nokov/nokov_odometry_node.py"):
            self.assertTrue(required.is_file(), f"Missing required path: {required}")

    def test_all_python_parses(self):
        for root in (PKG, WORKSPACE / "perception/nokov"):
            for path in root.rglob("*.py"):
                ast.parse(path.read_text(encoding="utf-8"), filename=str(path))

    def test_state_source_and_mission_configs(self):
        for name in ("openvins", "nokov"):
            cfg = yaml.safe_load((PKG / f"config/state_sources/{name}.yaml").read_text(encoding="utf-8"))
            self.assertTrue(("launch" in cfg["source"]) ^ ("node" in cfg["source"]))
            OdometryAdapter(cfg)
        for name in ("propellerless_motor_check", "takeoff_hover_land", "figure_eight"):
            task, cfg, script = load_mission_from_yaml(PKG / f"config/mission/{name}.yaml")
            self.assertTrue(cfg["mission"].startswith("mission/"))
            self.assertTrue(Path(script).is_file())
            self.assertIsNotNone(task)


    def test_check_data_chain_table_rendering(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location("cdc", PKG / "script/check_data_chain.py")
        cdc = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cdc)
        rates = {
            "infra1": 30.0, "infra2": 30.0, "color": 28.0, "cam_imu": 200.0,
            "raw_odom": 200.0, "uav_odom": 28.5, "ev_out": 28.5,
            "state": 1.0, "ext": 5.0, "px4_imu": 50.0, "px4_local": 30.0, "est": 1.0, "rc": 0.0,
        }
        latest = {"state": {"connected": True, "armed": False, "mode": "AUTO.LOITER"}, "ext": 1, "est": (True, True, True, True), "uav_odom": (-0.1, 0.0, 0.0)}
        openvins_rows = cdc.evaluate_results("openvins", dict(rates, color=0.0), latest)
        nokov_rows = cdc.evaluate_results("nokov", dict(rates, raw_odom=98.0), latest)
        table, errs = cdc.render_table({"openvins": openvins_rows, "nokov": nokov_rows}, use_color=False)
        self.assertEqual(errs, 0)
        self.assertEqual(sum("att/vh/ph/vv=1/1/1/1" in line for line in table.splitlines()), 2)
        self.assertIn("OpenVINS", table)
        self.assertIn("ov_msckf/odomimu", table)
        self.assertIn("NOKOV", table)
        self.assertIn("nokov/odom", table)
        self.assertIn("98.0 Hz", table)
        self.assertIn("camera/color", table)
        self.assertIn("可选未出流", table)
        self.assertIn("✔ 正常", table)
        self.assertIn("⚠ 需检查", table)

        self.assertIn("检查轮次", table)
        self.assertIn("数据来源", table)
        prefixes_by_topic = {}
        for line in table.splitlines():
            parts = [part.strip() for part in line.split("|")]
            if len(parts) == 7:
                prefixes_by_topic.setdefault(parts[3], []).append(tuple(parts[:2]))
        self.assertEqual(prefixes_by_topic["camera/infra1"], [("OpenVINS", "D435i")])
        self.assertEqual(prefixes_by_topic["ov_msckf/odomimu"], [("OpenVINS", "OpenVINS")])
        self.assertEqual(prefixes_by_topic["nokov/odom"], [("NOKOV", "NOKOV")])
        self.assertEqual(
            prefixes_by_topic["mavros/odometry/out"],
            [("OpenVINS", "odom_bridge"), ("NOKOV", "odom_bridge")],
        )
        for topic in (
            "mavros/state (FCU)", "mavros/extended_state", "mavros/imu/data",
            "mavros/local_position/odom", "mavros/estimator_status", "mavros/rc/in",
        ):
            self.assertEqual(prefixes_by_topic[topic], [("OpenVINS", "PX4"), ("NOKOV", "PX4")])

        unsafe = dict(latest, state=dict(latest["state"], armed=True), ext=2)
        rows = cdc.evaluate_results("nokov", rates, unsafe)
        self.assertEqual(sum(row[-1] == cdc.STATUS_ERR for row in rows), 2)

        nokov_failed = cdc.evaluate_results("nokov", dict(rates, state=0.0, est=0.0), latest)
        table, errs = cdc.render_table({"openvins": openvins_rows, "nokov": nokov_failed}, use_color=False)
        self.assertEqual(errs, 2)
        self.assertIn("采样窗口无心跳", table)
        self.assertIn("采样窗口无 EKF2 数据", table)
        self.assertIn("ov_msckf/odomimu", table)


if __name__ == "__main__":
    unittest.main()
