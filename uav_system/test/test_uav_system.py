"""Unified unit tests for uav_system: geometry, mission runner, configs, and layout."""
import ast
import math
import unittest
from pathlib import Path
import numpy as np
import yaml

from uav_system.geometry import OdometryAdapter, covariance, quaternion, rotation, yaw_from_quaternion
from uav_system.mission_executor import MissionRunner, ON_GROUND, load_mission_from_yaml
from uav_system.odom_bridge import OdomGate

PKG = Path(__file__).resolve().parents[1]
WORKSPACE = PKG.parent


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
        act = runner.tick(0.0, True, False, "AUTO.LOITER", ON_GROUND, origin)
        self.assertEqual(act.state, "WAIT_FCU")
        act = runner.tick(1.6, True, False, "AUTO.LOITER", ON_GROUND, origin)
        self.assertEqual(act.state, "PRESTREAM")
        self.assertEqual(act.target, origin)
        act = runner.tick(3.7, True, False, "AUTO.LOITER", ON_GROUND, origin)
        self.assertEqual(act.state, "WAIT_OFFBOARD")
        self.assertEqual(act.request_mode, "OFFBOARD")
        act = runner.tick(4.0, True, False, "OFFBOARD", ON_GROUND, origin)
        self.assertEqual(act.state, "WAIT_ARM")
        act = runner.tick(4.1, True, False, "OFFBOARD", ON_GROUND, origin)
        self.assertTrue(act.request_arm)
        return runner.tick(4.5, True, True, "OFFBOARD", ON_GROUND, origin)

    def test_propellerless_motor_check_full_lifecycle(self):
        task, _, script = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
        self.assertTrue(script.endswith("mission/propellerless_motor_check.py"))
        runner = MissionRunner(task, auto_arm=True)
        self.assertEqual(self._advance_to_active(runner).state, "LINK_TEST")
        self.assertEqual(runner.tick(14.0, True, True, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2)).state, "LINK_TEST")
        act = runner.tick(14.6, True, True, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2))
        self.assertEqual(act.state, "WAIT_LAND")
        self.assertEqual(act.request_mode, "AUTO.LAND")
        self.assertEqual(runner.tick(15.2, True, False, "AUTO.LAND", ON_GROUND, (0.0, 0.0, 0.0, 0.2)).state, "DONE")

    def test_takeoff_hover_land_lifecycle(self):
        task, cfg, script = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        self.assertTrue(script.endswith("mission/takeoff_hover_land.py"))
        runner = MissionRunner(task, auto_arm=True)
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
            runner = MissionRunner(task, auto_arm=True)
            self._advance_to_active(runner)
            act = runner.tick(6.0, conn, conn, mode, ON_GROUND, (0.0, 0.0, 0.0, 0.2) if conn else None)
            self.assertEqual(act.state, "ABORTED")
            self.assertIsNone(act.target)
            act2 = runner.tick(7.0, True, False, "OFFBOARD", ON_GROUND, (0.0, 0.0, 0.0, 0.2))
            self.assertEqual(act2.state, "ABORTED")
            self.assertIsNone(act2.request_arm)
            self.assertIsNone(act2.request_mode)


    def test_retries_mode_requests_and_aborts_on_landing_takeover(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/propellerless_motor_check.yaml")
        runner = MissionRunner(task, auto_arm=True, retry_period=1.0)
        origin = (0.0, 0.0, 0.0, 0.0)
        runner.tick(0.0, True, False, "AUTO.LOITER", ON_GROUND, origin)
        runner.tick(1.6, True, False, "AUTO.LOITER", ON_GROUND, origin)
        act1 = runner.tick(3.7, True, False, "AUTO.LOITER", ON_GROUND, origin)
        self.assertEqual(act1.request_mode, "OFFBOARD")
        # Not due yet at +0.4s, retried at +1.1s
        self.assertIsNone(runner.tick(4.1, True, False, "AUTO.LOITER", ON_GROUND, origin).request_mode)
        self.assertEqual(runner.tick(4.8, True, False, "AUTO.LOITER", ON_GROUND, origin).request_mode, "OFFBOARD")
        # Confirm OFFBOARD & ARM -> ACTIVE -> WAIT_LAND
        runner.tick(5.0, True, False, "OFFBOARD", ON_GROUND, origin)
        runner.tick(5.1, True, True, "OFFBOARD", ON_GROUND, origin)
        act_land = runner.tick(16.0, True, True, "OFFBOARD", ON_GROUND, origin)
        self.assertEqual(act_land.state, "WAIT_LAND")
        self.assertEqual(act_land.request_mode, "AUTO.LAND")
        # While AUTO.LAND not yet acked, setpoint continues and AUTO.LAND retries
        act_retry = runner.tick(17.1, True, True, "OFFBOARD", ON_GROUND, origin)
        self.assertIsNotNone(act_retry.target)
        self.assertEqual(act_retry.request_mode, "AUTO.LAND")
        # Once AUTO.LAND confirmed, setpoint stops; pilot takeover aborts immediately
        act_ack = runner.tick(17.5, True, True, "AUTO.LAND", 2, origin)
        self.assertIsNone(act_ack.target)
        act_takeover = runner.tick(18.0, True, True, "STABILIZED", 2, origin)
        self.assertEqual(act_takeover.state, "ABORTED")

    def test_takeoff_horizontal_deviation_triggers_land(self):
        task, _, _ = load_mission_from_yaml(PKG / "config/mission/takeoff_hover_land.yaml")
        runner = MissionRunner(task, auto_arm=True)
        self._advance_to_active(runner, origin=(0.0, 0.0, 0.0, 0.0))
        act = runner.tick(6.0, True, True, "OFFBOARD", 2, (2.5, 0.0, 0.3, 0.0))
        self.assertEqual(act.state, "WAIT_LAND")
        self.assertEqual(act.request_mode, "AUTO.LAND")
        self.assertIn("horizontal deviation", act.detail)


class OdomGateTests(unittest.TestCase):
    def test_rate_limit_jump_recovery_and_stamp_guard(self):
        gate = OdomGate(ev_rate_hz=20.0, max_pos_step=0.5, max_speed=5.0, stale_reset_seconds=1.0)
        eye = np.eye(3)
        self.assertTrue(gate.should_process(1.00))
        ok, _ = gate.accept_pose(np.array([0.0, 0.0, 0.0]), eye, 1_000_000_000, 1.00)
        self.assertTrue(ok)
        # Rate-limited before 50ms
        self.assertFalse(gate.should_process(1.02))
        self.assertTrue(gate.should_process(1.06))
        # Backwards timestamp rejected
        ok_s, _ = gate.check_stamp(900_000_000, 1.06)
        self.assertFalse(ok_s)
        # Sudden 2m glitch over 60ms rejected
        ok_j, _ = gate.accept_pose(np.array([2.0, 0.0, 0.0]), eye, 1_060_000_000, 1.06)
        self.assertFalse(ok_j)
        # After >1.0s outage, bridge re-anchors instead of deadlocking forever
        ok_r, note = gate.accept_pose(np.array([2.0, 0.0, 0.0]), eye, 2_500_000_000, 2.50)
        self.assertTrue(ok_r)
        self.assertIn("re-anchored", note)


class StructureAndConfigTests(unittest.TestCase):
    def test_workspace_layout(self):
        for forbidden in (WORKSPACE / "src", PKG / "uav_system", PKG / "msg", PKG / "scripts",
                          PKG / "mock_odom_node.py", PKG / "config/state_sources/mock.yaml"):
            self.assertFalse(forbidden.exists(), f"Unexpected path exists: {forbidden}")
        for required in (PKG / "launch/uav_system.launch.py", PKG / "launch/mission_executor.launch.py", PKG / "launch/record_flight.launch.py",
                         PKG / "mission/takeoff_hover_land.py", WORKSPACE / "perception/nokov/package.xml"):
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
        for name in ("propellerless_motor_check", "takeoff_hover_land"):
            task, cfg, script = load_mission_from_yaml(PKG / f"config/mission/{name}.yaml")
            self.assertTrue(cfg["mission"].startswith("mission/"))
            self.assertTrue(Path(script).is_file())
            self.assertIsNotNone(task)


if __name__ == "__main__":
    unittest.main()
