"""Unit tests for ROS 2 nokov_odometry pure transform math and config contract."""
import importlib.util
import math
import types
import unittest
from unittest.mock import patch
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent
import yaml


def _load_nokov_module():
    ns = types.SimpleNamespace
    rclpy_mod = types.ModuleType("rclpy")
    node_mod = types.ModuleType("rclpy.node")
    node_mod.Node = object
    qos_mod = types.ModuleType("rclpy.qos")
    qos_mod.HistoryPolicy = ns(KEEP_LAST=1)
    qos_mod.ReliabilityPolicy = ns(RELIABLE=1)
    qos_mod.QoSProfile = lambda **kw: ns(**kw)
    nav_mod = types.ModuleType("nav_msgs.msg")
    nav_mod.Odometry = object
    spec = importlib.util.spec_from_file_location(
        "nokov_odometry_node_under_test",
        WORKSPACE / "perception/nokov/nokov_odometry_node.py",
    )
    mod = importlib.util.module_from_spec(spec)
    with patch.dict("sys.modules", {
        "rclpy": rclpy_mod,
        "rclpy.node": node_mod,
        "rclpy.qos": qos_mod,
        "nav_msgs.msg": nav_mod,
    }):
        spec.loader.exec_module(mod)
    return mod


class NokovOdometryTests(unittest.TestCase):
    def setUp(self):
        self.mod = _load_nokov_module()

    def test_axis_map_right_handed_and_rejects_left_handed(self):
        eye = self.mod.parse_axis_map(["x", "y", "z"])
        self.assertEqual(eye, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        yup_to_zup = self.mod.parse_axis_map(["x", "-z", "y"])
        self.assertGreater(self.mod._determinant(yup_to_zup), 0.5)
        for bad in (["x", "y", "-z"], ["x", "x", "z"], ["x", "y"]):
            with self.assertRaises(ValueError):
                self.mod.parse_axis_map(bad)

    def test_transform_pose_converts_mm_to_m_and_rejects_bad_quat(self):
        world = self.mod.parse_axis_map(["x", "-z", "y"])
        res = self.mod.transform_pose(world, (1000.0, 2000.0, 3000.0), (0.0, 0.0, 0.0, 1.0))
        self.assertIsNotNone(res)
        pos, _, quat = res
        self.assertEqual(pos, [1.0, -3.0, 2.0])
        self.assertAlmostEqual(sum(v * v for v in quat), 1.0, places=6)
        self.assertIsNone(self.mod.transform_pose(world, (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 0.0)))
        self.assertIsNone(self.mod.transform_pose(world, (float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
        # NOKOV lost-tracking sentinel (9999999.0 mm / 9999999.0 quat)
        self.assertIsNone(self.mod.transform_pose(world, (9999999.0, 9999999.0, 9999999.0), (9999999.0, 9999999.0, 9999999.0, 1.0)))
        self.assertIsNone(self.mod.transform_pose(world, (9999999.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
        self.assertIsNone(self.mod.transform_pose(world, (1000.0, 0.0, 0.0), (9999999.0, 0.0, 0.0, 1.0)))

    def test_rotation_vector_body_rate(self):
        r0 = self.mod.quaternion_to_matrix([0.0, 0.0, 0.0, 1.0])
        half = 0.25 / 2.0
        r1 = self.mod.quaternion_to_matrix([0.0, 0.0, math.sin(half), math.cos(half)])
        omega = self.mod.rotation_vector(r0, r1, 0.5)
        self.assertAlmostEqual(omega[0], 0.0, places=5)
        self.assertAlmostEqual(omega[1], 0.0, places=5)
        self.assertAlmostEqual(omega[2], 0.5, places=5)

    def test_nokov_source_config_is_minimal_and_uncalibrated(self):
        cfg = yaml.safe_load((ROOT / "config/state_sources/nokov.yaml").read_text(encoding="utf-8"))
        node = cfg["source"]["node"]
        self.assertEqual(node["package"], "nokov_odometry")
        self.assertEqual(node["executable"], "nokov_odometry_node")
        self.assertEqual(set(node["params"]), {"server_ip", "rigid_body_name", "world_axis_map"})
        self.assertEqual(node["params"]["rigid_body_name"], "uav_jetson")
        self.assertEqual(cfg["input"]["topic"], "/nokov/odom")
        self.assertEqual(cfg["input"]["linear_velocity_frame"], "body")
        self.assertFalse(cfg["extrinsic"]["calibrated"])
        self.assertFalse(cfg["world_alignment"]["verified"])
