import importlib.util
import types
import unittest
from unittest.mock import patch
from support import ROOT


class FakeStamp:
    def __init__(self, value):
        self.sec = int(value)
        self.nanosec = int(round((value - int(value)) * 1e9))


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.clock = 10.0
        self.wall = 100.0
        ns = types.SimpleNamespace
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_mod.ok = lambda: True
        exec_mod = types.ModuleType("rclpy.executors")
        exec_mod.MultiThreadedExecutor = object
        qos_mod = types.ModuleType("rclpy.qos")
        qos_mod.HistoryPolicy = ns(KEEP_LAST=1)
        qos_mod.ReliabilityPolicy = ns(RELIABLE=1, BEST_EFFORT=2)
        qos_mod.QoSProfile = lambda **kwargs: ns(**kwargs)
        spec = importlib.util.spec_from_file_location("watchdog_runtime", ROOT / "src/support/uav_core/runtime.py")
        self.module = importlib.util.module_from_spec(spec)
        with patch.dict("sys.modules", {"rclpy": rclpy_mod, "rclpy.executors": exec_mod, "rclpy.qos": qos_mod}):
            spec.loader.exec_module(self.module)
        fake_node = ns(get_clock=lambda: ns(now=lambda: ns(to_msg=lambda: FakeStamp(self.clock))))
        self.box = self.module.Inbox(fake_node)
        self.msg = ns(header=ns(stamp=FakeStamp(10.0)))
        self.box.data["data"] = (self.msg, 100.0)
        self.mock = patch.object(self.module.time, "monotonic", side_effect=lambda: self.wall)
        self.mock.start()
        self.addCleanup(self.mock.stop)

    def test_fresh_data(self):
        self.assertIs(self.box.get("data", 0.5), self.msg)

    def test_wall_timeout_when_ros_clock_pauses(self):
        self.wall = 101.0
        self.assertIsNone(self.box.get("data", 0.5))

    def test_old_measurement_with_recent_receipt(self):
        self.clock = 11.0
        self.assertIsNone(self.box.get("data", 0.5))

    def test_clock_regression_and_zero_stamp(self):
        self.clock = 9.0
        self.assertIsNone(self.box.get("data", 0.5))
        self.clock = 10.0
        self.msg.header.stamp = FakeStamp(0)
        self.assertIsNone(self.box.get("data", 0.5))

    def test_unseen_data(self):
        self.assertIsNone(self.box.get("missing", 0.5))
