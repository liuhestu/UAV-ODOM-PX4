"""Service boundary tests with no ROS 2 daemon, MAVROS2 or FCU connection."""
import importlib.util
import threading
import types
import unittest
from unittest.mock import patch
import yaml
from support import ROOT


class BackendTests(unittest.TestCase):
    def setUp(self):
        self.services = {}
        self.calls = []
        self.data = {}
        self.tick = None
        self.published = {}
        self.clock = 10.0
        self.thrust_scaling = 1.0
        self.fcu_url = "udp://:14540@127.0.0.1:14557"
        self.params = yaml.safe_load((ROOT / "config/system/px4.yaml").read_text())
        self.node_params = {
            "config_file": str(ROOT / "config/system/px4.yaml"),
            "output_enabled": True,
            "simulation_transport": False,
        }
        ns = types.SimpleNamespace
        logger = ns(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None, fatal=lambda *a: None)

        class FakeNode:
            def __init__(node, name):
                node.name = name

            def declare_parameter(node, name, default):
                return ns(value=self.node_params.get(name, default))

            def create_publisher(node, cls, topic, qos):
                return ns(
                    publish=lambda msg: self.published.setdefault(topic, []).append(msg),
                    get_subscription_count=lambda: 1,
                )

            def create_client(node, cls, srv_name, callback_group=None):
                return ns(srv_name=srv_name)

            def create_service(node, cls, srv_name, handler, callback_group=None):
                def wrapper(req):
                    res = ns(mode_sent=False, success=False, result=0)
                    return handler(req, res)
                self.services[srv_name] = wrapper

            def get_logger(node):
                return logger

            def destroy_node(node):
                pass

        def fake_call_service(client, req, timeout=2.0):
            if client.srv_name == "/mavros/setpoint_raw/get_parameters":
                val = self.thrust_scaling
                if val is None:
                    return ns(values=[ns(type=0)])
                return ns(values=[ns(type=3, double_value=val)])
            if client.srv_name == "/mavros/mavros_node/get_parameters":
                return ns(values=[ns(type=4, string_value=self.fcu_url)])
            self.calls.append((client.srv_name, req))
            return ns(success=True, result=0, mode_sent=True)

        rclpy_mod = types.ModuleType("rclpy")
        rclpy_mod.init = lambda **kwargs: None
        rclpy_mod.ok = lambda: False
        rclpy_mod.shutdown = lambda: None
        cb_mod = types.ModuleType("rclpy.callback_groups")
        cb_mod.ReentrantCallbackGroup = lambda: None
        node_mod = types.ModuleType("rclpy.node")
        node_mod.Node = FakeNode
        time_mod = types.ModuleType("rclpy.time")
        time_mod.Time = lambda: 0
        ament_mod = types.ModuleType("ament_index_python.packages")
        ament_mod.get_package_share_directory = lambda pkg: str(ROOT)

        class Box:
            lock = threading.RLock()
            def __init__(box, node):
                pass
            def subscribe(box, *args, **kwargs):
                pass
            def get(box, key, timeout):
                return self.data.get(key)

        runtime = types.ModuleType("uav_core.runtime")
        runtime.Inbox = Box
        runtime.QOS_BEST_EFFORT_LATEST = None
        runtime.QOS_ODOM_STREAM = None
        runtime.QOS_RELIABLE_LATEST = None
        runtime.ThrottleLogger = lambda log: ns(warn=lambda *a: None)
        runtime.call_service = fake_call_service
        runtime.extract_parameter_value = lambda pv: None if pv.type == 0 else (pv.double_value if pv.type == 3 else pv.string_value)
        runtime.now_msg = lambda node: ns(sec=0, nanosec=0)
        runtime.now_sec = lambda node: 0.0
        runtime.stamp_to_sec = lambda s: 0.0
        runtime.wall_loop = lambda node, rate, tick: setattr(self, "tick", tick)
        runtime.xyz = lambda v: [v.x, v.y, v.z]
        runtime.xyzw = lambda v: [v.x, v.y, v.z, v.w]

        modules = {
            "rclpy": rclpy_mod,
            "rclpy.callback_groups": cb_mod,
            "rclpy.node": node_mod,
            "rclpy.time": time_mod,
            "ament_index_python.packages": ament_mod,
            "uav_core.runtime": runtime,
        }
        for name, attrs in {
            "rcl_interfaces.srv": {"GetParameters": ns(Request=lambda **kw: ns(**kw))},
            "nav_msgs.msg": {"Odometry": ns},
            "geometry_msgs.msg": {"PoseStamped": ns},
            "std_msgs.msg": {"Bool": lambda **kw: kw["data"]},
            "mavros_msgs.msg": {"State": ns, "ExtendedState": ns, "AttitudeTarget": ns},
            "mavros_msgs.srv": {
                "SetMode": ns(Request=lambda **kw: ns(**kw)),
                "CommandBool": ns(Request=lambda **kw: ns(**kw)),
            },
            "uav_system.msg": {"SourceStatus": ns, "SystemStatus": ns},
        }.items():
            module = types.ModuleType(name)
            for k, v in attrs.items():
                setattr(module, k, v)
            modules[name] = module
        tf = types.ModuleType("tf2_ros")
        tf.Buffer = lambda: ns(can_transform=lambda *a: True)
        tf.TransformListener = lambda *a: None
        modules["tf2_ros"] = tf

        spec = importlib.util.spec_from_file_location("backend_under_test", ROOT / "src/control_backend/px4_backend.py")
        self.backend = importlib.util.module_from_spec(spec)
        with patch.dict("sys.modules", modules):
            spec.loader.exec_module(self.backend)
            self.backend.main()

        self.data.update(
            fcu=ns(connected=True, armed=False, mode="OFFBOARD"),
            extended=ns(landed_state=1),
            system=ns(arm_ready=True, backend_output_enabled=True, simulation_transport=False, simulated=False),
        )
        self.arm = self.services["/uav/backend/arming"]
        self.mode = self.services["/uav/backend/set_mode"]
        mode_handler = self.mode.__closure__[0].cell_contents
        values = dict(zip(mode_handler.__code__.co_freevars, (c.cell_contents for c in mode_handler.__closure__)))
        values["stream_start"][0] = 0
        values["last_stream"][0] = 10
        self._closure_values = values
        clock = patch.object(self.backend.time, "monotonic", lambda: self.clock)
        clock.start()
        self.addCleanup(clock.stop)

    def test_offboard_requires_fresh_on_ground(self):
        req = types.SimpleNamespace(custom_mode="OFFBOARD")
        for ext in (None, types.SimpleNamespace(landed_state=0), types.SimpleNamespace(landed_state=2)):
            self.data["extended"] = ext
            self.assertFalse(self.mode(req).mode_sent)
        self.assertEqual(self.calls, [])
        self.data["extended"] = types.SimpleNamespace(landed_state=1)
        self.assertTrue(self.mode(req).mode_sent)
        self.assertEqual(len(self.calls), 1)

    def test_already_armed_never_forwards_redundant_arm(self):
        self.data["fcu"].armed = True
        self.assertTrue(self.arm(types.SimpleNamespace(value=True)).success)
        self.assertEqual(self.calls, [])

    def test_arm_gates_and_airborne_disarm(self):
        req = types.SimpleNamespace(value=True)
        self.data["extended"] = None
        self.assertFalse(self.arm(req).success)
        self.data["extended"] = types.SimpleNamespace(landed_state=2)
        self.assertFalse(self.arm(req).success)
        self.assertFalse(self.arm(types.SimpleNamespace(value=False)).success)
        self.assertEqual(self.calls, [])
        self.data["extended"].landed_state = 1
        self.assertTrue(self.arm(req).success)
        self.assertTrue(self.arm(types.SimpleNamespace(value=False)).success)
        self.assertEqual(len(self.calls), 2)

    def test_output_disabled_denies_services(self):
        self._closure_values["p"]["output_enabled"] = False
        self.data["fcu"].armed = True
        self.assertFalse(self.arm(types.SimpleNamespace(value=True)).success)
        self.assertFalse(self.mode(types.SimpleNamespace(custom_mode="OFFBOARD")).mode_sent)
        self.assertEqual(self.calls, [])

    def attitude_command(self, thrust=0.1):
        ns = types.SimpleNamespace
        return ns(
            header=ns(frame_id="px4_local", stamp=ns(sec=0, nanosec=0)),
            type_mask=7,
            orientation=ns(x=0.0, y=0.0, z=0.0, w=1.0),
            body_rate=ns(x=0.0, y=0.0, z=0.0),
            thrust=thrust,
        )

    def test_attitude_forwarding_cap_mask_and_exclusive_stream(self):
        self.data["fcu"].armed = True
        command = self.attitude_command()
        self.data["attitude"] = command
        self.tick()
        output = self.published["/mavros/setpoint_raw/attitude"][-1]
        self.assertEqual(output.thrust, 0.1)
        self.assertEqual(output.type_mask, 7)
        self.assertEqual(output.header.frame_id, "map")
        self.assertNotIn("/mavros/setpoint_position/local", self.published)
        count = len(self.published["/mavros/setpoint_raw/attitude"])
        for field, value in (("thrust", 0.31), ("thrust", float("nan")), ("type_mask", 128)):
            cmd = self.attitude_command()
            setattr(cmd, field, value)
            self.data["attitude"] = cmd
            self.tick()
            self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), count)
        self.data["attitude"] = self.attitude_command()
        self.data["command"] = object()
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), count)
        self.assertFalse(self.mode(types.SimpleNamespace(custom_mode="OFFBOARD")).mode_sent)

    def test_attitude_prearm_takeover_scaling_and_health_gates(self):
        self.data["attitude"] = self.attitude_command(0.0)
        self.data["fcu"].mode = "MANUAL"
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self.data["attitude"] = self.attitude_command(0.1)
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self.data["fcu"].armed = True
        self.data["fcu"].mode = "OFFBOARD"
        self.data["system"].arm_ready = False
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self.data["system"].arm_ready = True
        for scaling in (None, 0.0, 2.0, float("nan")):
            self.thrust_scaling = scaling
            self.clock += 5.0
            self.tick()
            self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)

    def test_bad_quaternion_and_body_rate_never_forward(self):
        self.data["fcu"].armed = True
        for kind in ("zero", "nonunit", "nan", "rate"):
            command = self.attitude_command()
            if kind == "zero":
                command.orientation.w = 0
            if kind == "nonunit":
                command.orientation.w = 2
            if kind == "nan":
                command.orientation.x = float("nan")
            if kind == "rate":
                command.body_rate.x = 0.1
            self.data["attitude"] = command
            self.tick()
        self.assertNotIn("/mavros/setpoint_raw/attitude", self.published)

    def test_only_zero_thrust_cleanup_can_bypass_lost_readiness(self):
        self.data["fcu"].armed = True
        self.data["system"].arm_ready = False
        self.data["attitude"] = self.attitude_command(0.0)
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self.data["attitude"] = self.attitude_command(0.01)
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self.data["fcu"].mode = "MANUAL"
        self.data["attitude"] = self.attitude_command(0.0)
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
        self._closure_values["p"]["output_enabled"] = False
        self.data["fcu"].mode = "OFFBOARD"
        self.tick()
        self.assertEqual(len(self.published["/mavros/setpoint_raw/attitude"]), 1)
