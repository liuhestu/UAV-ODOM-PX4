"""Executor watchdog/jump checks with isolated in-memory ROS 2 substitutes."""
import importlib.util
import threading
import types
import unittest
from unittest.mock import patch
from support import ROOT, executor_config, load_fixture_task, takeoff_task
from mission_executor.execution import ExecutionController as Mission


class ExecutorRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = executor_config()
        self.cfg['auto_arm'] = True
        self.m = Mission(self.cfg, takeoff_task())
        self.m.session = 's'
        self.m.preparation_mode = 'OFFBOARD'
        self.m.hold = (0, 0, 0, 0)
        self.m.target = self.m.hold
        self.clock = 0.0
        self.tick = None
        self.commands = []
        self.attitudes = []
        self.states = []
        self.threads = []
        self.callbacks = {}
        self.service_calls = []
        self.info_logs = []
        ns = types.SimpleNamespace
        self.data = {
            'system': ns(ready=True, arm_ready=True, source_session_id='s', reasons=[]),
            'fcu': ns(connected=True, armed=True, mode='OFFBOARD'),
            'extended': ns(landed_state=1),
            'local': ns(pose=ns(pose=ns(position=ns(x=0.0, y=0.0, z=0.0),
                                        orientation=ns(x=0.0, y=0.0, z=0.0, w=1.0)))),
        }
        logger = ns(
            info=lambda message: self.info_logs.append(message),
            warn=lambda message: None,
            error=lambda message: None,
        )

        class FakeNode:
            def create_subscription(node, cls, topic, callback, qos, callback_group=None):
                self.callbacks[topic] = callback
            def create_publisher(node, cls, topic, qos):
                return ns(publish=lambda msg: self.commands.append(msg) if topic == '/uav/command/trajectory'
                          else self.attitudes.append(msg) if topic == '/uav/command/attitude'
                          else self.states.append(msg) if topic == '/uav/mission_executor/state' else None)
            def create_client(node, cls, srv_name, callback_group=None):
                return ns(srv_name=srv_name)
            def get_logger(node):
                return logger

        def fake_call_service(client, req, timeout=2.0):
            self.service_calls.append((client.srv_name, vars(req)))
            return ns(mode_sent=True, success=True)

        rclpy_mod = types.ModuleType('rclpy')
        rclpy_mod.init = lambda **kw: None
        rclpy_mod.ok = lambda: False
        rclpy_mod.shutdown = lambda: None
        cb_mod = types.ModuleType('rclpy.callback_groups')
        cb_mod.ReentrantCallbackGroup = lambda: None
        node_mod = types.ModuleType('rclpy.node')
        node_mod.Node = FakeNode
        ament_mod = types.ModuleType('ament_index_python.packages')
        ament_mod.get_package_share_directory = lambda pkg: str(ROOT)

        class Box:
            lock = threading.RLock()
            def __init__(box, node):
                box.data = {}
                self.box = box
            def subscribe(box, *args, **kwargs):
                pass
            def get(box, key, timeout):
                if key == 'status':
                    return self.data.get('system')
                return self.data.get(key)

        runtime = types.ModuleType('uav_core.runtime')
        runtime.Inbox = Box
        runtime.QOS_BEST_EFFORT_LATEST = None
        runtime.QOS_RELIABLE_LATEST = None
        runtime.QOS_MAVLINK_STREAM = None
        runtime.call_service = fake_call_service
        runtime.now_msg = lambda node: ns(sec=0, nanosec=0)
        runtime.xyz = lambda value: [value.x, value.y, value.z]
        runtime.xyzw = lambda value: [value.x, value.y, value.z, value.w]
        runtime.assign = lambda obj, values: [setattr(obj, key, value) for key, value in zip(('x', 'y', 'z', 'w'), values)]
        runtime.wall_loop = lambda node, rate, tick: setattr(self, 'tick', tick)

        modules = {
            'rclpy': rclpy_mod,
            'rclpy.callback_groups': cb_mod,
            'rclpy.node': node_mod,
            'ament_index_python.packages': ament_mod,
            'uav_core.runtime': runtime,
        }
        def pose():
            return ns(header=ns(), pose=ns(position=ns(), orientation=ns()))
        for name, attrs in {
            'geometry_msgs.msg': {'PoseStamped': pose},
            'nav_msgs.msg': {'Odometry': ns},
            'std_msgs.msg': {'String': lambda **kw: kw['data']},
            'mavros_msgs.msg': {
                'State': ns, 'ExtendedState': ns, 'Mavlink': ns(FRAMING_OK=1),
                'AttitudeTarget': lambda: ns(header=ns(), orientation=ns(), body_rate=ns()),
            },
            'mavros_msgs.srv': {
                'SetMode': ns(Request=lambda **kw: ns(**kw)),
                'CommandBool': ns(Request=lambda **kw: ns(**kw)),
            },
            'uav_system.msg': {'SystemStatus': ns},
        }.items():
            module = types.ModuleType(name)
            for key, value in attrs.items():
                setattr(module, key, value)
            modules[name] = module

        spec = importlib.util.spec_from_file_location('executor_under_test', ROOT / 'src/mission_executor/mission_executor_node.py')
        self.module = importlib.util.module_from_spec(spec)
        with patch.dict('sys.modules', modules):
            spec.loader.exec_module(self.module)
        self.module.ExecutionController = lambda cfg, task: self.m
        self.module.run(FakeNode(), self.cfg, takeoff_task())
        clock = patch.object(self.module.time, 'monotonic', lambda: self.clock)
        clock.start()
        self.addCleanup(clock.stop)
        worker = patch.object(self.module.threading, 'Thread', lambda **kwargs: ns(start=lambda: self.threads.append(kwargs)))
        worker.start()
        self.addCleanup(worker.stop)

    def preparation_jump(self, phase):
        self.cfg['auto_arm']=False
        self.m.enter(phase,0)
        self.data['fcu'].armed=False
        if phase=='WAIT_OFFBOARD':
            self.data['fcu'].mode='POSCTL';self.m.preparation_mode='POSCTL'
        self.tick();self.data['local'].pose.pose.position.x=2
        self.clock=.1;self.tick()
        self.assertEqual(self.m.state,'ABORTED')
        self.assertEqual(self.threads,[])
        self.assertEqual(len(self.commands),1)

    def test_prestream_jump_stops_without_land_request(self):
        self.preparation_jump('PRESTREAM')

    def test_wait_offboard_jump_stops_without_land_request(self):
        self.preparation_jump('WAIT_OFFBOARD')

    def test_wait_arm_jump_stops_without_land_request(self):
        self.preparation_jump('WAIT_ARM')

    def test_flight_jump_requests_land_once(self):
        self.m.task.start(0,self.m.hold);self.m.enter('TAKEOFF',0);self.m.is_active=True;self.data['extended'].landed_state=2
        self.tick();self.data['local'].pose.pose.position.x=2
        self.clock=.1;self.tick()
        self.assertEqual(self.m.state,'ABORT_LAND_MODE');self.assertEqual(len(self.threads),1)
        self.clock=.2;self.tick();self.assertEqual(len(self.threads),1)

    def test_stuck_service_watchdog_latches(self):
        self.m.enter('PRESTREAM',0);self.data['fcu'].mode='POSCTL';self.m.preparation_mode='POSCTL'
        self.clock=3;self.tick();self.assertEqual(len(self.threads),1)
        self.clock=12;self.tick()
        self.assertEqual(self.m.state,'ABORTED');self.assertIn('service timeout',self.m.reason)
        count=len(self.commands)
        self.data['fcu'].mode='OFFBOARD';self.clock=13;self.tick()
        self.assertEqual(len(self.commands),count);self.assertEqual(len(self.threads),1)

    def test_nonfinite_local_stops_preparation(self):
        self.m.enter('PRESTREAM',0)
        self.data['local'].pose.pose.position.z=float('nan');self.tick()
        self.assertEqual(self.m.state,'ABORTED');self.assertEqual(self.commands,[])

    def assert_terminal_result(self, state, expected):
        self.m.enter(state,0)
        for i in range(5):
            self.clock=i*.1
            self.tick()
        self.assertEqual([line for line in self.info_logs if line.startswith('MISSION ')],[expected])
        self.assertEqual(self.commands,[])
        self.assertEqual(self.threads,[])

    def test_done_reports_success_once(self):
        self.assert_terminal_result('DONE','MISSION SUCCESSFUL')

    def test_aborted_reports_failure_once(self):
        self.assert_terminal_result('ABORTED','MISSION FAILED')

    def test_blocked_reports_failure_once(self):
        self.assert_terminal_result('BLOCKED','MISSION FAILED')

    def test_taken_over_reports_failure_once(self):
        self.assert_terminal_result('TAKEN_OVER','MISSION FAILED')

    def test_wait_system_reports_latched_fault_without_flight_requests(self):
        self.data['fcu'].armed=False
        self.data['system'].ready=False
        self.data['system'].arm_ready=False
        self.data['system'].reasons=['reset fault: PX4 estimator reset; restart system']
        self.tick()
        self.assertIn(self.data['system'].reasons[0],self.states[-1])
        self.assertEqual(self.m.state,'WAIT_SYSTEM')
        self.assertEqual(self.commands,[])
        self.assertEqual(self.threads,[])

    def test_disconnect_between_ticks_latches_and_cancels_waiting_service(self):
        self.m.enter('PRESTREAM',0);self.data['fcu'].armed=False
        self.clock=3;self.tick();self.assertEqual(len(self.threads),1)
        callback=self.callbacks['/mavros/state']
        callback(types.SimpleNamespace(connected=True))
        callback(types.SimpleNamespace(connected=False))
        callback(types.SimpleNamespace(connected=True))
        self.threads[0]['target']()
        self.assertEqual(self.service_calls,[])
        self.clock=4;self.tick()
        self.assertEqual(self.m.state,'ABORTED')
        count=len(self.commands);self.clock=20;self.tick()
        self.assertEqual(len(self.commands),count)

    def test_boot_rollback_without_connection_loss_stops_task(self):
        import struct
        callback=self.callbacks['/uas1/mavlink_source']
        for boot_ms in (100000,100):
            payload=struct.pack('<I',boot_ms).ljust(8,b'\0')
            callback(types.SimpleNamespace(framing_status=1,msgid=32,sysid=1,compid=1,
                                            len=4,payload64=[struct.unpack('<Q',payload)[0]]))
        self.m.task.start(0,self.m.hold);self.m.enter('TAKEOFF',0);self.m.is_active=True;self.tick()
        self.assertEqual(self.m.state,'ABORTED')
        self.assertEqual(self.commands,[]);self.assertEqual(self.threads,[])

    def test_existing_offboard_requires_a_request_and_post_request_heartbeat(self):
        self.data['fcu'].armed=False
        self.box.data['fcu']=(self.data['fcu'],0)
        self.m.enter('PRESTREAM',0)
        self.clock=3;self.tick();self.threads[0]['target']()
        self.assertEqual(self.service_calls[0][1]['custom_mode'],'OFFBOARD')
        self.clock=3.1;self.tick()
        self.assertEqual(self.m.state,'WAIT_OFFBOARD')
        self.assertEqual(len(self.threads),1)
        self.box.data['fcu']=(self.data['fcu'],3.2)
        self.clock=3.2;self.tick()
        self.assertEqual(self.m.state,'WAIT_ARM')
        self.assertEqual(len(self.threads),2)
        self.threads[1]['target']()
        self.assertEqual(self.service_calls[1][1],{'value':True})

    def test_waiting_arm_service_is_canceled_after_boot_reset(self):
        import struct
        self.data['fcu'].armed=False
        self.m.offboard_requested=True;self.m.enter('WAIT_ARM',0)
        self.tick();self.assertEqual(len(self.threads),1)
        callback=self.callbacks['/uas1/mavlink_source']
        for boot_ms in (100000,100):
            payload=struct.pack('<I',boot_ms).ljust(8,b'\0')
            callback(types.SimpleNamespace(framing_status=1,msgid=32,sysid=1,compid=1,
                                            len=4,payload64=[struct.unpack('<Q',payload)[0]]))
        self.threads[0]['target']()
        self.assertEqual(self.service_calls,[])
        self.clock=1;self.tick();self.assertEqual(self.m.state,'ABORTED')

    def test_generic_plugin_phase_jump_uses_active_fault_landing(self):
        self.m.task.start(0,self.m.hold)
        self.m.enter('CUSTOM',0);self.m.is_active=True
        self.tick();self.data['local'].pose.pose.position.x=2
        self.clock=.1;self.tick()
        self.assertEqual(self.m.state,'ABORT_LAND_MODE')
        self.assertEqual(len(self.threads),1)

    def test_arm_worker_does_not_forward_after_actual_early_arm(self):
        self.data['fcu'].armed=False
        self.m.offboard_requested=True;self.m.enter('WAIT_ARM',0)
        self.tick();self.assertEqual(len(self.threads),1)
        self.data['fcu'].armed=True
        self.threads[0]['target']()
        self.assertEqual(self.service_calls,[])

    def test_attitude_task_uses_one_stream_with_zero_thrust_before_arm(self):
        loaded=load_fixture_task('rig_attitude_hold')
        self.m.task=loaded.task;self.m.command_kind='attitude'
        self.m.enter('PRESTREAM',0);self.data['fcu'].armed=False
        self.tick()
        self.assertEqual(self.commands,[]);self.assertEqual(self.attitudes[-1].thrust,0.)
        self.m.offboard_requested=True;self.m.enter('WAIT_ARM',0)
        self.data['fcu'].armed=True;self.clock=1;self.tick()
        self.assertEqual(self.attitudes[-1].thrust,0.)
        self.assertEqual(self.m.state,'RIG_RAMP_UP')
        self.clock=2;self.tick()
        self.assertAlmostEqual(self.attitudes[-1].thrust,.1/3)
        self.assertEqual(self.attitudes[-1].type_mask,7)
        self.assertEqual(self.commands,[])
        self.data['fcu'].mode='MANUAL';self.tick()
        count=len(self.attitudes);self.clock=3;self.tick()
        self.assertEqual(len(self.attitudes),count)
        self.assertEqual(self.m.state,'TAKEN_OVER')
