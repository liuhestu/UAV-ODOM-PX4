"""Shared ROS 2 helpers. Watchdogs run on wall time even if /clock stops."""
import signal
import threading
import time
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

QOS_RELIABLE_LATEST = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
)
QOS_BEST_EFFORT_LATEST = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
QOS_ODOM_STREAM = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=32,
    reliability=ReliabilityPolicy.RELIABLE,
)
QOS_MAVLINK_STREAM = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
QOS_MAVLINK_TX = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)


def stamp_to_sec(stamp):
    if hasattr(stamp, "to_sec"):
        return float(stamp.to_sec())
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def now_msg(node):
    return node.get_clock().now().to_msg()


def now_sec(node):
    return stamp_to_sec(now_msg(node))


def call_service(client, request, timeout=2.0):
    if not client.wait_for_service(timeout_sec=min(1.0, timeout)):
        raise RuntimeError(f"service unavailable: {client.srv_name}")
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout=timeout):
        raise RuntimeError(f"service timeout: {client.srv_name}")
    exc = future.exception()
    if exc is not None:
        raise RuntimeError(f"service error ({client.srv_name}): {exc}") from exc
    return future.result()


def extract_parameter_value(param_value):
    # rcl_interfaces/msg/ParameterType constants:
    # 0=NOT_SET, 1=BOOL, 2=INTEGER, 3=DOUBLE, 4=STRING
    ptype = int(param_value.type)
    if ptype == 0:
        return None
    if ptype == 1:
        return bool(param_value.bool_value)
    if ptype == 2:
        return int(param_value.integer_value)
    if ptype == 3:
        return float(param_value.double_value)
    if ptype == 4:
        return str(param_value.string_value)
    return None


class ThrottleLogger:
    def __init__(self, logger):
        self._logger = logger
        self._last = {}

    def warn(self, key, period, message):
        now = time.monotonic()
        if now - self._last.get(key, -1e9) >= period:
            self._last[key] = now
            self._logger.warn(message)


def wall_loop(node, hz, tick, threads=4):
    """Run tick() on monotonic wall time while rclpy spins callbacks."""
    stop = threading.Event()
    if threading.current_thread() is threading.main_thread():
        def _on_sigterm(_signum, _frame):
            stop.set()
            if rclpy.ok():
                rclpy.shutdown()
        signal.signal(signal.SIGTERM, _on_sigterm)

    def run():
        period = 1.0 / hz
        while rclpy.ok() and not stop.is_set():
            start = time.monotonic()
            try:
                tick()
            except Exception as exc:
                node.get_logger().fatal(f"watchdog failed: {exc}")
                if rclpy.ok():
                    rclpy.shutdown()
                return
            remaining = period - (time.monotonic() - start)
            stop.wait(max(0.001, remaining))

    worker = threading.Thread(target=run, daemon=True)
    worker.start()
    executor = MultiThreadedExecutor(num_threads=threads)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, Exception):
        if rclpy.ok():
            raise
    finally:
        stop.set()
        worker.join(timeout=1.0)
        executor.remove_node(node)
        executor.shutdown()


class Inbox:
    def __init__(self, node):
        self.node = node
        self.data = {}
        self.lock = threading.RLock()
        self._subs = []

    def subscribe(self, topic, cls, key, qos=QOS_BEST_EFFORT_LATEST):
        def cb(msg):
            with self.lock:
                self.data[key] = (msg, time.monotonic())
        sub = self.node.create_subscription(cls, topic, cb, qos)
        self._subs.append(sub)
        return sub

    def get(self, key, timeout):
        item = self.data.get(key)
        if item and 0 <= time.monotonic() - item[1] <= timeout:
            msg = item[0]
            if hasattr(msg, "header"):
                stamp_s = stamp_to_sec(msg.header.stamp)
                age = now_sec(self.node) - stamp_s
                if stamp_s <= 0 or not -0.05 <= age <= timeout:
                    return None
            return msg
        return None


def xyz(v):
    return [v.x, v.y, v.z]


def xyzw(q):
    return [q.x, q.y, q.z, q.w]


def assign(v, values):
    v.x, v.y, v.z = map(float, values[:3])
    if len(values) == 4:
        v.w = float(values[3])
