"""RealSense dataset profiles, readiness checks and rosbag2 recording."""

import argparse
import os
import sys
import time

MAX_BAG_SIZE_BYTES = 2048 * 1024 * 1024  # Split .db3 every 2 GiB for crash safety & FAT32 portability
CAMERA_TIMEOUT_SEC = 30.0
CAMERA_INITIAL_RESET = True

# camera profile -> (use_infra, use_color, use_imu)
CAMERA_PROFILES = {
    "all": (True, True, True),
    "infra_imu": (True, False, True),
    "infra": (True, False, False),
    "color_imu": (False, True, True),
    "color": (False, True, False),
}

# Standalone D435i hardware profile (decoupled from any SLAM/VIO config)
D435I_BASE_PARAMS = {
    "serial_no": "",
    "enable_depth": False,
    "depth_module.infra_profile": "848x480x30",
    "depth_module.infra1_format": "Y8",
    "depth_module.infra2_format": "Y8",
    "depth_module.emitter_enabled": 0,
    "depth_module.enable_auto_exposure": True,
    "depth_module.auto_exposure_limit_toggle": True,
    "depth_module.auto_exposure_limit": 8000,  # <= 8-10 ms hard cap
    "depth_module.global_time_enabled": True,
    "rgb_camera.color_format": "RGB8",
    "rgb_camera.enable_auto_exposure": True,
    "rgb_camera.auto_exposure_priority": False,
    "rgb_camera.global_time_enabled": True,
    "gyro_fps": 200,
    "accel_fps": 200,
    "unite_imu_method": 2,
    "motion_module.global_time_enabled": True,
}

INFRA_TOPICS = [
    "/camera/infra1/image_rect_raw",
    "/camera/infra1/camera_info",
    "/camera/infra2/image_rect_raw",
    "/camera/infra2/camera_info",
]

COLOR_TOPICS = [
    "/camera/color/image_raw",
    "/camera/color/camera_info",
]

IMU_TOPICS = [
    "/camera/imu",
]


def resolve_camera_profile(camera_mode):
    key = str(camera_mode).strip().lower()
    if key not in CAMERA_PROFILES:
        valid = ", ".join(CAMERA_PROFILES)
        raise RuntimeError(f"Unsupported camera={camera_mode!r}. Choose one of: {valid}.")
    return CAMERA_PROFILES[key]


def build_dataset_topics(use_infra, use_color, use_imu):
    topics = []
    if use_infra:
        topics.extend(INFRA_TOPICS)
    if use_color:
        topics.extend(COLOR_TOPICS)
    if use_imu:
        topics.extend(IMU_TOPICS)
    topics.extend(["/tf_static", "/nokov/odom"])
    return topics


def _build_camera_node(color_fps, use_infra, use_color, use_imu):
    from launch_ros.actions import Node

    fps = int(color_fps)
    if fps not in (15, 30):
        raise RuntimeError(f"Unsupported color_fps={fps}. Only 30 or 15 Hz is allowed for 848x480 RGB.")

    cam_params = dict(
        D435I_BASE_PARAMS,
        initial_reset=CAMERA_INITIAL_RESET,
        enable_infra1=use_infra,
        enable_infra2=use_infra,
        enable_color=use_color,
        enable_gyro=use_imu,
        enable_accel=use_imu,
    )
    cam_params["rgb_camera.color_profile"] = f"848x480x{fps}"

    rsusb_lib = os.environ.get("RSUSB_LIB_DIR", "/home/jetson/px4_openvins_exp/rsusb_install/lib")
    # Silence benign RSUSB libusb EAGAIN warnings while keeping real camera errors visible.
    additional_env = {"LRS_LOG_LEVEL": os.environ.get("LRS_LOG_LEVEL", "ERROR")}
    if os.path.isdir(rsusb_lib):
        parts = [p for p in os.environ.get("LD_LIBRARY_PATH", "").split(":") if p and p != rsusb_lib]
        additional_env["LD_LIBRARY_PATH"] = ":".join([rsusb_lib] + parts)

    return Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        namespace="/",
        name="camera",
        output="screen",
        parameters=[cam_params],
        additional_env=additional_env,
        emulate_tty=True,
    )


def _recorder_process(bag_path, topics, quiet_topics=False):
    from launch.actions import ExecuteProcess

    cmd = ["ros2", "bag", "record", "-o", bag_path, "--storage", "sqlite3", "-b", str(MAX_BAG_SIZE_BYTES)]
    if quiet_topics:
        cmd.extend(["--log-level", "warn"])
    cmd.extend(topics)
    return ExecuteProcess(
        cmd=cmd,
        output="screen",
        emulate_tty=True,
        sigterm_timeout="15.0",
        sigkill_timeout="15.0",
    )


def dataset_actions(session, profile, color_fps, *, start_camera, start_vio, quiet_topics=False):
    """Reuse an existing camera or start one and gate only the dataset on fresh samples."""
    from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler
    from launch.event_handlers import OnProcessExit

    use_infra, use_color, use_imu = profile
    actions = []
    if start_camera:
        actions.append(_build_camera_node(color_fps, *profile))

    def after_check(event, context):
        if context.is_shutdown or event.returncode in (-2, 130):
            return []
        if event.returncode != 0:
            return [LogInfo(msg="[record] Camera unavailable. Dataset skipped.")]
        bag = session / "dataset"
        recorder = _recorder_process(str(bag), build_dataset_topics(*profile), quiet_topics)
        return [LogInfo(msg=f"[record] Dataset: {bag}"), recorder]

    # Existing stereo VIO may have RGB disabled even when camera:=all is requested.
    wait_color = use_color and (start_camera or start_vio or not use_infra)
    streams = (("infra", use_infra), ("color", wait_color), ("imu", use_imu))
    required = [name for name, enabled in streams if enabled]
    cmd = [sys.executable, "-m", "uav_system.recorder.dataset_recorder"]
    check = ExecuteProcess(cmd=cmd + [f"--{name}" for name in required], output="screen")
    actions.extend([
        LogInfo(msg="[record] Waiting for fresh " + " + ".join(required) + " data"),
        RegisterEventHandler(OnProcessExit(target_action=check, on_exit=after_check)),
        check,
    ])
    return actions


class StreamWindow:
    """Require a continuous half second of fresh samples with increasing timestamps."""

    def __init__(self, max_gap, min_samples):
        self.max_gap = max_gap
        self.min_samples = min_samples
        self.start = None
        self.last = None
        self.count = 0

    def observe(self, stamp, now):
        if stamp <= 0 or abs(stamp - now) > 1.0:
            self.last = None
            self.count = 0
            return
        if self.last is None or not 0 < stamp - self.last <= self.max_gap:
            self.start = stamp
            self.count = 0
        self.last = stamp
        self.count += 1

    def ready(self, now):
        return (
            self.count >= self.min_samples
            and self.last - self.start >= 0.5
            and -0.1 <= now - self.last <= self.max_gap
        )


def main(argv=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu

    parser = argparse.ArgumentParser()
    parser.add_argument("--wait-camera", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--infra", action="store_true")
    parser.add_argument("--color", action="store_true")
    parser.add_argument("--imu", action="store_true")
    parser.add_argument("--delay", type=float, default=0.0)
    parser.add_argument("--timeout", type=float, default=CAMERA_TIMEOUT_SEC)
    args = parser.parse_args(argv)

    if not (args.infra or args.color or args.imu):
        args.infra = True
        args.imu = True

    rclpy.init(args=[])
    node = rclpy.create_node("record_camera_ready")
    streams = {}
    if args.infra:
        streams["/camera/infra1/image_rect_raw"] = StreamWindow(0.15, 10)
        streams["/camera/infra2/image_rect_raw"] = StreamWindow(0.15, 10)
    if args.color:
        streams["/camera/color/image_raw"] = StreamWindow(0.2, 6)
    if args.imu:
        streams["/camera/imu"] = StreamWindow(0.05, 70)

    def receive(message, window):
        stamp = message.header.stamp
        window.observe(stamp.sec + stamp.nanosec * 1e-9, time.time())

    try:
        for topic, window in streams.items():
            msg_type = Imu if topic == "/camera/imu" else Image
            node.create_subscription(msg_type, topic, lambda msg, w=window: receive(msg, w), qos_profile_sensor_data)
        start = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = time.monotonic() - start
            now = time.time()
            missing = [topic for topic, window in streams.items() if not window.ready(now)]
            if not missing and elapsed >= args.delay:
                node.get_logger().info(f"Camera streams ready after {elapsed:.2f} s")
                return 0
            if elapsed >= args.timeout + args.delay:
                node.get_logger().error("Camera timeout. Missing or unstable: " + ", ".join(missing))
                return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 130


if __name__ == "__main__":
    raise SystemExit(main())
