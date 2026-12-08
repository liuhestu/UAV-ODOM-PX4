"""Standalone ROS 2 bag recorder for RealSense D435i, NOKOV ground truth, VIO odom, and PX4 state.

Never launches OpenVINS or MAVROS2, and has no dependency on openvins.yaml.
Automatically detects the active workflow (mode:=auto):
- No flight stack running -> mode=dataset: starts D435i with its own standalone camera config,
                             writes <output_dir>/<tag>_<ts>/sensors/.
- Flight stack running    -> mode=flight:  reuses existing camera/NOKOV and starts whichever is missing,
                             writes <output_dir>/<tag>_<ts>/{sensors,state}/.
"""

from datetime import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

MAX_BAG_SIZE_BYTES = 2048 * 1024 * 1024  # Split .db3 every 2 GiB for crash safety & FAT32 portability

# Standalone D435i hardware profile (decoupled from any SLAM/VIO config)
D435I_BASE_PARAMS = {
    "serial_no": "",
    "enable_depth": False,
    "enable_infra1": True,
    "enable_infra2": True,
    "depth_module.infra_profile": "848x480x30",
    "depth_module.infra1_format": "Y8",
    "depth_module.infra2_format": "Y8",
    "depth_module.emitter_enabled": 0,
    "depth_module.enable_auto_exposure": True,
    "depth_module.auto_exposure_limit_toggle": True,
    "depth_module.auto_exposure_limit": 8000,  # <= 8-10 ms hard cap
    "depth_module.global_time_enabled": True,
    "enable_color": True,
    "rgb_camera.color_format": "RGB8",
    "rgb_camera.enable_auto_exposure": True,
    "rgb_camera.auto_exposure_priority": False,
    "rgb_camera.global_time_enabled": True,
    "enable_gyro": True,
    "enable_accel": True,
    "gyro_fps": 200,
    "accel_fps": 200,
    "unite_imu_method": 2,
    "motion_module.global_time_enabled": True,
}

SENSOR_TOPICS = [
    "/camera/infra1/image_rect_raw",
    "/camera/infra1/camera_info",
    "/camera/infra2/image_rect_raw",
    "/camera/infra2/camera_info",
    "/camera/color/image_raw",
    "/camera/color/camera_info",
    "/camera/imu",
    "/tf_static",
]

STATE_TOPICS = [
    "/nokov/odom",
    "/ov_msckf/odomimu",
    "/uav/odom",
    "/mavros/odometry/out",
    "/mavros/local_position/odom",
    "/mavros/local_position/pose",
    "/mavros/local_position/velocity_local",
    "/mavros/imu/data",
    "/mavros/setpoint_position/local",
    "/mavros/state",
    "/mavros/extended_state",
    "/mavros/estimator_status",
    "/uav/mission_executor/state",
    "/tf",
    "/tf_static",
]


def _process_running(executable_name):
    my_pid = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == my_pid:
            continue
        try:
            with open(f"/proc/{entry}/cmdline", "rb") as f:
                args = [a.decode("utf-8", errors="ignore") for a in f.read().split(b"\x00") if a]
        except OSError:
            continue
        if any(os.path.basename(arg) == executable_name for arg in args):
            return True
    return False


def _resolve_mode(requested_mode, flight_stack_running):
    mode = str(requested_mode).strip().lower()
    if mode == "auto":
        if flight_stack_running:
            return "flight", "[record_flight] Auto-detected active flight stack -> mode=flight (sensors/ + state/)."
        return "dataset", "[record_flight] No flight stack detected -> mode=dataset (camera-only, sensors/ only)."
    if mode in ("dataset", "camera"):
        return "dataset", "[record_flight] Mode forced to dataset (camera-only, sensors/ only)."
    if mode == "flight":
        return "flight", "[record_flight] Mode forced to flight (sensors/ + state/)."
    raise RuntimeError(f"Invalid mode={requested_mode!r}; expected auto, dataset, or flight.")


def _resolve_auto_start(mode, needed, running, label):
    if mode == "auto":
        if needed and not running:
            return True, f"[record_flight] No {label} detected -> starting it."
        if running:
            return False, f"[record_flight] Detected running {label} -> reusing it (no duplicate)."
        return False, None
    if mode in ("true", "1", "yes", "on"):
        if running:
            raise RuntimeError(f"{label} is already running. Pass false or auto to avoid duplicate processes.")
        return True, f"[record_flight] Starting {label} (forced)."
    if mode in ("false", "0", "no", "off"):
        return False, None
    raise RuntimeError(f"Invalid mode={mode!r} for {label}; expected auto, true, or false.")


def _build_camera_node(color_fps):
    fps = int(color_fps)
    if fps not in (15, 30):
        raise RuntimeError(f"Unsupported color_fps={fps}. Only 30 or 15 Hz is allowed for 848x480 RGB.")

    cam_params = dict(D435I_BASE_PARAMS)
    cam_params["rgb_camera.color_profile"] = f"848x480x{fps}"

    rsusb_lib = os.environ.get("RSUSB_LIB_DIR", "/home/jetson/px4_openvins_exp/rsusb_install/lib")
    additional_env = {}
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


def _build_nokov_node():
    cfg_path = os.path.join(
        get_package_share_directory("uav_system"), "config", "state_sources", "nokov.yaml"
    )
    with open(cfg_path, "r", encoding="utf-8") as f:
        spec = yaml.safe_load(f)["source"]["node"]
    return Node(
        package=spec["package"],
        executable=spec["executable"],
        name=spec.get("name", spec["executable"]),
        output="screen",
        parameters=[spec.get("params") or {}],
        emulate_tty=True,
    )


def _recorder_process(bag_path, topics):
    cmd = ["ros2", "bag", "record", "-o", bag_path, "--storage", "sqlite3", "-b", str(MAX_BAG_SIZE_BYTES), *topics]
    return ExecuteProcess(
        cmd=cmd,
        output="screen",
        emulate_tty=True,
        sigterm_timeout="15.0",
        sigkill_timeout="15.0",
    )


def _default_output_dir():
    env_dir = os.environ.get("UAV_FLIGHT_LOGS_DIR", "").strip()
    if env_dir:
        return env_dir
    return "/home/jetson/uav_odom_px4/flight_logs" if os.path.isdir("/home/jetson/uav_odom_px4") else os.path.abspath("flight_logs")


def _launch_setup(context):
    val = lambda key: LaunchConfiguration(key).perform(context)
    output_dir = os.path.expanduser(val("output_dir").strip() or _default_output_dir())

    flight_stack_running = (
        _process_running("odom_bridge")
        or _process_running("mavros_node")
        or _process_running("nokov_odometry_node")
    )
    resolved_mode, mode_msg = _resolve_mode(val("mode"), flight_stack_running)
    record_state = resolved_mode == "flight"
    tag = val("tag").strip() or resolved_mode

    actions = [LogInfo(msg=mode_msg)]

    start_cam, cam_msg = _resolve_auto_start(
        val("start_camera").strip().lower(), True, _process_running("realsense2_camera_node"), "realsense2_camera_node"
    )
    if cam_msg:
        actions.append(LogInfo(msg=cam_msg))
    if start_cam:
        actions.append(_build_camera_node(val("color_fps")))

    start_nokov, nokov_msg = _resolve_auto_start(
        val("start_nokov").strip().lower(), record_state, _process_running("nokov_odometry_node"), "nokov_odometry_node"
    )
    if nokov_msg:
        actions.append(LogInfo(msg=nokov_msg))
    if start_nokov:
        actions.append(_build_nokov_node())

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = os.path.join(output_dir, f"{tag}_{stamp}")
    os.makedirs(session_dir, exist_ok=True)

    sensors_bag = os.path.join(session_dir, "sensors")
    actions.append(LogInfo(msg=f"[record_flight] Recording sensors bag -> {sensors_bag}"))
    actions.append(_recorder_process(sensors_bag, SENSOR_TOPICS))

    if record_state:
        state_bag = os.path.join(session_dir, "state")
        actions.append(LogInfo(msg=f"[record_flight] Recording state bag   -> {state_bag}"))
        actions.append(_recorder_process(state_bag, STATE_TOPICS))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="auto", description="auto, dataset, or flight."),
        DeclareLaunchArgument("tag", default_value="", description="Session prefix (defaults to dataset or flight)."),
        DeclareLaunchArgument("color_fps", default_value="30", description="D435i RGB 848x480 FPS (only 30 or 15)."),
        DeclareLaunchArgument("start_camera", default_value="auto", description="auto, true, or false."),
        DeclareLaunchArgument("start_nokov", default_value="auto", description="auto, true, or false (use false outside MoCap arena)."),
        DeclareLaunchArgument("output_dir", default_value=_default_output_dir(), description="Parent directory for recorded sessions."),
        OpaqueFunction(function=_launch_setup),
    ])
