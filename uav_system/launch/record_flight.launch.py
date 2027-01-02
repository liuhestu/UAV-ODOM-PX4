"""Select recording modes, manage the session and launch auxiliary odometry sources."""

from datetime import datetime
import os
from pathlib import Path
import socket
import sys

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from uav_system.recorder import dataset_recorder, flight_recorder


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


def _default_output_dir():
    for env_key in ("UAV_FLIGHT_DATA_DIR", "UAV_FLIGHT_LOGS_DIR"):
        env_dir = os.environ.get(env_key, "").strip()
        if env_dir:
            return env_dir
    return "/home/jetson/uav_odom_px4/flight_data" if os.path.isdir("/home/jetson/uav_odom_px4") else os.path.abspath("flight_data")


def _claim_stream(name):
    # Abstract Linux sockets are released even if the recorder is killed.
    lock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    try:
        lock.bind(f"\0uav-record-{os.getuid()}-{domain}-{name}")
    except OSError:
        lock.close()
        return None
    return lock


def _source_config(name):
    return Path(get_package_share_directory("uav_system")) / "config" / "state_sources" / f"{name}.yaml"


def _launch_setup(context):
    val = lambda key: LaunchConfiguration(key).perform(context)
    mode = val("mode")
    source = val("state_source")
    if source == "auto":
        if _process_running("run_subscribe_msckf"):
            source = "openvins"
        elif _process_running("nokov_odometry_node"):
            source = "nokov"
        else:
            source = "standalone"

    actions = []
    locks = {}
    for stream in ("flight", "dataset"):
        if mode in (stream, "all"):
            lock = _claim_stream(stream)
            if lock:
                locks[stream] = lock
            else:
                actions.append(LogInfo(msg=f"[record] {stream} already running in this ROS domain, skipping."))
    if not locks:
        return actions

    def release_locks(event, context):
        for lock in locks.values():
            lock.close()

    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=release_locks)))
    tag = val("tag").strip() or source
    if tag in (".", "..") or "/" in tag:
        raise ValueError("tag must be a directory name")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    session = Path(val("output_dir")).expanduser().absolute() / f"{tag}_{stamp}"
    session.mkdir(parents=True)
    profile = dataset_recorder.resolve_camera_profile(val("camera"))
    start_aux = val("start_aux") == "true"
    has_vio = source == "openvins" or _process_running("run_subscribe_msckf")
    has_nokov = source == "nokov" or _process_running("nokov_odometry_node")
    if "flight" in locks:
        config = val("source_config")
        if not config and source in ("openvins", "nokov"):
            config = str(_source_config(source))
        recorder = ExecuteProcess(
            cmd=[sys.executable, "-m", "uav_system.recorder.flight_recorder", str(session), source, config],
            output="screen",
        )

        def recorder_exited(event, context):
            flight_recorder.mark_interrupted(session)

        actions.append(RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=recorder_exited)))
        actions.append(recorder)

    # The auxiliary source only publishes its own raw odometry. Terminal 1 owns odom_bridge.
    # In Humble, output="log" still echoes stderr. Keep both streams in one ROS log.
    aux_output = {"both": "own_log"}
    if start_aux and not has_nokov:
        try:
            spec = yaml.safe_load(_source_config("nokov").read_text())["source"]["node"]
            get_package_prefix(spec["package"])
            actions.append(Node(package=spec["package"], executable=spec["executable"],
                                parameters=[spec["params"]], exec_name="aux_odom",
                                output=aux_output if source == "openvins" else "screen"))
        except (PackageNotFoundError, OSError, KeyError, yaml.YAMLError) as exc:
            message = "[record] Auxiliary odometry unavailable." if source == "openvins" else f"[record] NOKOV unavailable: {exc}"
            actions.append(LogInfo(msg=message))

    cam_running = has_vio or _process_running("realsense2_camera_node")
    start_vio = start_aux and "flight" in locks and source == "nokov" and not has_vio
    if start_vio:
        _, use_color, _ = profile
        cmd = ["ros2", "launch", "ov_msckf", "subscribe_realsense.launch.py",
               "namespace:=ov_msckf", "rviz:=false",
               f"start_camera:={str(not cam_running).lower()}",
               f"enable_color:={str('dataset' in locks and use_color).lower()}",
               f"color_fps:={val('color_fps')}"]
        actions.append(ExecuteProcess(cmd=cmd, name="aux_odom", output=aux_output))
    if "dataset" in locks:
        actions.extend(dataset_recorder.dataset_actions(
            session, profile, val("color_fps"),
            start_camera=start_aux and not cam_running and not start_vio,
            start_vio=start_vio, quiet_topics=source == "openvins",
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="flight", choices=["flight", "dataset", "all"]),
        DeclareLaunchArgument("state_source", default_value="auto", description="Primary EV source for the snapshot"),
        DeclareLaunchArgument("source_config", default_value=""),
        DeclareLaunchArgument("start_aux", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("tag", default_value="", description="Session prefix"),
        DeclareLaunchArgument(
            "camera",
            default_value="infra_imu",
            choices=list(dataset_recorder.CAMERA_PROFILES),
            description="Camera streams: all, infra_imu, infra, color_imu, or color.",
        ),
        DeclareLaunchArgument("color_fps", default_value="30", description="D435i RGB 848x480 FPS (30 or 15)."),
        DeclareLaunchArgument("output_dir", default_value=_default_output_dir(), description="Parent directory for recorded sessions."),
        OpaqueFunction(function=_launch_setup),
    ])


# Preserve the original direct --wait-camera invocation.
if __name__ == "__main__":
    raise SystemExit(dataset_recorder.main())
