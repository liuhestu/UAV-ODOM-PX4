"""Terminal 1: base data chain (config-driven perception source + lean MAVROS2 + odom_bridge)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

from uav_system.dataset_recorder import resolve_camera_profile
from uav_system.fcu_serial import resolve_fcu_url
from uav_system.odom_bridge import load_source_config
from uav_system.safety import claim, claim_serial


MAVROS_PLUGIN_ALLOWLIST = [
    "sys_status", "sys_time", "command", "local_position",
    "imu", "odometry", "setpoint_position", "rc_io",
]


def _is_true(value):
    flag = value.strip().lower()
    if flag not in ("true", "1", "yes", "on", "false", "0", "no", "off"):
        raise ValueError(f"Invalid boolean launch argument: {value!r}")
    return flag in ("true", "1", "yes", "on")


def _mavros_actions(url, gcs_url, quiet):
    config = Path(get_package_share_directory("mavros")) / "launch/px4_config.yaml"
    gcs_note = f", gcs_url={gcs_url}" if gcs_url else ""
    count = len(MAVROS_PLUGIN_ALLOWLIST)
    return [
        LogInfo(msg=f"[uav_system] Using FCU URL: {url}{gcs_note} (lean MAVROS2 plugins: {count})"),
        Node(
            package="mavros", executable="mavros_node", namespace="mavros", output="screen",
            ros_arguments=["--log-level", "mavros.sys:=fatal"] if quiet else [],
            parameters=[str(config), {
                "fcu_url": url, "gcs_url": gcs_url,
                "tgt_system": 1, "tgt_component": 1, "fcu_protocol": "v2.0",
                "plugin_denylist": ["*"], "plugin_allowlist": MAVROS_PLUGIN_ALLOWLIST,
            }],
        ),
    ]


def _source_action(source, enable_color):
    if "node" in source:
        spec = source["node"]
        return Node(
            package=spec["package"], executable=spec["executable"],
            name=spec.get("name", spec["executable"]), output="screen",
            parameters=[spec.get("params") or {}],
        )
    if "launch" not in source:
        raise ValueError("State source config must define source.launch or source.node")
    spec = source["launch"]
    path = Path(get_package_share_directory(spec["package"])) / "launch" / spec["file"]
    if not path.is_file():
        raise RuntimeError(f"Source launch file not found: {path}")
    loader = PythonLaunchDescriptionSource if path.suffix == ".py" else XMLLaunchDescriptionSource
    args = {
        str(k): str(v).lower() if isinstance(v, bool) else str(v)
        for k, v in (spec.get("args") or {}).items()
    }
    if enable_color:
        args["enable_color"] = "true"
    launch = IncludeLaunchDescription(loader(str(path)), launch_arguments=args.items())
    return GroupAction(scoped=True, actions=[launch])


def _record_action(source, path, start_aux, mode, camera, tag, output_dir):
    # Keep optional recorder failures isolated from the flight launch service.
    cmd = [
        "ros2", "launch", "uav_system", "record_flight.launch.py",
        f"mode:={mode}", f"state_source:={source}", f"source_config:={path}",
        f"camera:={camera}", f"start_aux:={str(start_aux).lower()}",
    ]
    if tag:
        cmd.append(f"tag:={tag}")
    if output_dir:
        cmd.append(f"output_dir:={output_dir}")
    return ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="20.0")


def _launch_setup(context):
    def val(key):
        return LaunchConfiguration(key).perform(context)

    state_source = val("state_source")
    cfg, path = load_source_config(state_source, val("source_config"))
    source = cfg["source"]
    simulated = bool(source.get("simulated", False))
    start_source = _is_true(val("start_source"))
    record = _is_true(val("record"))
    mode, camera = val("record_mode"), val("camera")
    enable_color = False
    if record:
        _, use_color, _ = resolve_camera_profile(camera)
        enable_color = state_source == "openvins" and mode in ("dataset", "all") and use_color

    # Hold ownership in the launch process until all children have exited.
    context.uav_stack_lock = claim("terminal1")
    actions = []
    if _is_true(val("start_mavros")) and not simulated:
        url = resolve_fcu_url(val("fcu_url"))
        context.uav_serial_lock = claim_serial(url)
        actions.extend(_mavros_actions(url, val("gcs_url").strip(), _is_true(val("quiet_fcu_events"))))
    if start_source:
        actions.append(_source_action(source, enable_color))
    actions.append(Node(
        package="uav_system", executable="odom_bridge", name="odom_bridge", output="screen",
        parameters=[{"state_source": state_source, "source_config": path}],
    ))
    if record:
        actions.append(_record_action(state_source, path, start_source and not simulated,
                                      mode, camera, val("tag"), val("output_dir")))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("state_source", default_value="openvins", description="Config name in config/state_sources/"),
        DeclareLaunchArgument("source_config", default_value="", description="Optional override YAML path"),
        DeclareLaunchArgument(
            "fcu_url",
            default_value="auto",
            description="auto (detect USB /dev/ttyACM* or TELEM2 /dev/ttyUSB*) or explicit MAVROS2 fcu_url",
        ),
        DeclareLaunchArgument(
            "gcs_url",
            default_value="",
            description="Optional MAVROS2 gcs_url to bridge MAVLink to QGC over WiFi (e.g. udp://@10.1.1.110:14550)",
        ),
        DeclareLaunchArgument("start_source", default_value="true", description="Launch perception source"),
        DeclareLaunchArgument("start_mavros", default_value="true", description="Launch MAVROS2"),
        DeclareLaunchArgument(
            "quiet_fcu_events",
            default_value="true",
            description="Silence noisy mavros.sys FCU EVENT logs when QGC/PX4 1.17 is connected",
        ),
        DeclareLaunchArgument("record", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("record_mode", default_value="flight", choices=["flight", "dataset", "all"]),
        DeclareLaunchArgument("camera", default_value="infra_imu", description="Dataset camera profile"),
        DeclareLaunchArgument("tag", default_value="", description="Recording session prefix"),
        DeclareLaunchArgument("output_dir", default_value="", description="Recording root directory"),
        OpaqueFunction(function=_launch_setup),
    ])
