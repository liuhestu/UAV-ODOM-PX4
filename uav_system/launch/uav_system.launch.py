"""Terminal 1: base data chain (config-driven perception source + lean MAVROS2 + odom_bridge)."""
import glob
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

# Only load the core MAVROS2 plugins required for PX4 EV fusion, Offboard position loop, and recording.
MAVROS_PLUGIN_ALLOWLIST = [
    "sys_status",
    "sys_time",
    "command",
    "local_position",
    "imu",
    "odometry",
    "setpoint_position",
    "rc_io",
]


def _is_true(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _detect_fcu_url(requested):
    req = str(requested).strip()
    if req and req.lower() != "auto":
        return req
    px4_by_id = sorted(
        glob.glob("/dev/serial/by-id/*PX4*")
        + glob.glob("/dev/serial/by-id/*3D_Robotics*")
        + glob.glob("/dev/serial/by-id/*Pixhawk*")
    )
    if px4_by_id:
        return f"{os.path.realpath(px4_by_id[0])}:57600"
    acms = sorted(glob.glob("/dev/ttyACM*"))
    if acms:
        return f"{acms[0]}:57600"
    usbs = sorted(glob.glob("/dev/ttyUSB*"))
    if usbs:
        return f"{usbs[0]}:921600"
    raise RuntimeError(
        "No FCU serial device found (/dev/ttyACM* or /dev/ttyUSB*). "
        "Connect Pixhawk via USB or TELEM2 USB-TTL, or pass fcu_url:=<url> explicitly."
    )


def _launch_source_action(spec):
    pkg_share = get_package_share_directory(spec["package"])
    launch_path = os.path.join(pkg_share, "launch", spec["file"])
    if not os.path.isfile(launch_path):
        raise RuntimeError(f"Source launch file not found: {launch_path}")
    src = (
        PythonLaunchDescriptionSource(launch_path)
        if launch_path.endswith(".py")
        else XMLLaunchDescriptionSource(launch_path)
    )
    args = {
        str(k): (str(v).lower() if isinstance(v, bool) else str(v))
        for k, v in (spec.get("args") or {}).items()
    }
    return GroupAction(
        scoped=True,
        actions=[IncludeLaunchDescription(src, launch_arguments=args.items())],
    )


def _node_source_action(spec):
    return Node(
        package=spec["package"],
        executable=spec["executable"],
        name=spec.get("name", spec["executable"]),
        output="screen",
        parameters=[spec.get("params") or {}],
    )


def _launch_setup(context):
    val = lambda key: LaunchConfiguration(key).perform(context)
    state_source = val("state_source")
    source_config = val("source_config")
    fcu_url_arg = val("fcu_url")
    start_source = _is_true(val("start_source"))
    start_mavros = _is_true(val("start_mavros"))

    uav_share = get_package_share_directory("uav_system")
    cfg_path = source_config or os.path.join(uav_share, "config", "state_sources", f"{state_source}.yaml")
    if not os.path.isfile(cfg_path):
        raise RuntimeError(f"State source config not found: {cfg_path}")
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    src_cfg = cfg["source"]
    simulated = bool(src_cfg.get("simulated", False))
    actions = []

    if start_mavros and not simulated:
        fcu_url = _detect_fcu_url(fcu_url_arg)
        mavros_share = get_package_share_directory("mavros")
        px4_config_yaml = os.path.join(mavros_share, "launch", "px4_config.yaml")
        actions.append(LogInfo(msg=f"[uav_system] Using FCU URL: {fcu_url} (lean MAVROS2 plugins: {len(MAVROS_PLUGIN_ALLOWLIST)})"))
        actions.append(
            Node(
                package="mavros",
                executable="mavros_node",
                namespace="mavros",
                output="screen",
                parameters=[
                    px4_config_yaml,
                    {
                        "fcu_url": fcu_url,
                        "gcs_url": "",
                        "tgt_system": 1,
                        "tgt_component": 1,
                        "fcu_protocol": "v2.0",
                        "plugin_denylist": ["*"],
                        "plugin_allowlist": MAVROS_PLUGIN_ALLOWLIST,
                    },
                ],
            )
        )

    if start_source:
        if "launch" in src_cfg:
            actions.append(_launch_source_action(src_cfg["launch"]))
        elif "node" in src_cfg:
            actions.append(_node_source_action(src_cfg["node"]))
        else:
            raise RuntimeError(f"State source config must define source.launch or source.node: {cfg_path}")

    actions.append(
        Node(
            package="uav_system",
            executable="odom_bridge",
            name="odom_bridge",
            output="screen",
            parameters=[{
                "state_source": state_source,
                "source_config": cfg_path,
            }],
        )
    )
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
        DeclareLaunchArgument("start_source", default_value="true", description="Launch perception source"),
        DeclareLaunchArgument("start_mavros", default_value="true", description="Launch MAVROS2"),
        OpaqueFunction(function=_launch_setup),
    ])
