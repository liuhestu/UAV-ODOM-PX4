"""Launch the ROS 2 Humble UAV base system (source, adapter, supervisor, MAVROS2 backend)."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _build_actions(context):
    share = Path(get_package_share_directory("uav_system"))
    state_source = LaunchConfiguration("state_source").perform(context)
    source_config = LaunchConfiguration("source_config").perform(context) or str(
        share / "config/state_sources" / f"{state_source}.yaml"
    )
    is_mock = state_source == "mock"
    start_mavros = _as_bool(LaunchConfiguration("start_mavros").perform(context)) and not is_mock
    start_source = _as_bool(LaunchConfiguration("start_source").perform(context))
    start_ev_observer = _as_bool(LaunchConfiguration("start_ev_observer").perform(context)) and not is_mock
    output_enabled = _as_bool(LaunchConfiguration("output_enabled").perform(context)) and not is_mock
    simulation_transport = _as_bool(LaunchConfiguration("simulation_transport").perform(context))
    start_mission_executor = _as_bool(LaunchConfiguration("start_mission_executor").perform(context))

    actions = []
    if start_mavros:
        mavros_share = Path(get_package_share_directory("mavros"))
        actions.append(
            IncludeLaunchDescription(
                XMLLaunchDescriptionSource(str(mavros_share / "launch/px4.launch")),
                launch_arguments={
                    "namespace": "mavros",
                    "fcu_url": LaunchConfiguration("fcu_url").perform(context),
                    "gcs_url": LaunchConfiguration("gcs_url").perform(context),
                }.items(),
            )
        )

    actions.extend([
        Node(
            package="uav_system",
            executable="state_source_manager.py",
            name="state_source_manager",
            output="screen",
            parameters=[{
                "source_config": source_config,
                "start_source": start_source,
            }],
        ),
        Node(
            package="uav_system",
            executable="state_adapter.py",
            name="state_adapter",
            output="screen",
            parameters=[{"source_config": source_config}],
        ),
        Node(
            package="uav_system",
            executable="px4_backend.py",
            name="control_backend",
            output="screen",
            parameters=[{
                "config_file": str(share / "config/system/px4.yaml"),
                "output_enabled": output_enabled,
                "simulation_transport": simulation_transport,
            }],
        ),
    ])

    if start_ev_observer:
        actions.append(
            Node(
                package="uav_system",
                executable="px4_ev_observer.py",
                name="px4_ev_observer",
                output="screen",
                parameters=[{"config_file": str(share / "config/system/flight_supervisor.yaml")}],
            )
        )

    actions.append(
        Node(
            package="uav_system",
            executable="flight_supervisor_node.py",
            name="flight_supervisor",
            output="screen",
            parameters=[{
                "config_file": str(share / "config/system/flight_supervisor.yaml"),
                "backend_output_enabled": output_enabled,
                "simulation_transport": simulation_transport,
            }],
        )
    )

    if start_mission_executor:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch/mission_executor.launch.py")),
                launch_arguments={
                    "mission_source": LaunchConfiguration("mission_source").perform(context),
                    "mission_config": LaunchConfiguration("mission_config").perform(context),
                    "executor_config": LaunchConfiguration("executor_config").perform(context),
                    "auto_arm": "false" if is_mock else LaunchConfiguration("auto_arm").perform(context),
                    "arm_method": "" if is_mock else LaunchConfiguration("arm_method").perform(context),
                }.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("state_source", default_value="openvins"),
        DeclareLaunchArgument("source_config", default_value=""),
        DeclareLaunchArgument("start_mavros", default_value="true"),
        DeclareLaunchArgument("start_source", default_value="true"),
        DeclareLaunchArgument("start_ev_observer", default_value="true"),
        DeclareLaunchArgument("output_enabled", default_value="true"),
        DeclareLaunchArgument("simulation_transport", default_value="false"),
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyACM0:57600"),
        DeclareLaunchArgument("gcs_url", default_value=""),
        DeclareLaunchArgument("start_mission_executor", default_value="false"),
        DeclareLaunchArgument("mission_source", default_value="propellerless_motor_check"),
        DeclareLaunchArgument("mission_config", default_value=""),
        DeclareLaunchArgument("executor_config", default_value=""),
        DeclareLaunchArgument("auto_arm", default_value=""),
        DeclareLaunchArgument("arm_method", default_value=""),
        OpaqueFunction(function=_build_actions),
    ])
