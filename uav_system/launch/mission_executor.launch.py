"""Terminal 2: launch a PX4 Offboard position-loop mission."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _report_result(event, context):
    # Print after launch has logged the child process exit.
    print("任务成功" if event.returncode == 0 else "任务失败", flush=True)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "mission_source",
            default_value="propellerless_motor_check",
            description="propellerless_motor_check | takeoff_hover_land | figure_eight",
        ),
        DeclareLaunchArgument("mission_config", default_value="", description="Optional override YAML path"),
        DeclareLaunchArgument("auto_arm", default_value="", description="Use false. Terminal 2 requires a fresh SWA UP to DOWN transition."),
        Node(
            package="uav_system",
            executable="mission_executor",
            name="mission_executor",
            output="screen",
            on_exit=_report_result,
            parameters=[{
                "mission_source": ParameterValue(LaunchConfiguration("mission_source"), value_type=str),
                "mission_config": ParameterValue(LaunchConfiguration("mission_config"), value_type=str),
                "auto_arm": ParameterValue(LaunchConfiguration("auto_arm"), value_type=str),
            }],
        ),
    ])
