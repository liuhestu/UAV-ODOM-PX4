"""Launch the ROS 2 Mission Executor node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mission_source", default_value="propellerless_motor_check"),
        DeclareLaunchArgument("mission_config", default_value=""),
        DeclareLaunchArgument("executor_config", default_value=""),
        DeclareLaunchArgument("auto_arm", default_value=""),
        DeclareLaunchArgument("arm_method", default_value=""),
        Node(
            package="uav_system",
            executable="mission_executor_node.py",
            name="mission_executor",
            output="screen",
            parameters=[{
                "mission_source": ParameterValue(LaunchConfiguration("mission_source"), value_type=str),
                "mission_config": ParameterValue(LaunchConfiguration("mission_config"), value_type=str),
                "executor_config": ParameterValue(LaunchConfiguration("executor_config"), value_type=str),
                "auto_arm_override": ParameterValue(LaunchConfiguration("auto_arm"), value_type=str),
                "arm_method_override": ParameterValue(LaunchConfiguration("arm_method"), value_type=str),
            }],
        ),
    ])
