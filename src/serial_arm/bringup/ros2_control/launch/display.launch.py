from pathlib import Path
import sys
import xacro

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.append(str(Path(__file__).resolve().parent.parent / "scripts"))
from profile_utils import load_profile, prepare_robot_description


def resolve_profile(context):
    robot_profile = context.launch_configurations["robot_profile"]
    profile = load_profile(
        robot_profile,
        profile_file=context.launch_configurations.get("profile_file", ""),
        description_only=True,
    )
    use_sim_time = context.launch_configurations.get(
        "use_sim_time", "false"
    ).lower() in ("true", "1", "yes")

    if profile["description_type"] == "xacro":
        robot_description = xacro.process_file(profile['description_path']).toxml()
    else:
        description_urdf = Path(profile["description_path"])
        robot_description = description_urdf.read_text(encoding="utf-8")
    robot_description_param = ParameterValue(
        prepare_robot_description(profile, robot_description), value_type=str
    )

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": robot_description_param,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[
                {
                    "robot_description": robot_description_param,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=[
                "-d",
                PathJoinSubstitution(
                    [
                        FindPackageShare("serial_arm_ros2_control"),
                        "rviz",
                        "display.rviz",
                    ]
                ),
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_profile"),
            DeclareLaunchArgument("profile_file", default_value=""),
            DeclareLaunchArgument("resource_paths", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=resolve_profile),
        ]
    )
