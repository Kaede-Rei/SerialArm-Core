from pathlib import Path
import sys
import xacro
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

sys.path.append(str(Path(__file__).resolve().parent.parent / "scripts"))
from profile_utils import load_profile, prepare_robot_description


def resolve_profile(context):
    robot_profile = context.launch_configurations["robot_profile"]
    profile = load_profile(
        robot_profile,
        profile_file=context.launch_configurations.get("profile_file", ""),
        resource_paths=context.launch_configurations.get("resource_paths", ""),
        chain_id=context.launch_configurations.get("chain_id", ""),
    )
    use_sim_time = context.launch_configurations.get(
        "use_sim_time", "false"
    ).lower() in ("true", "1", "yes")
    config_file = profile["core_config_path"]
    hardware_plugin = profile["hardware_plugin"]
    hardware_config = profile["hardware_config_path"]
    serial_port = context.launch_configurations.get("serial_port", "")
    baudrate = context.launch_configurations.get("baudrate", "")
    bus = context.launch_configurations.get("bus", "")
    controllers_file = profile["controllers_path"]
    description_xacro = profile["ros2_control_xacro_path"]
    robot_description = xacro.process_file(description_xacro, mappings={
        'config_file': config_file, 'hardware_plugin': hardware_plugin,
        'hardware_config': hardware_config, 'serial_port': serial_port,
        'baudrate': str(baudrate), 'bus': bus,
    }).toxml()
    robot_description_param = ParameterValue(
        prepare_robot_description(profile, robot_description), value_type=str
    )
    controller_manager_name = context.launch_configurations.get(
        "controller_manager_name", "/controller_manager"
    )

    manager_path = Path(controller_manager_name)
    if not manager_path.name:
        raise ValueError('controller_manager_name requires a node name')
    robot_namespace = str(manager_path.parent) if str(manager_path.parent) != '.' else ''
    controller_config = yaml.safe_load(Path(controllers_file).read_text(encoding='utf-8')) or {}
    manager_parameters = (controller_config.get(manager_path.name) or
                          controller_config.get('controller_manager') or {}).get('ros__parameters', {})

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=robot_namespace,
        parameters=[
            {
                "robot_description": robot_description_param,
                "use_sim_time": use_sim_time,
            }
        ],
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name=manager_path.name,
        namespace=robot_namespace,
        parameters=[
            {"robot_description": robot_description_param},
            controllers_file,
            manager_parameters,
        ],
        remappings=[
            ("~/robot_description", "robot_description"),
        ],
    )
    controller_spawners = [
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=robot_namespace,
            arguments=[
                controller_name,
                "--controller-manager",
                controller_manager_name,
            ],
        )
        for controller_name in profile["controller_names"]
    ]
    return [
        robot_state_publisher,
        ros2_control_node,
        *controller_spawners,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_profile"),
            DeclareLaunchArgument("chain_id", default_value=""),
            DeclareLaunchArgument("profile_file", default_value=""),
            DeclareLaunchArgument("resource_paths", default_value=""),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("serial_port", default_value=""),
            DeclareLaunchArgument("baudrate", default_value=""),
            DeclareLaunchArgument("bus", default_value=""),
            DeclareLaunchArgument(
                "controller_manager_name", default_value="/controller_manager"
            ),
            OpaqueFunction(function=resolve_profile),
        ]
    )
