"""Resolve both MoveIt processes from the same Profile as hardware.launch.py"""
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

sys.path.insert(0, str(Path(get_package_share_directory("serial_arm_ros2_control")) / "scripts"))
from profile_utils import load_profile, prepare_robot_description, resolve_package_path


CONFIG = Path(get_package_share_directory("seeed_b601_dm_moveit_config")) / "config"
JOINTS = [f"joint{i}" for i in range(1, 7)]
CONTROLLER = "joint_trajectory_controller"


def read_yaml(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def add_fixed_contacts(robot, srdf):
    """仅为 MoveIt 的固定装配补充静态接触，保留原模型及其它碰撞检查"""
    existing = {frozenset((p.get("link1"), p.get("link2"))) for p in srdf.findall("disable_collisions")}

    def allow(first, second, reason):
        if frozenset((first, second)) not in existing:
            ET.SubElement(srdf, "disable_collisions", link1=first, link2=second, reason=reason)

    def fixed(name, parent, child):
        joint = robot.find(f"joint[@name='{name}'][@type='fixed']")
        return (joint is not None and joint.find(f"parent[@link='{parent}']") is not None
                and joint.find(f"child[@link='{child}']") is not None)

    if fixed("end_joint", "link6", "end_link"):
        allow("link6", "end_link", "Adjacent")

    # 标准夹指的交叉齿条只在此处按 ROS 六轴模型的固定中立位处理
    # Soft、可动夹指和偏置装配继续检查两指之间的碰撞
    if robot.get("name") != "ReBot_Arm_DM":
        return
    for name in ("finger_left", "finger_right"):
        if not fixed(name, "end_link", f"{name}_link"):
            return
        origin = robot.find(f"joint[@name='{name}']/origin")
        if origin is None or any(tuple(map(float, origin.get(key, "").split())) != (0., 0., 0.)
                                 for key in ("xyz", "rpy")):
            return
    allow("finger_left_link", "finger_right_link", "Always")


def descriptions(profile):
    description = profile["description"]
    urdf = prepare_robot_description(profile, Path(profile["description_path"]).read_text(encoding="utf-8"))
    robot = ET.fromstring(urdf)
    srdf = ET.parse(resolve_package_path(description["package"], description["srdf"])).getroot()
    model = read_yaml(profile["core_config_path"])["model"]
    active = [j.get("name") for j in robot.findall("joint") if j.get("type") != "fixed"]
    tip = "soft_gripper_tcp" if robot.find("link[@name='soft_gripper_tcp']") is not None else "end_link"
    if (robot.get("name") != srdf.get("name") or active != JOINTS or model["joint_names"] != JOINTS
            or model["base_frame"] != "base_link" or model["tool_frame"] != tip
            or robot.find(f"link[@name='{tip}']") is None):
        raise ValueError("B601 的 URDF、SRDF 与 Core 六轴模型或工具坐标系不匹配")
    if description["package"] == "seeed_b601_dm_description":
        add_fixed_contacts(robot, srdf)
    group = ET.SubElement(srdf, "group", name="arm")
    ET.SubElement(group, "chain", base_link="base_link", tip_link=tip)
    # 仅添加命名参考姿态，启动时不发送关节目标
    home = ET.SubElement(srdf, "group_state", name="home", group="arm")
    for joint in JOINTS:
        ET.SubElement(home, "joint", name=joint, value="0.0")
    return {
        "robot_description": ParameterValue(urdf, value_type=str),
        "robot_description_semantic": ParameterValue(ET.tostring(srdf, encoding="unicode"), value_type=str),
    }


def launch_node(context, executable):
    args = context.launch_configurations
    profile = load_profile(args["robot_profile"], chain_id=args.get("chain_id", ""),
                           profile_file=args.get("profile_file", ""), resource_paths=args.get("resource_paths", ""))
    joints = read_yaml(profile["controllers_path"])[CONTROLLER]["ros__parameters"]["joints"]
    if CONTROLLER not in profile["controller_names"] or joints != JOINTS:
        raise ValueError("B601 轨迹控制器未启用或关节顺序不匹配")

    ompl = read_yaml(Path(get_package_share_directory("moveit_configs_utils")) / "default_configs/ompl_planning.yaml")
    ompl["planner_configs"] = {"RRTConnect": {"type": "geometric::RRTConnect", "range": 0.0}}
    ompl["arm"] = {"planner_configs": ["RRTConnect"]}
    common = {
        **descriptions(profile),
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
        "robot_description_kinematics": {"arm": {
            "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
            "kinematics_solver_search_resolution": 0.005,
            "kinematics_solver_timeout": 0.05,
        }},
        "robot_description_planning": read_yaml(CONFIG / "joint_limits.yaml"),
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl,
    }
    if executable == "rviz2":
        return [Node(package="rviz2", executable="rviz2", parameters=[common],
                     arguments=["-d", str(CONFIG / "moveit.rviz")], output="log")]
    execution = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": [CONTROLLER],
            CONTROLLER: {"type": "FollowJointTrajectory", "action_ns": "follow_joint_trajectory",
                         "default": True, "joints": joints},
        },
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    return [Node(package="moveit_ros_move_group", executable="move_group",
                 parameters=[common, execution], output="screen")]


def launch_description(executable):
    return LaunchDescription([
        DeclareLaunchArgument("robot_profile"),
        DeclareLaunchArgument("profile_file", default_value=""),
        DeclareLaunchArgument("resource_paths", default_value=""),
        DeclareLaunchArgument("chain_id", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=launch_node, args=[executable]),
    ])
