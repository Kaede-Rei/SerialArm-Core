"""在已加载 ROS 2 和 serial_arm Python 绑定的环境中离线验证两种 B601-DM 配置"""
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import yaml


SRC = Path(__file__).resolve().parents[1] / "src"
CONTROL = SRC / "serial_arm/bringup/ros2_control"
PACKAGE = "seeed_b601_dm_description"
DESCRIPTION = SRC / "robot_supports/robots/seeed_b601_dm/description"
JOINTS = [f"joint{i}" for i in range(1, 7)]


def launch_nodes(name, profile, **overrides):
    """只求值 launch 文件的参数，不建立节点或启动控制器"""
    from launch import LaunchContext

    spec = importlib.util.spec_from_file_location(name, CONTROL / "launch" / f"{name}.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(robot_profile=profile, **overrides)
    with patch.object(module, "Node", lambda **kwargs: kwargs):
        nodes = module.resolve_profile(context)
    xml = nodes[0]["parameters"][0]["robot_description"].evaluate(context)
    return ET.fromstring(xml), nodes


@unittest.skipUnless(importlib.util.find_spec("launch_ros"), "需加载 ROS 2 环境")
class SeeedRos2(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        share = Path(temp.name) / "share"
        index = share / "ament_index/resource_index/packages"
        index.mkdir(parents=True)
        for name, source in {
            PACKAGE: DESCRIPTION,
            "serial_arm_ros2_control": CONTROL,
            "serial_arm_robot_profiles": SRC / "robot_supports/profiles",
        }.items():
            (share / name).symlink_to(source, target_is_directory=True)
            (index / name).touch()
        paths = os.pathsep.join([temp.name, os.environ.get("AMENT_PREFIX_PATH", "")])
        env = patch.dict(os.environ, AMENT_PREFIX_PATH=paths)
        env.start()
        self.addCleanup(env.stop)

    def check_model(self, model, source, tool):
        self.assertEqual(model.get("name"), source.get("name"))
        links = {link.get("name") for link in model.findall("link")}
        self.assertIn(tool, links)
        self.assertEqual(links, {link.get("name") for link in source.findall("link")})
        joints = model.findall("joint")
        self.assertEqual([j.get("name") for j in joints if j.get("type") != "fixed"], JOINTS)
        for name in ("finger_left", "finger_right"):
            key = f"joint[@name='{name}']"
            joint = model.find(key)
            self.assertEqual(joint.get("type"), "fixed")
            self.assertIsNone(joint.find("mimic"))
            self.assertEqual(joint.find("origin").attrib, source.find(key + "/origin").attrib)

        # 仅主臂六轴有反馈，所有其他坐标系必须能通过静态变换从基座到达
        reached = {"base_link"}
        for _ in range(len(joints)):
            for joint in joints:
                if joint.find("parent").get("link") in reached:
                    reached.add(joint.find("child").get("link"))
        self.assertEqual(reached, links)
        self.assertEqual(len(joints), len(links) - 1)
        meshes = model.findall(".//mesh")
        self.assertEqual(len(meshes), len(source.findall(".//mesh")))
        for mesh in meshes:
            uri = mesh.get("filename")
            prefix = f"package://{PACKAGE}/"
            self.assertTrue(uri.startswith(prefix), uri)
            self.assertTrue((DESCRIPTION / uri[len(prefix):]).is_file(), uri)

    def test_builtin_arm_defaults(self):
        def load(path):
            return yaml.safe_load(path.read_text())

        config = DESCRIPTION / "config"
        standard, soft = (load(config / "core" / f"Seeed-B601-DM{suffix}.yaml")
                          for suffix in ("", "-Soft"))
        for key in ("urdf_path", "tool_frame"):
            self.assertNotEqual(standard["model"].pop(key), soft["model"].pop(key))
        self.assertEqual(standard, soft)
        self.assertEqual(load(config / "hardware.yaml"), load(config / "hardware_soft.yaml"))
        dm = load(SRC / "robot_supports/robots/dm_arm/description/config/core/dm_arm.yaml")
        for mode in ("rigid", "compliant", "drag"):
            self.assertEqual(dm["control"]["controller"][mode], soft["control"]["controller"][mode])

    def test_profiles(self):
        for profile, hardware, tool in (
            ("Seeed-B601-DM", "hardware.yaml", "end_link"),
            ("Seeed-B601-DM-Soft", "hardware_soft.yaml", "soft_gripper_tcp"),
        ):
            with self.subTest(profile=profile):
                core_path = DESCRIPTION / "config/core" / f"{profile}.yaml"
                core = yaml.safe_load(core_path.read_text())
                source = ET.parse(core_path.parent / core["model"]["urdf_path"]).getroot()
                self.assertEqual(core["model"]["joint_names"], JOINTS)
                self.assertEqual(core["model"]["tool_frame"], tool)
                self.assertFalse(core["control"]["runtime"]["write_enabled"])
                display, _ = launch_nodes("display", profile)
                self.check_model(display, source, tool)
                overrides = dict(serial_port="/offline", baudrate="921600", bus="main_can")
                model, nodes = launch_nodes("hardware", profile, **overrides)
                self.check_model(model, source, tool)
                system = model.find("ros2_control")
                self.assertEqual(system.findtext("hardware/plugin"), "serial_arm_ros2_control/SerialArmSystem")
                params = {p.get("name"): p.text for p in system.findall("hardware/param")}
                self.assertEqual(Path(params["config_file"]).resolve(), core_path)
                self.assertEqual(Path(params["hardware_config"]).resolve(), DESCRIPTION / "config" / hardware)
                self.assertIn("serial_arm_hardware_damiao", params["hardware_plugin"])
                for key, value in overrides.items():
                    self.assertEqual(params[key], value)
                self.assertEqual([j.get("name") for j in system.findall("joint")], JOINTS)
                for joint in system.findall("joint"):
                    commands = [i.get("name") for i in joint.findall("command_interface")]
                    states = [i.get("name") for i in joint.findall("state_interface")]
                    self.assertEqual(commands, ["position", "velocity"])
                    self.assertEqual(states, ["position", "velocity", "effort"])

                controllers = Path(nodes[1]["parameters"][1])
                self.assertEqual(controllers.resolve(), DESCRIPTION / "config/ros2_controllers.yaml")
                config = yaml.safe_load(controllers.read_text())
                manager = config["controller_manager"]["ros__parameters"]
                self.assertEqual(manager["update_rate"], 200)
                self.assertEqual(manager["update_rate"], core["control"]["runtime"]["ctrl_frequency_hz"])
                spawned = [node["arguments"][0] for node in nodes[2:]]
                self.assertEqual(spawned, ["joint_state_broadcaster", "joint_trajectory_controller"])
                trajectory = config["joint_trajectory_controller"]["ros__parameters"]
                self.assertEqual(trajectory["joints"], JOINTS)
                self.assertEqual(trajectory["command_interfaces"], ["position", "velocity"])
                self.assertEqual(trajectory["state_interfaces"], ["position", "velocity"])
                self.assertFalse(trajectory["allow_partial_joints_goal"])


if __name__ == "__main__":
    unittest.main()
