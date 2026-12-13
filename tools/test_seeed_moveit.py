"""Use a temporary ament index and build launch actions without starting any nodes"""
import os
from pathlib import Path
import runpy
import sys
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from launch import LaunchContext
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from serial_arm import SerialArmError
import yaml


ROOT = Path(__file__).resolve().parents[1]
ROBOT = ROOT / "src/robot_supports/robots/seeed_b601_dm"
PACKAGE = "seeed_b601_dm_moveit_config"
JOINTS = [f"joint{i}" for i in range(1, 7)]


class SeeedMoveIt(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.prefix = Path(tmp.name)
        cls.share = cls.prefix / "share"
        index = cls.share / "ament_index/resource_index/packages"
        index.mkdir(parents=True)
        for package, source in {
            PACKAGE: ROBOT / "moveit_config" / PACKAGE,
            "serial_arm_ros2_control": ROOT / "src/serial_arm/bringup/ros2_control",
            "serial_arm_robot_profiles": ROOT / "src/robot_supports/profiles",
            "seeed_b601_dm_description": ROBOT / "description",
            "dm_arm_description": ROBOT.parent / "dm_arm/description",
            "dm_arm_with_gripper": ROBOT.parent / "dm_arm/moveit_config/dm_arm_with_gripper",
        }.items():
            (index / package).touch()
            (cls.share / package).symlink_to(source, target_is_directory=True)
        env = patch.dict(os.environ, AMENT_PREFIX_PATH=str(cls.prefix) + os.pathsep + os.environ["AMENT_PREFIX_PATH"],
                         SERIAL_ARM_RESOURCE_PATH=str(cls.prefix))
        env.start()
        cls.addClassCleanup(env.stop)
        cls.profile_file = cls.share / "serial_arm_robot_profiles/config/robot_profiles.yaml"

    def parameters(self, name, launch, chain="main"):
        entry = self.share / PACKAGE / "launch" / f"{launch}.launch.py"
        description = runpy.run_path(str(entry))["generate_launch_description"]()
        context = LaunchContext()
        context.launch_configurations.update(robot_profile=name, chain_id=chain, profile_file=str(self.profile_file),
                                             resource_paths=str(self.prefix), use_sim_time="true")
        function, = [a for a in description.entities if isinstance(a, OpaqueFunction)]
        with patch.object(sys.modules["seeed_moveit"], "Node", wraps=Node) as factory:
            node, = function.execute(context)
        self.assertIsInstance(node, Node)
        kwargs = factory.call_args.kwargs
        self.assertEqual(kwargs["executable"], "move_group" if launch == "move_group" else "rviz2")
        if launch == "moveit_rviz":
            self.assertTrue(Path(kwargs["arguments"][1]).is_file())
        resolved = evaluate_parameters(context, normalize_parameters(kwargs["parameters"]))
        return {name: value for group in resolved for name, value in group.items()}

    def test_parent_passes_selected_profile_to_all_includes(self):
        entry = self.share / "serial_arm_ros2_control/launch/moveit.launch.py"
        resolve = runpy.run_path(str(entry))["resolve_profile"]
        for name in ("Seeed-B601-DM", "Seeed-B601-DM-Soft", "DM-Arm"):
            with self.subTest(profile=name):
                expected = dict(robot_profile=name, chain_id="main", profile_file=str(self.profile_file),
                                resource_paths=str(self.prefix), use_sim_time="true")
                parent = LaunchContext()
                parent.launch_configurations.update(expected)
                includes = resolve(parent)
                self.assertEqual(len(includes), 3)
                for include in includes:
                    # Validate required arguments in the real IncludeLaunchDescription without starting any nodes
                    child = LaunchContext()
                    for action in include.execute(parent):
                        if isinstance(action, SetLaunchConfiguration):
                            action.execute(child)
                    self.assertEqual({key: child.launch_configurations[key] for key in expected}, expected)

    def test_both_launch_files_use_the_selected_profile(self):
        profiles = yaml.safe_load(self.profile_file.read_text())["profiles"]
        for name, tip in (("Seeed-B601-DM", "end_link"), ("Seeed-B601-DM-Soft", "soft_gripper_tcp")):
            with self.subTest(profile=name):
                group = self.parameters(name, "move_group")
                rviz = self.parameters(name, "moveit_rviz")
                for key in ("robot_description", "robot_description_semantic", "use_sim_time"):
                    self.assertEqual(group[key], rviz[key])
                self.assertTrue(group["use_sim_time"])
                robot = ET.fromstring(group["robot_description"])
                srdf = ET.fromstring(group["robot_description_semantic"])
                self.assertEqual(robot.get("name"), srdf.get("name"))
                self.assertEqual([j.get("name") for j in robot.findall("joint") if j.get("type") != "fixed"], JOINTS)
                for side in ("left", "right"):
                    self.assertEqual(robot.find(f"joint[@name='finger_{side}']").get("type"), "fixed")
                for mesh in robot.iter("mesh"):
                    self.assertTrue(mesh.get("filename").startswith("package://seeed_b601_dm_description/"))
                    self.assertTrue((self.share / mesh.get("filename").removeprefix("package://")).is_file())
                chain = srdf.find("group[@name='arm']/chain")
                self.assertEqual(chain.attrib, {"base_link": "base_link", "tip_link": tip})
                home = srdf.findall("group_state[@name='home']/joint")
                self.assertEqual([(j.get("name"), float(j.get("value"))) for j in home], [(j, 0.) for j in JOINTS])
                source = ET.parse(ROBOT / "description" / profiles[name]["description"]["srdf"])
                expected = [p.attrib for p in source.findall("disable_collisions")]
                expected.append(dict(link1="link6", link2="end_link", reason="Adjacent"))
                if name == "Seeed-B601-DM":
                    expected.append(dict(link1="finger_left_link", link2="finger_right_link", reason="Always"))
                self.assertEqual([p.attrib for p in srdf.findall("disable_collisions")], expected)
                key = "moveit_simple_controller_manager.joint_trajectory_controller."
                self.assertEqual(group[key + "action_ns"], "follow_joint_trajectory")
                self.assertEqual(list(group[key + "joints"]), JOINTS)
                core = yaml.safe_load((ROBOT / "description" / profiles[name]["core"]["config"]).read_text())
                self.assertEqual(core["safety_policy"]["max_acc"], {
                    joint: group[f"robot_description_planning.joint_limits.{joint}.max_acceleration"] for joint in JOINTS
                })
                for kind in ("velocity", "acceleration"):
                    self.assertEqual(group[f"robot_description_planning.default_{kind}_scaling_factor"], 0.2)
                    for joint in JOINTS:
                        self.assertEqual(group[f"robot_description_planning.joint_limits.{joint}.max_{kind}"], 1.0)

    def test_only_fixed_neutral_assembly_contacts_are_allowed(self):
        group = self.parameters("Seeed-B601-DM", "move_group")
        wrist = ("link6", "end_link")
        fingers = ("finger_left_link", "finger_right_link")
        for path, attr, value, remaining in (
            ("joint[@name='end_joint']", "type", "revolute", fingers),
            ("joint[@name='end_joint']/parent", "link", "link5", fingers),
            ("joint[@name='finger_left']", "type", "prismatic", wrist),
            ("joint[@name='finger_right']", "type", "prismatic", wrist),
            ("joint[@name='finger_right']/origin", "xyz", "0 0.01 0", wrist),
        ):
            with self.subTest(path=path):
                robot = ET.fromstring(group["robot_description"])
                robot.find(path).set(attr, value)
                srdf = ET.Element("robot")
                add_contacts = sys.modules["seeed_moveit"].add_fixed_contacts
                add_contacts(robot, srdf)
                add_contacts(robot, srdf)
                self.assertEqual([(p.get("link1"), p.get("link2")) for p in srdf.findall("disable_collisions")],
                                 [remaining])

    def test_unknown_chain_is_not_silently_ignored(self):
        with self.assertRaisesRegex(SerialArmError, "unknown"):
            self.parameters("Seeed-B601-DM", "move_group", chain="unknown")


if __name__ == "__main__":
    unittest.main()
