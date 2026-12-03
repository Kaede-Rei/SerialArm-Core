#!/usr/bin/env python3
"""Verify mixed workcell geometry and per-device storage without real hardware."""
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
from profile_storage import profile_home
from profile_library import ProfileLibrary
from profiles import Inspector
from trajectory_library import TrajectoryLibrary
from workspace_scene import SceneRuntime

ROOT = Path(__file__).resolve().parents[3]


def arm(prefix=''):
    sphere = '<origin xyz="0.5 0 0"/><geometry><sphere radius="0.07"/></geometry>'
    anchor = '<origin xyz="0 0 0.25"/><geometry><sphere radius="0.07"/></geometry>'
    links = [f'<link name="{prefix}base"><collision>{anchor}</collision></link>']
    for index in range(1, 8):
        child = f'{prefix}link{index}'
        parent = f'{prefix}link{index-1}' if index > 1 else f'{prefix}base'
        body = f'<visual>{sphere}</visual><collision>{sphere}</collision>' if index == 7 else ''
        links.append(f'<link name="{child}">{body}</link>')
        links.append(f'<joint name="{prefix}j{index}" type="revolute"><parent link="{parent}"/>'
                     f'<child link="{child}"/><axis xyz="0 0 1"/>'
                     '<limit lower="-3" upper="3" effort="10" velocity="2"/></joint>')
    return ''.join(links)


def profiles(directory):
    fixtures = directory / 'fixture'
    fixtures.mkdir()
    split = '<robot name="independent">' + arm() + '</robot>'
    shared = ('<robot name="shared"><link name="torso"/>'
              '<joint name="left_mount" type="fixed"><parent link="torso"/><child link="l_base"/>'
              '<origin xyz="-0.5 0 0"/></joint>'
              '<joint name="right_mount" type="fixed"><parent link="torso"/><child link="r_base"/>'
              '<origin xyz="0.5 0 0" rpy="0 0 3.141592653589793"/></joint>'
              + arm('l_') + arm('r_') + '</robot>')
    (fixtures / 'split.urdf').write_text(split)
    (fixtures / 'shared.urdf').write_text(shared)
    manifest = directory / 'robot_profiles.yaml'
    entries = {}
    for name, model, prefix in [('split', 'split', ''), ('left', 'shared', 'l_'), ('right', 'shared', 'r_')]:
        joints = [f'{prefix}j{i}' for i in range(1, 8)]
        (fixtures / f'{name}.yaml').write_text(yaml.safe_dump({
            'model': {'urdf_path': model + '.urdf', 'joint_names': joints, 'base_frame': prefix + 'base',
                      'tool_frame': prefix + 'link7'}, 'control': {'runtime': {'write_enabled': False}}}))
        entries[name] = {'core': {'package': 'fixture', 'config': name + '.yaml'},
                         'description': {'package': 'fixture', 'urdf': model + '.urdf'}}
    manifest.write_text(yaml.safe_dump({'profiles': entries}))
    return {name: {'profile': name, 'profile_file': str(manifest), 'resource_paths': str(directory)}
            for name in entries}


def placement(x, yaw=0.0):
    return {'mount': {'xyz': [x, 0, 0], 'rpy': [0, 0, yaw]}}


def sample(angle=0.0, **extra):
    return {'positions': [angle, *([0] * 6)], 'known': True, **extra}


class WorkspaceSceneTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(prefix='serialarm-scene-')
        self.addCleanup(self.folder.cleanup)
        self.config = profiles(Path(self.folder.name))
        self.probe = SceneRuntime(Inspector(ROOT))
        self.addCleanup(self.probe.close)

    def configure(self, instances, groups):
        return self.probe.configure({
            'models': [{'id': id_, 'config': self.config[profile]} for id_, profile in instances],
            'groups': [{'id': id_, 'model': model, 'config': self.config[profile]} for id_, model, profile in groups],
        })['revision']

    def test_single_arm_and_independent_reused_names(self):
        version = self.configure([('A', 'split')], [('a', 'A', 'split')])
        result = self.probe.sample({'revision': version, 'models': {'A': placement(0)},
                                   'groups': {'a': sample()}})['current']
        self.assertEqual(len(result['frames']), 8)
        self.assertGreater(result['checked'], 0)
        self.assertFalse(result['contacts'])
        self.assertFalse(result['missing'])

        version = self.configure([('A', 'split'), ('B', 'split')], [('a', 'A', 'split'), ('b', 'B', 'split')])
        request = {'revision': version, 'models': {'A': placement(-0.5), 'B': placement(0.5, math.pi)},
                   'groups': {'a': sample(-math.pi / 3, live=True, stamp=100), 'b': sample(live=True, stamp=130)},
                   'target': {'group': 'a', **sample()}}
        result = self.probe.sample(request)
        self.assertFalse(result['current']['contacts'])
        self.assertIn(['A:link7', 'B:link7'], result['target']['contacts'])
        self.assertFalse(result['target']['unavailable'])

        request['groups']['b']['stamp'] = 300
        result = self.probe.sample(request)
        self.assertIn(['A:link7', 'B:link7'], result['current']['unavailable'])
        del request['models']['B']
        result = self.probe.sample(request)
        self.assertIn(['A:link7', 'B:link7'], result['target']['unavailable'])
        self.assertFalse(result['target']['contacts'])

    def test_shared_tree_and_third_instance_partial_coverage(self):
        groups = [('a', 'Body', 'left'), ('b', 'Body', 'right')]
        version = self.configure([('Body', 'left')], groups)
        request = {'revision': version, 'models': {'Body': placement(0)}, 'groups': {'a': sample(), 'b': sample()}}
        result = self.probe.sample(request)
        self.assertEqual(len(result['current']['frames']), 17)
        self.assertIn(['Body:l_link7', 'Body:r_link7'], result['current']['contacts'])
        with self.assertRaisesRegex(ValueError, 'already belongs'):
            self.configure([('Body', 'left')], groups + [('duplicate', 'Body', 'left')])
        self.assertEqual(self.probe.sample(request)['current']['contacts'], result['current']['contacts'])

        version = self.configure([('Body', 'left'), ('C', 'split')], groups + [('c', 'C', 'split')])
        request['revision'] = version
        request['models']['C'] = placement(3)
        request['groups']['c'] = {**sample(live=True), 'known': False}
        result = self.probe.sample(request)['current']
        self.assertEqual(len(result['frames']), 25)
        self.assertIn(['Body:l_link7', 'Body:r_link7'], result['contacts'])
        self.assertIn(['Body:l_link7', 'C:link7'], result['unavailable'])
        self.assertNotIn(['Body:l_link7', 'Body:r_link7'], result['unavailable'])

    def test_repeated_profile_instances_have_separate_artifacts(self):
        inspector = Inspector(ROOT)
        info = inspector.inspect(self.config['split'])
        library = TrajectoryLibrary(ROOT)
        readiness = ProfileLibrary(ROOT, inspector)
        old_readiness = Path(self.folder.name) / '.serialarm' / 'readiness' / 'split.yaml'
        old_readiness.parent.mkdir(parents=True)
        old_readiness.write_text(yaml.safe_dump({'profile': 'split', 'stages': {'bringup': {'result': 'pass'}}}))
        with patch.dict(os.environ, {'SERIAL_ARM_WORKSPACE_GROUP': ''}):
            legacy_home = profile_home(info, ROOT)
            scope = library.scope(info, ROOT)
            self.assertEqual(len(library._roots(scope)), 2)
            self.assertIn('stages', readiness._readiness_meta(info)[1])
        with patch.dict(os.environ, {'SERIAL_ARM_WORKSPACE_GROUP': 'left-device'}):
            left = profile_home(info, ROOT)
            scope = library.scope(info, ROOT)
            self.assertEqual(library._roots(scope), [left / '.serialarm' / 'teach-replay'])
            self.assertEqual(readiness._readiness_meta(info)[1], {})
        with patch.dict(os.environ, {'SERIAL_ARM_WORKSPACE_GROUP': 'right-device'}):
            right = profile_home(info, ROOT)
        self.assertEqual(left.parent, right.parent)
        self.assertNotEqual(left, right)
        self.assertTrue(left.is_relative_to(legacy_home))


if __name__ == '__main__':
    unittest.main()
