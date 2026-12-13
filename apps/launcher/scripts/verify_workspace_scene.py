#!/usr/bin/env python3
"""Verify mixed workcell geometry and per-device storage without real hardware."""
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import Mock, patch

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

    def test_rl_availability_tracks_the_selected_chain(self):
        inspector = Inspector(ROOT)
        manifest = Path(self.config['left']['profile_file'])
        entries = yaml.safe_load(manifest.read_text())['profiles']
        shared = {'description': entries['left']['description'], 'chains': {
            side: {'name': side, 'core': entries[side]['core'], 'hardware': {}} for side in ('left', 'right')}}
        manifest.write_text(yaml.safe_dump({'profiles': {'dual': shared}}))
        path = manifest.parent / 'fixture/left.yaml'
        core = yaml.safe_load(path.read_text())
        original = core['model']

        def check(side, expected, installed=True):
            with patch.object(inspector, 'rl_probe', return_value=installed):
                result = inspector.inspect({**self.config['left'], 'profile': 'dual', 'chain_id': side})
            self.assertEqual(result['adapter_status']['rl'], {'configured': expected, 'installed': installed})
            self.assertEqual(result['available']['rl'], expected and installed)

        check('left', True, installed=False)
        for changes, expected in [
                ({'base_frame': 'torso', 'joint_names': ['l_j7', 'l_j2']}, True),
                ({'base_frame': 'l_link2', 'joint_names': ['l_j4']}, True),
                ({'joint_names': ['right_mount']}, False), ({'joint_names': ['r_j1']}, False),
                ({'joint_names': ['l_j1', 'l_j1']}, False), ({'joint_names': 'l_j1'}, False),
                ({'tool_frame': None}, False), ({'base_frame': 'unknown'}, False),
                ({'base_frame': 'torso', 'joint_names': ['left_mount']}, False)]:
            with self.subTest(changes=changes):
                path.write_text(yaml.safe_dump({**core, 'model': {**original, **changes}}))
                check('left', expected)
        check('right', True)
        (path.parent / 'shared.urdf').write_text('<robot>')
        check('right', False)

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

    def test_explicit_collision_pairs_only_apply_within_one_model(self):
        urdf = Path(self.folder.name) / 'fixture' / 'split.urdf'
        tree = ET.parse(urdf)
        for name in ('link5', 'link6'):
            tree.find(f"link[@name='{name}']").append(tree.find("link[@name='link7']/collision"))
        tree.write(urdf)
        instances = [('A', 'split'), ('B', 'split')]
        groups = [('a', 'A', 'split'), ('b', 'B', 'split')]
        request = {'revision': self.configure(instances, groups), 'models': {'A': placement(0), 'B': placement(0)},
                   'groups': {'a': sample(), 'b': sample()}, 'target': {'group': 'a', **sample()}}
        baseline = self.probe.sample(request)
        allowed_pair = ['A:link6', 'A:link7']
        self.assertIn(allowed_pair, baseline['current']['contacts'])

        sidecar = urdf.with_suffix('.srdf')
        sidecar.write_text('<robot name="independent">'
                           '<disable_collisions link1="link6" link2="link7" reason="Adjacent"/>'
                           '</robot>')
        request['revision'] = self.configure(instances, groups)
        checked = self.probe.sample(request)
        for preview in ('current', 'target'):
            self.assertNotIn(allowed_pair, checked[preview]['contacts'])
            self.assertIn(['A:link5', 'A:link7'], checked[preview]['contacts'])
            self.assertIn(['A:link6', 'B:link7'], checked[preview]['contacts'])

        sidecar.write_text(sidecar.read_text().replace('link7', 'unknown-link'))
        with self.assertRaisesRegex(ValueError, 'invalid URDF link pair'):
            self.configure(instances, groups)

    def test_declared_collision_resource_does_not_silently_fall_back(self):
        manifest = Path(self.config['split']['profile_file'])
        data = yaml.safe_load(manifest.read_text())
        data['profiles']['split']['description']['srdf'] = 'arm.srdf'
        manifest.write_text(yaml.safe_dump(data))
        folder = manifest.parent / 'fixture'
        (folder / 'split.srdf').write_text('<robot name="independent"/>')
        with self.assertRaisesRegex(ValueError, 'Invalid collision SRDF.*arm.srdf'):
            self.configure([('A', 'split')], [('a', 'A', 'split')])
        (folder / 'arm.srdf').write_text('<robot name="other"/>')
        with self.assertRaisesRegex(ValueError, 'robot name does not match'):
            self.configure([('A', 'split')], [('a', 'A', 'split')])

    def test_soft_gripper_neutral_check_is_separate_from_live_feedback(self):
        profile = 'Seeed-B601-DM-Soft'
        self.config[profile] = {'profile': profile, 'resource_paths': str(ROOT / 'src'),
                                'profile_file': str(ROOT / 'src/robot_supports/profiles/config/robot_profiles.yaml')}
        revision = self.configure([('A', profile)], [('a', 'A', profile)])
        group = dict(live=True, stamp=100, positions=[0] * 6, known=True)
        request = dict(revision=revision, models={'A': placement(0)}, groups={'a': group},
                       target=dict(group='a', positions=[0.1, 0, 0, 0, 0, 0], known=True))
        sample = self.probe.sample(request)
        for pose in ('current', 'target'):
            result = sample[pose]
            self.assertEqual(result['checked'], 22)
            self.assertEqual(len(result['unavailable']), 15)
            self.assertEqual(result['neutral_gripper'], {'checked': 15, 'contacts': []})
        del group['stamp']
        stale = self.probe.sample(request)['current']
        self.assertTrue(stale['unavailable'])
        self.assertNotIn('neutral_gripper', stale)
        group['live'] = False
        offline = self.probe.sample(request)['current']
        self.assertEqual(offline['checked'], 37)
        self.assertFalse(offline['unavailable'])
        self.assertNotIn('neutral_gripper', offline)

    def test_dm_arm_source_matrix_at_zero(self):
        self.config['DM-Arm'] = {
            'profile': 'DM-Arm', 'resource_paths': str(ROOT / 'src'),
            'profile_file': str(ROOT / 'src/robot_supports/profiles/config/robot_profiles.yaml')}
        revision = self.configure([('A', 'DM-Arm')], [('a', 'A', 'DM-Arm')])
        self.assertEqual(len(self.probe.native_config['models'][0]['excluded_pairs']), 17)
        request = {'revision': revision, 'models': {'A': placement(0)},
                   'groups': {'a': {'known': True, 'positions': [0] * 6}}}
        current = self.probe.sample(request)['current']
        self.assertEqual(current['checked'], 19)
        self.assertFalse(current['contacts'] or current['unavailable'] or current['missing'])
        request['groups']['a']['known'] = False
        current = self.probe.sample(request)['current']
        self.assertFalse(current['checked'])
        self.assertTrue(current['unavailable'])

    def test_standalone_profile_loads_moveit_matrix_for_matching_urdf(self):
        root = Path(self.folder.name)
        urdf = root / 'fixture/split.urdf'
        tree = ET.parse(urdf)
        for name in ('link5', 'link6'):
            tree.find(f"link[@name='{name}']").append(tree.find("link[@name='link7']/collision"))
        tree.write(urdf)
        other = urdf.with_name('other.urdf')
        other.write_text(urdf.read_text())
        package = root / 'planning'
        package.mkdir()
        (package / 'package.xml').write_text('<package><name>fixture_planning</name></package>')
        (package / '.setup_assistant').write_text(yaml.safe_dump({'moveit_setup_assistant_config': {
            'urdf': {'package': 'fixture_planning', 'relative_path': 'model.urdf.xacro'},
            'srdf': {'relative_path': 'arm.srdf'}}}))
        (package / 'arm.srdf').write_text('<robot name="independent">'
            '<disable_collisions link1="link6" link2="link7" reason="Adjacent"/></robot>')
        wrapper = package / 'model.urdf.xacro'
        include = ('<robot name="independent" xmlns:xacro="http://www.ros.org/wiki/xacro">'
                   '<xacro:include filename="$(find fixture)/split.urdf"/></robot>')

        def contacts():
            revision = self.configure([('A', 'split'), ('B', 'split')], [('a', 'A', 'split'), ('b', 'B', 'split')])
            return self.probe.sample({'revision': revision, 'models': {'A': placement(0), 'B': placement(0)},
                                      'groups': {'a': sample(), 'b': sample()}})['current']['contacts']

        wrapper.write_text(include)
        pairs = contacts()
        self.assertNotIn(['A:link6', 'A:link7'], pairs)
        self.assertIn(['A:link5', 'A:link7'], pairs)
        self.assertIn(['A:link6', 'B:link7'], pairs)
        # Even an identically named robot with identical links is a different source.
        wrapper.write_text(include.replace('split.urdf', 'other.urdf'))
        self.assertIn(['A:link6', 'A:link7'], contacts())
        wrapper.write_text(include.replace('</robot>', '<link name="extra"/></robot>'))
        self.assertIn(['A:link6', 'A:link7'], contacts())
        wrapper.write_text(include)
        other_package = root / 'other_planning'
        other_package.mkdir()
        (other_package / '.setup_assistant').write_text(yaml.safe_dump({'moveit_setup_assistant_config': {
            'urdf': {'package': 'fixture', 'relative_path': 'split.urdf'},
            'srdf': {'relative_path': 'arm.srdf'}}}))
        (other_package / 'arm.srdf').write_text('<robot name="independent"/>')
        self.assertIn(['A:link6', 'A:link7'], contacts())

    def test_description_import_creates_one_profile_with_named_chains(self):
        root = Path(self.folder.name)
        inspector = Inspector(ROOT)
        with patch.dict(os.environ, {'SERIAL_ARM_PROFILE_LIBRARY': str(root / 'library.yaml')}):
            library = ProfileLibrary(ROOT, inspector)
        chains = [{
            'id': name, 'name': '左臂' if name == 'left' else '右臂', 'base_frame': 'torso', 'tool_frame': f'{prefix}link7',
            'joint_names': [f'{prefix}j{i}' for i in range(1, 8)],
        } for name, prefix in [('left', 'l_'), ('right', 'r_')]]
        source = root / 'fixture' / 'shared.urdf'
        model = ET.parse(source)
        for link in model.getroot().findall('link'):
            link.append(ET.fromstring('<inertial><mass value="0.5"/>'
                '<inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>'))
        model.write(source)
        options = {'source': str(source), 'destination': str(root), 'profile': 'shared-device'}
        with self.assertRaisesRegex(ValueError, 'overlap'):
            library.create_profile({**options, 'chains': [chains[0], {**chains[0], 'id': 'duplicate', 'name': '重复链'}]})
        self.assertFalse((root / 'shared-device').exists())
        self.assertFalse(library.library_file.exists())

        result = library.create_profile({**options, 'chains': chains})
        manifest = Path(result['profile_file'])
        entries = yaml.safe_load(manifest.read_text())['profiles']
        self.assertEqual(set(entries), {'shared-device'})
        self.assertEqual(set(entries['shared-device']['chains']), {'left', 'right'})
        library.register(str(manifest), 'shared-device', result['resource_paths'])
        self.assertEqual(set(library._library_data()['profiles']), {'shared-device'})
        configs = [{**result['config'], 'chain_id': chain['id']} for chain in chains]
        infos = [inspector.inspect(config) for config in configs]
        self.assertEqual(infos[0]['model_identity']['urdf_path'], infos[1]['model_identity']['urdf_path'])
        self.assertNotEqual(infos[0]['resources']['core'], infos[1]['resources']['core'])
        self.assertNotEqual(infos[0]['resources']['hardware'], infos[1]['resources']['hardware'])
        for info, chain in zip(infos, chains):
            self.assertEqual(info['model_identity']['joint_names'], chain['joint_names'])
        renamed = library.rename_chain(configs[0], '第一控制链')
        self.assertEqual(renamed['chains'][0], {'id': 'left', 'name': '第一控制链'})
        self.assertEqual(inspector.inspect(configs[0])['fingerprint'], infos[0]['fingerprint'])

        first = {**configs[0], 'device_id': 'device-a'}
        second = {**configs[0], 'device_id': 'device-b'}
        catalogue = library.list([[first, {**configs[1], 'device_id': 'device-a'}]])
        entry = next(item for item in catalogue['profiles'] if item['profile'] == 'shared-device')
        self.assertEqual(entry['readiness']['info']['device_id'], 'device-a')
        self.assertEqual(entry['chains'], renamed['chains'])
        incomplete = library._readiness({**first, 'serial_port': '/dev/unconfigured-arm'})
        self.assertTrue(incomplete['connection_readiness']['offline_connectable'])
        self.assertFalse(incomplete['connection_readiness']['hardware_connectable'])
        self.assertEqual(incomplete['setup_issues'][0]['path'], 'hardware.buses')
        blocker_ids = [item['id'] for item in incomplete['connection_readiness']['feedback_blockers']]
        self.assertIn('hardware.buses', blocker_ids)
        self.assertIn('profile_entry.hardware.plugin', blocker_ids)
        self.assertIn('hardware_access', blocker_ids)
        editable = library.profile_editor_load(first)
        editable['core']['calibration']['joints']['l_j1']['joint_zero_offset'] = 0.1
        saved = library.profile_editor_save(first, editable)
        self.assertEqual(saved['core']['calibration']['joints']['l_j1']['joint_zero_offset'], 0.1)
        self.assertEqual(library.profile_editor_load(second)['core']['calibration']['joints']['l_j1']['joint_zero_offset'], 0.0)
        self.assertEqual(library.profile_editor_load(configs[0])['core']['calibration']['joints']['l_j1']['joint_zero_offset'], 0.0)
        self.assertNotEqual(profile_home(inspector.inspect(first), ROOT), profile_home(inspector.inspect(second), ROOT))

        # Bind a synthetic observation to the same saved device and chain.
        # No working hardware driver or real session is opened by this test.
        info = inspector.inspect(first)
        path = Path(info['resources']['core'])
        core = yaml.safe_load(path.read_text())
        core['control']['runtime']['write_enabled'] = True
        path.write_text(yaml.safe_dump(core))
        fingerprint = inspector.inspect(first)['fingerprint']
        native = Mock()
        names = chains[0]['joint_names']
        snapshot = {'write_enabled': True, 'hardware_connected': True, 'robot_state': 'INACTIVE',
                    'valid': True, 'joint_names': names, 'feedback_age_ms': 4,
                    'joint': {key: [0] * len(names) for key in ('pos', 'vel', 'tor')},
                    'actuator': {'online': [1] * len(names), 'enabled': [0] * len(names),
                                 'feedback_age_ms': [4] * len(names)}}
        native.request.return_value = {**snapshot, 'write_enabled': False}
        with self.assertRaisesRegex(ValueError, 'keep the robot inactive'):
            library.record_commissioning_feedback(first, {}, native, fingerprint)
        native.request.return_value = {**snapshot, 'actuator': {**snapshot['actuator'],
                                                                 'feedback_age_ms': [None] + [4] * (len(names) - 1)}}
        with self.assertRaisesRegex(ValueError, 'l_j1'):
            library.record_commissioning_feedback(first, {}, native, fingerprint)
        self.assertFalse(library._readiness(first)['connection_readiness']['feedback_verified'])
        native.request.return_value = snapshot
        verified = library.record_commissioning_feedback(first, {'model_check__chain': True}, native, fingerprint)
        native.request.assert_called_with('observe', {}, timeout=8)
        self.assertTrue(verified['connection_readiness']['feedback_verified'])
        self.assertEqual(verified['connection_readiness']['feedback_receipt']['joint_names'], names)
        self.assertFalse(verified['inspection_result']['completed'])
        self.assertFalse(library._readiness(second)['connection_readiness']['feedback_verified'])

        # Swapping or removing the serial override must not erase saved progress.
        changed_port = {**first, 'serial_port': '/dev/unconfigured-arm', 'baudrate': '115200'}
        disconnected = library._readiness(changed_port)
        self.assertTrue(disconnected['connection_readiness']['feedback_verified'])
        self.assertFalse(disconnected['connection_readiness']['hardware_connectable'])
        self.assertFalse(disconnected['control_available'])

        # Simulate an older scoped receipt whose original port is no longer known.
        readiness_file, metadata = library._readiness_meta(info)
        old_receipt = dict(metadata['measurements']['bringup'], scope='f' * 64)
        del old_receipt['scope_source']
        metadata['measurements']['bringup'] = old_receipt
        readiness_file.write_text(yaml.safe_dump(metadata))
        self.assertTrue(library._readiness(first)['connection_readiness']['feedback_verified'])
        migrated = yaml.safe_load(readiness_file.read_text())['measurements']['bringup']
        self.assertEqual(migrated['scope_source'], 'saved_profile')

        accepted = library.force_complete_commissioning(first, 'gravity_verification', 'MIT')
        self.assertEqual(accepted['commissioning_operator_permissions'], {'gravity_model_validated': True})
        self.assertTrue(accepted['requires_reconnect'])
        self.assertTrue(accepted['inspection_result']['completed'])
        permission = accepted['gravity_operator_permission']
        scope = permission['scope']
        self.assertTrue(permission['enabled'])
        disabled = library.set_gravity_operator_permission(changed_port, False, scope)
        self.assertTrue(disabled['requires_reconnect'])
        self.assertEqual(library._readiness(first)['gravity_operator_permission'], {'enabled': False, 'scope': scope})
        self.assertNotIn('gravity_model_validated', disabled['commissioning_operator_permissions'])
        gravity_step = next(step for step in disabled['commissioning']['paths']['MIT']['steps']
                            if step['id'] == 'gravity_verification')
        self.assertTrue(gravity_step['forced'])
        self.assertTrue(gravity_step['completed'])
        self.assertNotEqual(gravity_step['source']['measurement']['status'], 'verified')
        self.assertFalse(library.set_gravity_operator_permission(first, False, scope)['requires_reconnect'])
        self.assertIsNone(library._readiness(second)['gravity_operator_permission'])
        with self.assertRaisesRegex(ValueError, 'permission changed'):
            library.set_gravity_operator_permission(second, True, scope)
        with self.assertRaisesRegex(ValueError, 'permission changed'):
            library.set_gravity_operator_permission(first, True, 'outdated scope')
        with self.assertRaisesRegex(ValueError, 'Choose whether'):
            library.set_gravity_operator_permission(first, 'true', scope)
        enabled = library.set_gravity_operator_permission(first, True, scope)
        self.assertTrue(enabled['requires_reconnect'])
        self.assertEqual(library._readiness(first)['gravity_operator_permission'], permission)
        self.assertTrue(enabled['commissioning_operator_permissions']['gravity_model_validated'])
        accepted = library.force_complete_commissioning(changed_port, 'mit_tracking_validation', 'MIT')
        self.assertFalse(accepted['requires_reconnect'])
        self.assertTrue(accepted['inspection_result']['completed'])
        other_path = library.force_complete_commissioning(first, 'observation_validation', 'CSP')
        self.assertTrue(other_path['inspection_result']['completed'])
        self.assertEqual(other_path['commissioning']['selected_path'], 'MIT')
        with self.assertRaisesRegex(ValueError, 'does not belong'):
            library.force_complete_commissioning(first, 'observation_validation', 'MIT')
        metadata = yaml.safe_load(readiness_file.read_text())
        self.assertEqual(set(metadata['commissioning_overrides']),
                         {'gravity_verification', 'MIT:mit_tracking_validation', 'CSP:observation_validation'})
        self.assertEqual(metadata['commissioning_overrides']['gravity_verification']['kind'], 'operator_override')
        self.assertFalse(library._readiness(second)['commissioning_operator_permissions'])
        self.assertTrue(library._readiness(changed_port)['commissioning_operator_permissions']['gravity_model_validated'])
        self.assertEqual(yaml.safe_load(path.read_text()), core)

        core['safety_policy']['state_timeout_s'] *= 2
        path.write_text(yaml.safe_dump(core))
        self.assertFalse(library._readiness(first)['commissioning_operator_permissions'])
        self.assertIsNone(library._readiness(first)['gravity_operator_permission'])
        with self.assertRaisesRegex(ValueError, 'permission changed'):
            library.set_gravity_operator_permission(first, True, scope)
        self.assertFalse(library._readiness(first)['connection_readiness']['feedback_verified'])
        metadata['measurements']['bringup'] = old_receipt
        readiness_file.write_text(yaml.safe_dump(metadata))
        self.assertFalse(library._readiness(first)['connection_readiness']['feedback_verified'])

        single = library.create_profile({**options, **chains[0], 'profile': 'legacy'})
        self.assertEqual(single['profile'], 'legacy')
        self.assertTrue(inspector.inspect(single['config'])['resources']['core'].endswith('/config/serialarm/core.yaml'))

        # An explicit conversion leaves the source entries available to
        # already-saved devices even when the merged entry replaces library rows.
        split = {f'legacy-{key}': {**{field: chain[field] for field in ('core', 'hardware')},
                 'description': entries['shared-device']['description']}
                 for key, chain in entries['shared-device']['chains'].items()}
        manifest.write_text(yaml.safe_dump({'profiles': split}, sort_keys=False))
        for key in split: library.register(str(manifest), key, result['resource_paths'])
        merged = library.merge_chains({'profile_file': str(manifest), 'profile': 'merged',
            'resource_paths': result['resource_paths'], 'chains': [
                {'profile': f'legacy-{chain["id"]}', 'id': chain['id'], 'name': chain['name']}
                for chain in chains
            ]})
        self.assertEqual(set(yaml.safe_load(manifest.read_text())['profiles']), {*split, 'merged'})
        self.assertNotIn('legacy-left', library._library_data()['profiles'])
        self.assertEqual(inspector.inspect(merged['config'])['model_identity']['joint_names'], chains[0]['joint_names'])

    def test_calibration_preview_reads_selected_task_checkpoint_and_completed_file(self):
        from persistence import CalibrationTrajectoryPreview, load_model_calibration_summary
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            metadata = {'task_id':'saved-task', 'joint_names':['a','b'], 'urdf_fingerprint':'source-model'}
            (folder/'metadata.json').write_text(json.dumps(metadata))
            header = 'sample_dt,0.02\nindex,a,b\n'
            def write(filename, offset):
                (folder/filename).write_text(header + ''.join(f'{i},{offset+i},-{i}\n' for i in range(21)))
            write('trajectory.checkpoint.csv', 0)
            summary = load_model_calibration_summary(folder)['trajectory']
            self.assertEqual(summary['source'], 'trajectory.checkpoint.csv')
            preview = CalibrationTrajectoryPreview()
            frame = preview.sample(folder, 'saved-task', .5)
            self.assertEqual((frame['sample_index'], frame['positions'], frame['time_s']), (10, [10,-10], .2))
            self.assertEqual(frame['duration_s'], summary['duration_s'])
            self.assertEqual(frame['joint_names'], ['a','b'])
            write('trajectory.csv', 100)
            self.assertEqual(preview.sample(folder, 'saved-task', 1)['positions'], [120,-20])
            with self.assertRaises(ValueError):
                preview.sample(folder, 'different-task', 1)
            (folder/'trajectory.csv').write_text(header+'1,0,0\n')
            with self.assertRaises(ValueError):
                preview.sample(folder, 'saved-task', 0)

    def test_read_only_preview_reloads_changed_model_scope_and_record(self):
        inspector = Inspector(ROOT)
        library = TrajectoryLibrary(ROOT)
        config = self.config['split']
        info = inspector.inspect_preview(config)
        scope = library.preview_scope(info)
        self.assertIs(inspector.inspect_preview(config), info)
        self.assertIs(library.preview_scope(info), scope)
        self.assertIsNot(inspector.inspect(config), info)

        urdf = Path(info['model_identity']['urdf_path'])
        urdf.write_text(urdf.read_text().replace('0.5 0 0', '0.4 0 0'))
        changed = inspector.inspect_preview(config)
        self.assertNotEqual(scope['urdf_sha256'], library.preview_scope(changed)['urdf_sha256'])
        core = Path(info['resources']['core'])
        data = yaml.safe_load(core.read_text())
        data['model']['tool_frame'] = 'link6'
        core.write_text(yaml.safe_dump(data))
        scope = library.preview_scope(inspector.inspect_preview(config))
        self.assertEqual(scope['tool_frame'], 'link6')
        self.assertEqual(inspector.inspect_preview(self.config['right'])['profile'], 'right')

        folder = library.folder(scope) / 'record'
        folder.mkdir(parents=True)
        record_id = '1' * 32
        (folder / 'metadata.json').write_text(json.dumps({'id': record_id, 'scope': library._identity(scope)}))
        csv = folder / 'trajectory.csv'
        samples = 'sample_dt,0.02\n' + ','.join(scope['joints']) + '\n' + ('0,0,0,0,0,0,0\n' * 20)
        csv.write_text(samples)
        frame = library.preview(scope, record_id, 0.5)
        self.assertEqual(frame['positions'][0], 0)
        self.assertNotIn('series', frame)
        sampled = library.preview(scope, record_id, 0.5, sample_limit=4)
        self.assertEqual(sampled['samples'], 20)
        self.assertEqual([row['index'] for row in sampled['series']], [0, 6, 12, 19])
        self.assertEqual(sampled['series'][-1]['time'], sampled['duration_s'])
        self.assertEqual(sampled['sample_index'], frame['sample_index'])
        self.assertEqual(len(library.preview(scope, record_id, sample_limit=512)['series']), 20)
        for invalid in (False, 1, 513, 3.5, '5'):
            with self.assertRaises(ValueError):
                library.preview(scope, record_id, sample_limit=invalid)
        replacement = folder / 'new.csv'
        replacement.write_text(samples.replace('0,0,0,0,0,0,0', '1,0,0,0,0,0,0'))
        os.utime(replacement, ns=(csv.stat().st_atime_ns, csv.stat().st_mtime_ns))
        replacement.replace(csv)
        self.assertEqual(library.preview(scope, record_id, 0.5)['positions'][0], 1)
        moved = folder.rename(folder.parent / 'renamed')
        self.assertEqual(library.preview(scope, record_id, 1)['positions'][0], 1)
        (moved / 'metadata.json').unlink()
        with self.assertRaisesRegex(ValueError, '轨迹不存在'):
            library.preview(scope, record_id, 1)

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
