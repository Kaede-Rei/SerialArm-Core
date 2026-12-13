"""Model instances and matched pose queries for the workbench model reference."""
import json
import math
from pathlib import Path
import re
import select
import subprocess
import xml.etree.ElementTree as ET

import yaml

from profiles import config_values, read_yaml


def workspace_id(value):
    if not isinstance(value, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,80}', value):
        raise ValueError('Invalid workspace instance or control group ID')
    return value


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('Workspace pose must contain finite values')
    return float(value)


def mount_pose(value):
    if not isinstance(value, dict):
        raise ValueError('Invalid mounting pose')
    result = {}
    for field in ('xyz', 'rpy'):
        values = value.get(field)
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError('Mounting pose requires XYZ and RPY')
        result[field] = [number(axis) for axis in values]
    return result


def group_coverage(joints, controlled):
    children, mimics = {}, {}
    for joint in joints.values():
        children.setdefault(joint['parent'], []).append(joint)
        if joint.get('mimic'):
            mimics.setdefault(joint['mimic']['joint'], []).append(joint)

    affected, links = set(), set()
    pending = [joints[name] for name in controlled]
    while pending:
        joint = pending.pop()
        name, link = joint['name'], joint['child']
        if name in affected:
            continue
        affected.add(name)
        links.add(link)
        pending.extend(children.get(link, ()))
        pending.extend(mimics.get(name, ()))
    return affected, links


class SceneRuntime:
    def __init__(self, inspector):
        self.inspector = inspector
        self.process = None
        self.revision = 0
        self.models = {}
        self.groups = {}
        self.native_config = None

    @staticmethod
    def _close(process):
        if process is None:
            return
        try:
            process.stdin.close()
        except BrokenPipeError:
            pass
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        process.stdout.close()

    def close(self):
        process, self.process = self.process, None
        self._close(process)

    @staticmethod
    def _request(process, request, timeout):
        try:
            process.stdin.write(json.dumps(request, allow_nan=False, ensure_ascii=False) + '\n')
            process.stdin.flush()
            if not select.select([process.stdout], [], [], timeout)[0]:
                raise TimeoutError('Workspace model probe timed out')
            reply = process.stdout.readline()
        except TimeoutError:
            raise
        except OSError as error:
            raise ValueError('Workspace model probe has exited') from error
        if not reply:
            raise ValueError('Workspace model probe has exited')
        result = json.loads(reply)
        if not result.get('ok'):
            raise ValueError(result.get('error') or 'Workspace model query failed')
        return result

    def _start(self, config):
        tool = self.inspector._native_tool('serial_arm_scene_probe', 'SERIAL_ARM_SCENE_PROBE')
        if not tool:
            raise ValueError('缺少模型碰撞探针，请安装启用了 Pinocchio 碰撞支持的 Core / Install Core with Pinocchio collision support')
        process = subprocess.Popen(
            [tool], stdin=subprocess.PIPE, stdout=subprocess.PIPE, encoding='utf-8', bufsize=1)
        try:
            self._request(process, {'configure': config}, 15)
        except Exception:
            self._close(process)
            raise
        return process

    @staticmethod
    def _read_collision_pairs(path, model):
        root = ET.parse(path).getroot()
        if root.tag != 'robot' or root.get('name') != model['robot_name']:
            raise ValueError('robot name does not match the URDF')
        links = {link['name'] for link in model['links']}
        pairs = [[node.get('link1'), node.get('link2')] for node in root.findall('disable_collisions')]
        if any(first not in links or second not in links or first == second for first, second in pairs):
            raise ValueError('collision exclusion names an invalid URDF link pair')
        return pairs

    def _setup_srdf(self, setup, description, roots, urdf):
        """Match the Setup Assistant's source URDF, including a transparent xacro include."""
        metadata = read_yaml(setup)['moveit_setup_assistant_config']
        source = metadata['urdf']
        if source['package'] == description:
            folder = self.inspector.share(description, roots)
        elif source['package'] == ET.parse(setup.parent / 'package.xml').findtext('name'):
            folder = setup.parent
        else:
            return None
        path = (folder / source['relative_path']).resolve()
        if path != urdf:
            if path.suffix != '.xacro':
                return None
            wrapper = ET.parse(path).getroot()
            if (wrapper.tag != 'robot' or len(wrapper) != 1
                    or wrapper[0].tag != '{http://www.ros.org/wiki/xacro}include'
                    or set(wrapper[0].attrib) != {'filename'}):
                return None
            filename = wrapper[0].attrib['filename']
            package_ref = re.fullmatch(r'\$\(find ([\w-]+)\)/(.+)', filename)
            if package_ref:
                if package_ref[1] != description:
                    return None
                path = self.inspector.share(description, roots) / package_ref[2]
            else:
                path = path.parent / filename
            if path.resolve() != urdf:
                return None
        return (setup.parent / metadata['srdf']['relative_path']).resolve()

    def _standalone_srdf(self, info, roots, urdf):
        # Look for a unique MoveIt configuration alongside the standalone Profile
        # or in its installed resource roots. A shared robot name is insufficient.
        description = (info['profile_entry'].get('description') or {}).get('package')
        setups = set()
        for value in roots:
            folder = Path(value)
            for pattern in ('.setup_assistant', '*/.setup_assistant', 'share/*/.setup_assistant'):
                setups.update(path.resolve() for path in folder.glob(pattern))
        matches = set()
        for setup in setups:
            try:
                path = self._setup_srdf(setup, description, roots, urdf)
            except (OSError, ValueError, KeyError, TypeError, ET.ParseError, yaml.YAMLError):
                continue
            if path:
                matches.add(path)
        return matches.pop() if len(matches) == 1 else None

    def _approved_pairs(self, info, roots, model):
        urdf = Path(info['model_identity']['urdf_path']).resolve()
        description = info['profile_entry'].get('description') or {}
        sidecar = urdf.with_suffix('.srdf')
        package = info.get('moveit_package')
        if 'srdf' in description:
            # A declared SRDF belongs to the described URDF only. Do not
            # silently fall back to another model's exclusions or an empty set.
            relative = description['srdf']
            if not isinstance(relative, str) or not relative or Path(relative).is_absolute() or '..' in Path(relative).parts:
                raise ValueError('Invalid collision SRDF package path')
            source = info['resources'].get('description')
            if not source or Path(source).resolve() != urdf:
                raise ValueError('Collision SRDF requires matching Description and Core URDF paths')
            path = self.inspector.share(description['package'], roots) / relative
        else:
            path = sidecar if sidecar.is_file() else None
        if path is None and not package:
            path = self._standalone_srdf(info, roots, urdf)
            if path is None:
                return []
        if path is not None:
            try:
                return self._read_collision_pairs(path, model)
            except (OSError, ET.ParseError, ValueError) as error:
                raise ValueError(f'模型碰撞配置无效 / Invalid collision SRDF {path}: {error}') from error
        try:
            config = self.inspector.share(package, roots) / 'config'
        except ValueError:
            return []
        matches = []
        for path in config.glob('*.srdf'):
            try:
                matches.append(self._read_collision_pairs(path, model))
            except (OSError, ET.ParseError, ValueError):
                continue
        return matches[0] if len(matches) == 1 else []

    def configure(self, params):
        models, groups, inspections = {}, {}, {}
        mesh_files, native_models, claimed, coverage = set(), [], set(), {}

        def inspect(raw):
            config = config_values(raw)
            key = tuple(config.items())
            if key not in inspections:
                inspections[key] = self.inspector.inspect(config)
            return config, inspections[key]

        for instance in params.get('models', []):
            instance_id = workspace_id(instance.get('id'))
            if instance_id in models:
                raise ValueError('Duplicate workspace model ID')
            config, info = inspect(instance.get('config'))
            identity = info['model_identity']
            if not identity['urdf_sha256']:
                raise ValueError('Profile has no readable URDF: ' + info['profile'])
            roots = self.inspector.roots(config, info['profile_file'])
            model = self.inspector._parse_urdf(identity['urdf_path'], roots)
            models[instance_id] = {'id': instance_id, 'identity': identity, 'model': model}
            mesh_files.update(model['mesh_files'])
            native_models.append({'id': instance_id, 'urdf': identity['urdf_path'],
                'excluded_pairs': self._approved_pairs(info, roots, model),
                'links': [{'name': link['name'], 'physical': bool(link['visuals'] or link['inertial']),
                           'shapes': link['collisions']} for link in model['links']]})

        for item in params.get('groups', []):
            group_id = workspace_id(item.get('id'))
            instance_id = workspace_id(item.get('model'))
            if group_id in groups or instance_id not in models:
                raise ValueError('Invalid workspace control group')
            config, info = inspect(item.get('config'))
            identity = info['model_identity']
            if identity['urdf_sha256'] != models[instance_id]['identity']['urdf_sha256']:
                raise ValueError('请选择引用同一份 URDF 的模型实例 / Select a model instance that uses the same URDF')
            names = identity['joint_names']
            joints = {joint['name']: joint for joint in models[instance_id]['model']['joints']}
            if not names or any(name not in joints or joints[name]['type'] not in
                              ('revolute', 'continuous', 'prismatic') or joints[name].get('mimic') for name in names):
                raise ValueError('Profile control group requires independently movable joints')
            ownership = {(instance_id, name) for name in names}
            if len(ownership) != len(names) or claimed.intersection(ownership):
                raise ValueError('此模型实例中已有控制组负责这些关节 / A joint already belongs to a control group')
            claimed.update(ownership)
            coverage[group_id], links = group_coverage(joints, names)
            groups[group_id] = {'id': group_id, 'model': instance_id, 'config': config,
                'fingerprint': info['fingerprint'], 'write_enabled': info['write_enabled'],
                'available': info['available']['workbench'], 'devices': info['devices'],
                'profile': info['profile'], 'joints': [joints[name] for name in names],
                'tcp': identity['tool_frame'], 'affected_links': sorted(links)}

        # The current independent scalar-chain runtimes lock unselected joints
        # at neutral. A second group must not move a joint this chain assumes fixed.
        for group in groups.values():
            if group['write_enabled'] is False:
                continue
            names = {joint['name'] for joint in group['joints']}
            for other in groups.values():
                if other is group or other['model'] != group['model']:
                    continue
                other_names = {joint['name'] for joint in other['joints']}
                if names.intersection(coverage[other['id']]) or other_names.intersection(coverage[group['id']]):
                    group['available'] = False
                    group['connection_error'] = '共用活动轴时，请使用整机控制配置 / Use a whole-robot controller for shared moving joints'
                    break

        for group_id, binding in params.get('running', {}).items():
            group = groups.get(group_id)
            if not group or group['model'] != binding['model'] or group['fingerprint'] != binding['fingerprint']:
                raise ValueError('请先断开正在运行的控制组，再修改其模型或 Profile / Disconnect the running group before changing its configuration')

        native_config = {'models': native_models} if models else None
        new_process = self._start(native_config) if native_config else None
        self.close()
        self.process = new_process
        self.native_config, self.models, self.groups = native_config, models, groups
        self.revision += 1
        return {'revision': self.revision, 'models': list(models.values()),
                'groups': list(groups.values()), 'mesh_files': sorted(mesh_files)}

    def _snapshot(self, params, use_target):
        raw_models = params.get('models', {})
        raw_groups = params.get('groups', {})
        target = params.get('target') if use_target else None
        snapshots = {}
        for index, (instance_id, entry) in enumerate(self.models.items()):
            instance = raw_models.get(instance_id, {})
            mount = instance.get('mount')
            groups = {key: group for key, group in self.groups.items() if group['model'] == instance_id}
            live = any(raw_groups.get(key, {}).get('live') is True for key in groups)
            joints = {joint['name']: joint for joint in entry['model']['joints']}
            positions = {}
            for key, group in groups.items():
                sample = raw_groups.get(key, {})
                source = target if target and target.get('group') == key else sample
                values = source.get('positions')
                stamp = source.get('stamp')
                known = source.get('known') is True
                if not isinstance(values, list) or len(values) != len(group['joints']):
                    values, known = [0] * len(group['joints']), False
                if source.get('live') is True and stamp is None:
                    known = False
                for joint, value in zip(group['joints'], values):
                    axis = {'value': number(value), 'known': known}
                    if stamp is not None:
                        axis['stamp'] = number(stamp)
                    positions[joint['name']] = axis

            def resolve(name, visiting):
                if name in positions:
                    return positions[name]
                joint = joints.get(name, {})
                mimic = joint.get('mimic')
                if mimic and name not in visiting:
                    parent = resolve(mimic['joint'], visiting | {name})
                    axis = {**parent, 'value': parent['value'] * mimic['multiplier'] + mimic['offset']}
                    positions[name] = axis
                    return axis
                return {'value': 0.0, 'known': not live and bool(joint) and not mimic}

            for name, joint in joints.items():
                if joint['type'] in ('revolute', 'continuous', 'prismatic') and name not in positions:
                    positions[name] = resolve(name, set())
            snapshots[instance_id] = {'mounted': mount is not None, 'positions': positions,
                'mount': mount_pose(mount) if mount is not None else
                         {'xyz': [0.6 * index, 0, 0], 'rpy': [0, 0, 0]}}
        return {'models': snapshots}

    def _sample_pose(self, params, use_target):
        snapshot = self._snapshot(params, use_target)
        result = self._request(self.process, snapshot, 3)
        # A six-axis Seeed session reports no finger opening. Keep the live
        # verdict intact and run a separate check of the displayed neutral mesh.
        if (not result['unavailable'] or result['missing'] or not result['checked']
                or len(self.models) != 1 or len(self.groups) != 1):
            return result
        instance, entry = next(iter(self.models.items()))
        positions = snapshot['models'][instance]['positions']
        fingers = {'finger_left', 'finger_right'}
        if {name for name, axis in positions.items() if not axis['known']} != fingers:
            return result
        if any(joint['name'] in fingers for joint in next(iter(self.groups.values()))['joints']):
            return result
        joints = {joint['name']: joint for joint in entry['model']['joints']}
        if ((joints['finger_right'].get('mimic') or {}).get('joint') != 'finger_left'
                or joints['finger_left'].get('mimic')
                or any(joints[name]['type'] != 'prismatic' or positions[name]['value'] != 0
                       for name in fingers)):
            return result
        # Only attach a supplemental result if it covers every skipped pair
        # without changing any controlled joint or its feedback timestamp
        neutral = {**positions, **{name: {'known': True, 'value': 0.0} for name in fingers}}
        model = {**snapshot['models'][instance], 'positions': neutral}
        check = self._request(self.process, {'models': {instance: model}}, 3)
        if (not check['unavailable'] and not check['missing']
                and check['checked'] == result['checked'] + len(result['unavailable'])):
            result['neutral_gripper'] = {'checked': check['checked'] - result['checked'],
                                         'contacts': [p for p in check['contacts'] if p in result['unavailable']]}
        return result

    def sample(self, params):
        if params.get('revision') != self.revision or not self.native_config:
            raise ValueError('Workspace scene changed')
        if self.process is None:
            self.process = self._start(self.native_config)
        try:
            current = self._sample_pose(params, False)
            target = self._sample_pose(params, True) if params.get('target') else None
        except (OSError, ValueError):
            self.close()
            raise
        return {'revision': self.revision, 'current': current, 'target': target}
