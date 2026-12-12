"""Resolve Profile configuration and inspect resources without opening hardware"""
import glob
import json
import hashlib
import os
from pathlib import Path
import shutil
import math
import re
import sysconfig
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlparse
import yaml
from control_parameters import effective_hardware

MODES = ('terminal', 'hardware', 'moveit')
ROS_LAUNCH = {'hardware': 'hardware.launch.py', 'moveit': 'moveit.launch.py'}


def text(value):
    if value is None: return ''
    if not isinstance(value, str) or '\x00' in value or '\n' in value or len(value) > 8192:
        raise ValueError('invalid text parameter')
    return value.strip()


def config_values(config):
    if not isinstance(config, dict): raise ValueError('configuration must be an object')
    result = {key: text(config.get(key, '')) for key in
              ('profile', 'profile_file', 'serial_port', 'baudrate', 'bus', 'resource_paths', 'chain_id', 'device_id')}
    if result['baudrate'] and (not result['baudrate'].isdigit() or int(result['baudrate']) < 1):
        raise ValueError('baudrate must be a positive integer')
    for key in ('chain_id', 'device_id'):
        if result[key]:
            validate_config_id(result[key], key)
    if config.get('legacy_default') is True and not result['device_id']:
        result['legacy_default'] = True
    return result


def validate_config_id(value, label):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', value):
        raise ValueError(f'invalid {label}')
    return value


def profile_chains(profile):
    if 'chains' not in profile:
        return [{'id': 'main', 'name': '默认控制链'}]
    chains = profile['chains']
    if not isinstance(chains, dict) or not chains:
        raise ValueError('Profile chains must be a nonempty mapping')
    entries = []
    for key, chain in chains.items():
        validate_config_id(key, 'chain ID')
        if not isinstance(chain, dict) or not text(chain.get('name')):
            raise ValueError(f'{key} is missing a control chain name')
        if not all(isinstance(chain.get(field), dict) for field in ('core', 'hardware')):
            raise ValueError(f'{key} is missing a Core or Hardware configuration')
        entries.append({'id': key, 'name': text(chain['name'])})
    return entries


def profile_chain_entry(profile, chain_id=''):
    chains = profile_chains(profile)
    selected = next((chain for chain in chains if chain['id'] == chain_id), chains[0] if not chain_id else None)
    if selected is None:
        raise ValueError(f'控制链不存在 / Unknown control chain: {chain_id}')
    if 'chains' not in profile:
        return profile, selected, chains
    scoped = profile['chains'][selected['id']]
    entry = {key: value for key, value in profile.items() if key != 'chains'}
    entry.update({field: scoped[field] for field in ('core', 'hardware')})
    return entry, selected, chains


def device_configuration(info, repository_root, resources, entry):
    from profile_storage import profile_home

    target = profile_home(info, repository_root) / '.serialarm' / 'configuration'
    if not target.is_dir():
        core_path = Path(resources['core'])
        core = read_yaml(core_path)
        hardware_path = Path(resources.get('hardware') or '/missing')
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='.device-', dir=target.parent) as temporary:
            staged = Path(temporary) / 'configuration'
            staged.mkdir()
            for section_name in ('model', 'dynamics'):
                section = core.get(section_name) or {}
                for field in ('urdf_path', 'gravity_correction_path'):
                    if section.get(field):
                        section[field] = os.path.relpath((core_path.parent / section[field]).resolve(), target)
                if 'gravity_model_validated' in section:
                    section['gravity_model_validated'] = False
            admittance = (core.get('capability') or {}).get('admittance') or {}
            for key in ('observation_validated', 'response_validated'):
                if key in (admittance.get('validation') or {}):
                    admittance['validation'][key] = False
            (staged / 'core.yaml').write_text(yaml.safe_dump(core, allow_unicode=True, sort_keys=False))
            if hardware_path.is_file():
                shutil.copyfile(hardware_path, staged / 'hardware.yaml')
            (staged / 'profile-entry.yaml').write_text(yaml.safe_dump(entry, allow_unicode=True, sort_keys=False))
            try:
                staged.rename(target)
            except OSError:
                if not target.is_dir():
                    raise
    config_entry = target / 'profile-entry.yaml'
    device_entry = read_yaml(config_entry)
    # References and shared model data still follow the Profile. Only the
    # driver selection and writable Core/Hardware are local to the device.
    profile_entry = {**entry, 'hardware': {**entry.get('hardware', {}),
        'plugin': (device_entry.get('hardware') or {}).get('plugin', '')}}
    return target, config_entry, profile_entry


def serial_devices():
    """Enumerate serial nodes and their stable aliases without opening a port."""
    patterns = ('/dev/ttyACM*', '/dev/ttyUSB*', '/dev/ttyS*', '/dev/ttyAMA*',
                '/dev/ttyTHS*', '/dev/rfcomm*', '/dev/serial/by-id/*', '/dev/serial/by-path/*')
    devices = {name for pattern in patterns for name in glob.glob(pattern)}
    targets = {os.path.realpath(name) for name in devices}
    for name in glob.glob('/dev/*'):
        if os.path.islink(name) and os.path.realpath(name) in targets:
            devices.add(name)
    return sorted(devices)


def read_yaml(path):
    path = Path(path).expanduser().resolve()
    if path.stat().st_size > 2 * 1024 * 1024: raise ValueError('YAML exceeds 2 MiB')
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict): raise ValueError(f'YAML must contain a mapping: {path}')
    return data


def file_versions(paths):
    versions = []
    for path in paths:
        try:
            stat = path.stat()
            versions.append((stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns))
        except FileNotFoundError:
            versions.append(None)
    return tuple(versions)


def command_for(mode, config):
    if mode not in MODES: raise ValueError('unknown run mode')
    c = config_values(config)
    if not c['profile']: raise ValueError('select a robot profile')
    env = {}
    if c['resource_paths']:
        env['SERIAL_ARM_RESOURCE_PATH'] = c['resource_paths'] + (os.pathsep + os.environ['SERIAL_ARM_RESOURCE_PATH'] if os.environ.get('SERIAL_ARM_RESOURCE_PATH') else '')
    if mode == 'terminal':
        args = ['serial_arm_terminal', '--robot-profile', c['profile']]
        for key, flag in [('profile_file', '--profile-file'), ('chain_id', '--chain'), ('serial_port', '--serial-port'),
                          ('baudrate', '--baudrate'), ('bus', '--bus')]:
            if c[key]: args += [flag, c[key]]
    else:
        args = ['ros2', 'launch', 'serial_arm_ros2_control', ROS_LAUNCH[mode], 'robot_profile:=' + c['profile']]
        keys = ['profile_file', 'resource_paths', 'chain_id', 'serial_port', 'baudrate', 'bus']
        args += [key + ':=' + c[key] for key in keys if c[key]]
    return args, env


class Inspector:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self._model_checks = {}
        self._preview_inspection = None
        self._preview_lock = threading.Lock()

    def inspect_preview(self, config, *, refresh=False):
        """Reuse only read-only preview inputs. Device operations always inspect afresh."""
        config = config_values(config)
        with self._preview_lock:
            cached = self._preview_inspection
            if not refresh and cached:
                previous, paths, versions, info = cached
                if previous == config and file_versions(paths) == versions:
                    return info
            started = time.time_ns()
            paths = set()
            info = self.inspect(config, preview_files=paths)
            paths = tuple(paths)
            versions = file_versions(paths)
            # Retry on the next frame if an editor replaced a file during inspection.
            if all(version is None or version[-1] < started for version in versions):
                self._preview_inspection = (config, paths, versions, info)
            else:
                self._preview_inspection = None
            return info

    def hardware_driver(self, plugin):
        """Locate a driver without loading its code or opening a device"""
        plugin = text(plugin)
        manifest = self.manifest()
        roots = [manifest.get('native_prefix'), manifest.get('install_prefix'),
                 str(self.root / '.install/standalone'), str(self.root / 'install/standalone')]
        folders = [Path(value) / child for value in roots if value for child in ('lib', 'lib64')]
        folders += [Path(value) for value in os.environ.get('LD_LIBRARY_PATH', '').split(os.pathsep) if value]
        folders += [Path('/usr/local/lib'), Path('/usr/lib'), Path('/lib')]
        multiarch = sysconfig.get_config_var('MULTIARCH')
        if multiarch: folders += [Path('/usr/lib') / multiarch, Path('/lib') / multiarch]
        candidates = [Path(plugin).expanduser()] if '/' in plugin else [folder / name for folder in folders
            for name in (plugin, 'lib' + plugin + '.so')]
        path = next((item.resolve() for item in candidates if item.is_file()), None) if plugin else None
        return {'plugin': plugin, 'installed': path is not None, 'path': str(path or ''),
                'inspection': 'file', 'message': ('已找到驱动文件，连接时检查硬件配置 / Driver file found; configuration is checked on connection'
                    if path else '未找到驱动文件，请安装对应驱动或填写共享库路径 / Driver file not found; install it or select the shared library')}

    @staticmethod
    def validate_urdf(path, controlled=None):
        """Validate the single-tree scalar-joint model accepted by the Core"""
        def fail(detail):
            raise ValueError('model.urdf_path ' + detail)
        try:
            root = ET.parse(path).getroot()
        except (ET.ParseError, OSError) as error:
            fail('URDF 无法读取 / Cannot read URDF: ' + str(error))
        if root.tag != 'robot': fail('URDF 根节点必须是 robot / The root must be robot')
        links = [item.get('name') for item in root.findall('link')]
        joints = root.findall('joint'); names = [item.get('name') for item in joints]
        if not links or not all(links) or len(set(links)) != len(links):
            fail('Link 名称缺失或重复 / Missing or duplicate link names')
        if not all(names) or len(set(names)) != len(names):
            fail('Joint 名称缺失或重复 / Missing or duplicate joint names')
        parents = {}; by_parent = {}
        for joint in joints:
            name, kind = joint.get('name'), joint.get('type')
            parent, child = joint.find('parent'), joint.find('child')
            parent = parent.get('link') if parent is not None else None
            child = child.get('link') if child is not None else None
            if parent not in links or child not in links or child in parents or child == parent:
                fail(f'{name} 的父子 Link 无效 / Invalid parent or child link')
            parents[child] = parent; by_parent.setdefault(parent, []).append(child)
            if kind not in ('fixed', 'revolute', 'continuous', 'prismatic', 'floating', 'planar'):
                fail(f'{name} 的关节类型无效 / Invalid joint type')
            if controlled and name in controlled and kind not in ('revolute', 'continuous', 'prismatic'):
                fail(f'{name} 不是受支持的单轴关节 / Controlled joints must have one axis')
            if kind in ('revolute', 'continuous', 'prismatic'):
                limit = joint.find('limit')
                required = ('effort', 'velocity') + (() if kind == 'continuous' else ('lower', 'upper'))
                values = {}
                for key in required:
                    try: value = float(limit.get(key)) if limit is not None else float('nan')
                    except (ValueError, TypeError): value = float('nan')
                    if not math.isfinite(value) or (key in ('effort', 'velocity') and value <= 0):
                        fail(f'{name} 的 limit.{key} 缺失或无效 / Missing or invalid limit.{key}')
                    values[key] = value
                if kind != 'continuous' and values['lower'] >= values['upper']:
                    fail(f'{name} 的位置下限必须小于上限 / Lower position limit must be below upper limit')
        roots = set(links) - set(parents)
        if len(roots) != 1: fail('模型必须是一棵连通树 / Model must have one connected root')
        seen = set(); queue = list(roots)
        while queue:
            node = queue.pop()
            if node in seen: fail('模型包含环路 / Model contains a cycle')
            seen.add(node); queue.extend(by_parent.get(node, []))
        if seen != set(links): fail('模型存在未连接的 Link 或环路 / Disconnected links or cycle')
        return root

    def validate_model_config(self, config, core_path, urdf_path):
        self.validate_urdf(urdf_path, (read_yaml(core_path).get('model') or {}).get('joint_names'))
        probe = self.model_probe()
        if not probe:
            return {'valid': False, 'error': 'model.urdf_path 缺少模型检查组件，请安装 Core Model Probe / Install the Core Model Probe'}
        key = (str(Path(probe).resolve()), Path(probe).stat().st_mtime_ns,
               hashlib.sha256(Path(core_path).read_bytes()).hexdigest(),
               hashlib.sha256(Path(urdf_path).read_bytes()).hexdigest(), config.get('resource_paths', ''))
        if key in self._model_checks: return self._model_checks[key]
        env = dict(os.environ)
        if config.get('resource_paths'):
            env['SERIAL_ARM_RESOURCE_PATH'] = config['resource_paths'] + os.pathsep + env.get('SERIAL_ARM_RESOURCE_PATH', '')
        try:
            result = subprocess.run([probe, '--config', str(core_path)], capture_output=True, text=True, timeout=8, env=env)
            try: native = json.loads(result.stdout.strip())
            except json.JSONDecodeError: native = {}
            valid = result.returncode == 0 and native.get('ok') is True
            detail = result.stderr.strip() or native.get('error') or 'Model Probe 未返回有效结果 / Model Probe did not return a valid result'
            checked = {'valid': valid, 'error': '' if valid else 'model.urdf_path Core 无法装载模型 / Core cannot load model: ' + detail[-1600:]}
        except (OSError, subprocess.TimeoutExpired) as error:
            checked = {'valid': False, 'error': 'model.urdf_path 模型检查未完成 / Model check failed: ' + str(error)}
        if len(self._model_checks) >= 16: self._model_checks.clear()
        self._model_checks[key] = checked
        return checked

    def manifest(self):
        # Packaged Core runs without sourcing ROS; installed adapter metadata is
        # independent from whether the host can launch the optional ROS stack
        bundled = os.environ.get('SERIAL_ARM_BUNDLE_PREFIX')
        if bundled:
            prefix = Path(bundled).resolve()
            editable = Path(os.environ.get('SERIAL_ARM_BUNDLE_PROFILE_PREFIX', bundled)).resolve()
            runtime_file = Path(os.environ.get('SERIAL_ARM_BUNDLE_ROOT', prefix.parent)) / 'runtime.json'
            runtime = json.loads(runtime_file.read_text()) if runtime_file.is_file() else {}
            components = runtime.get('installed_components')
            if components is None:
                components = json.loads(os.environ.get('SERIAL_ARM_BUNDLE_COMPONENTS', '[]'))
            if not components:
                components = ['core', 'terminal', 'python']
                if (prefix / 'share/serial_arm_ros2_control').is_dir(): components.append('ros2')
                if (prefix / 'share/dm_arm_with_gripper').is_dir(): components.append('moveit')
            return {'status': 'verified', 'gui': True, 'rl': runtime.get('rl') is True,
                    'ros2': 'ros2' in components, 'moveit': 'moveit' in components,
                    'ros_distro': runtime.get('ros_distro') or os.environ.get('SERIAL_ARM_BUNDLE_ROS_DISTRO', 'humble'),
                    'installed_components': components,
                    'install_prefix': str(editable), 'native_prefix': str(prefix),
                    'backend_setup': str(prefix / 'setup.bash')}
        path = self.root / '.install/manifest.json'
        if not path.exists(): return {}
        value = json.loads(path.read_text())
        if not isinstance(value, dict): raise ValueError('invalid installation manifest')
        return value

    def status(self):
        m = self.manifest()
        attempt = self.root / '.install/last_attempt.json'
        return {'installed': m.get('status') == 'verified',
                'components': m.get('installed_components', []), 'gui': bool(m.get('gui')),
                'prefix': m.get('install_prefix', ''), 'ros_distro': m.get('ros_distro') if m.get('ros2') else '',
                'terminal': self.machine_terminal(), 'ros2': self.ros_executable(),
                'last_attempt': json.loads(attempt.read_text()) if attempt.exists() else {},
                'devices': serial_devices()}

    def ros_executable(self):
        distro = self.manifest().get('ros_distro') or 'humble'
        if not distro.isidentifier(): return ''
        executable = Path('/opt/ros') / distro / 'bin/ros2'
        return str(executable) if executable.is_file() else (shutil.which('ros2') or '')

    def adapter_problem(self, mode):
        if mode == 'terminal': return ''
        m = self.manifest()
        components = m.get('installed_components', [])
        if 'ros2' not in components:
            return '未安装 ROS2 适配层，请运行 ./install.sh --preset ros2 --yes；Core 与桌面控制无需 ROS2'
        if mode == 'moveit' and 'moveit' not in components:
            return '未安装 MoveIt 适配配置，请运行 ./install.sh --preset ros2 --with-moveit --yes'
        distro = m.get('ros_distro') or 'humble'
        if not isinstance(distro, str) or not distro.isidentifier():
            return 'ROS2 发行版配置无效，请重新安装所选适配层'
        host = Path('/opt/ros') / distro / 'setup.bash'
        if not host.is_file():
            return f'启动此适配层需要 ROS2 {distro}，请安装 {host} 对应的 ROS2 环境；Core 与桌面控制仍可使用'
        prefix = Path(m.get('native_prefix') or m.get('install_prefix', '/missing'))
        if not (prefix / 'local_setup.bash').is_file():
            return 'ROS2 适配层环境文件缺失，请重新安装 ROS2 适配组件'
        if mode == 'moveit' and not (host.parent / 'share/moveit_ros_move_group').is_dir():
            return f'启动规划需要 MoveIt，请安装 ros-{distro}-moveit 后重试'
        if not (host.parent / 'share/controller_manager').is_dir():
            return f'启动硬件适配需要 ros2_control，请安装 ros-{distro}-ros2-control 与 ros-{distro}-ros2-controllers'
        return ''

    def launch_environment(self, mode):
        if mode == 'terminal': return dict(os.environ)
        if mode not in ROS_LAUNCH: raise ValueError('unknown run mode')
        problem = self.adapter_problem(mode)
        if problem: raise ValueError(problem)
        m = self.manifest()
        host = Path('/opt/ros') / (m.get('ros_distro') or 'humble') / 'setup.bash'
        prefix = Path(m.get('native_prefix') or m['install_prefix'])
        result = subprocess.run(['/bin/bash', '-c', 'set -e; source "$1"; source "$2"; env -0',
                                 'serial-arm-adapter', str(host), str(prefix / 'local_setup.bash')],
                                env=os.environ, capture_output=True, timeout=20)
        if result.returncode:
            raise ValueError('ROS2 适配环境加载失败，请检查所选安装组件：' + result.stderr.decode(errors='replace')[-1200:])
        return dict(record.split('=', 1) for record in result.stdout.decode().split('\0') if '=' in record)

    def profiles(self, config):
        c = config_values(config)
        prefix = self.manifest().get('install_prefix', '')
        installed = Path(prefix) / 'share/serial_arm_robot_profiles/config/robot_profiles.yaml' if prefix else None
        path = Path(c['profile_file']).expanduser() if c['profile_file'] else (
            installed if installed and installed.is_file() else self.root / 'src/robot_supports/profiles/config/robot_profiles.yaml')
        data = read_yaml(path).get('profiles')
        if not isinstance(data, dict): raise ValueError('Profile file must contain a profiles mapping')
        if any(not isinstance(k, str) or not isinstance(v, dict) for k, v in data.items()):
            raise ValueError('Profile names must be strings and profiles must be mappings')
        return {'profile_file': str(path.resolve()),
                'profiles': [{'name': name, 'data': value} for name, value in sorted(data.items())]}

    def roots(self, config, file):
        values = config['resource_paths'].split(os.pathsep) if config['resource_paths'] else []
        m = self.manifest()
        values += [m.get('install_prefix', '')]
        values += os.environ.get('SERIAL_ARM_RESOURCE_PATH', '').split(os.pathsep)
        values += os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
        values += [str(p) for p in Path(file).parents][:3]
        values += [str(self.root / 'src')]
        return list(dict.fromkeys(str(Path(v).expanduser().resolve()) for v in values if v))

    def share(self, package, roots):
        package = text(package)
        if not package or '/' in package or package in ('.', '..'): raise ValueError('invalid resource package')
        for value in roots:
            root = Path(value)
            for candidate in (root / 'share' / package, root / package, root / 'install' / package / 'share' / package, root / 'src' / package):
                if candidate.is_dir(): return candidate
            # Match the Core resolver's source-workspace layout, with bounded
            # traversal and excluded dependency / output trees
            visited = 0
            for folder, dirs, files in os.walk(root):
                dirs[:] = [d for d in dirs if d not in ('node_modules', '.git', 'build', 'log', '.install', '__pycache__')]
                visited += 1
                if visited > 12000: break
                if 'package.xml' in files:
                    try:
                        if ET.parse(Path(folder) / 'package.xml').findtext('name') == package: return Path(folder)
                    except (OSError, ET.ParseError): pass
        raise ValueError(f'resource package not found: {package}')

    def _native_tool(self, name, override):
        manifest=self.manifest()
        prefix=os.environ.get('SERIAL_ARM_BUNDLE_PREFIX') or manifest.get('install_prefix')
        candidates=[os.environ.get(override, '')]
        if prefix:
            candidates.append(str(Path(prefix)/'bin'/name))
        candidates += [str(self.root/'.install/standalone/bin'/name),
                       str(self.root/'install/standalone/bin'/name),
                       str(self.root/'build/serial_arm_core'/name),
                       shutil.which(name) or '']
        for value in candidates:
            if value and Path(value).is_file() and os.access(value,os.X_OK):
                return str(Path(value).resolve())
        return ''

    def machine_terminal(self):
        return self._native_tool('serial_arm_terminal','SERIAL_ARM_TERMINAL')

    def model_calibrator(self):
        return self._native_tool('serial_arm_model_calibrator','SERIAL_ARM_MODEL_CALIBRATOR')

    def model_probe(self):
        return self._native_tool('serial_arm_model_probe','SERIAL_ARM_MODEL_PROBE')

    @staticmethod
    def rl_probe(manifest):
        # Never substitute a development build, an environment override or a PATH tool
        prefix = manifest.get('native_prefix') or manifest.get('install_prefix')
        if manifest.get('rl') is not True or not prefix or not Path(prefix).is_absolute():
            return None
        probe = Path(prefix) / 'bin' / 'serial_arm_rl_probe'
        return probe if probe.is_file() and os.access(probe, os.X_OK) else None

    @staticmethod
    def _rl_chain_configured(root, model):
        """Mirror RL's base-to-tool selection without launching the comparison probe"""
        names = model.get('joint_names')
        base, tool = model.get('base_frame'), model.get('tool_frame')
        if (root.tag != 'robot' or not isinstance(names, list) or not names
                or not all(isinstance(v, str) and v for v in (base, tool, *names))
                or len(set(names)) != len(names) or base == tool):
            return False
        links = {link.get('name') for link in root.findall('link')}
        if base not in links or tool not in links:
            return False
        incoming = {}
        for joint in root.findall('joint'):
            parent, child = joint.find('parent'), joint.find('child')
            if (parent is None or child is None or parent.get('link') not in links
                    or child.get('link') not in links or child.get('link') in incoming):
                return False
            incoming[child.get('link')] = (parent.get('link'), joint)
        # RL maps by name and fixes unselected axes, so neither XML order nor
        # unrelated branches of a multi-chain robot constrain the selection
        remaining, visited = set(names), set()
        while tool != base:
            if tool not in incoming or tool in visited:
                return False
            visited.add(tool)
            tool, joint = incoming[tool]
            if joint.find('mimic') is not None:
                return False
            if joint.get('type') in ('revolute', 'continuous', 'prismatic'):
                remaining.discard(joint.get('name'))
            elif joint.get('type') != 'fixed':
                return False
        return not remaining

    def compare_rl(self, config, positions=None, fingerprint=None):
        probe = self.rl_probe(self.manifest())
        if not probe:
            raise ValueError('未安装 Robotics Library 对照工具，请重新安装该组件')
        info = self.inspect(config)
        if fingerprint is not None and fingerprint != info['fingerprint']:
            raise ValueError('当前机械臂配置已改变，请重新加载模型')
        core = info['resources'].get('core')
        if not core or not Path(core).is_file():
            raise ValueError('未找到当前控制链的模型配置')
        identity = info['model_identity']
        names = identity['joint_names']
        if positions is None:
            positions = [0.0] * len(names)
        self.validate_positions(positions)
        if not names or len(positions) != len(names) or any(isinstance(v, bool) for v in positions):
            raise ValueError('关节位置与当前控制链不匹配，请重新加载模型')
        argv = [str(probe), '--config', str(Path(core).resolve()), '--positions',
                ','.join(format(float(v), '.17g') for v in positions)]
        run = subprocess.run(argv, capture_output=True, text=True, timeout=8, check=False)
        try:
            result = json.loads(run.stdout)
        except json.JSONDecodeError as error:
            raise ValueError('Robotics Library 对照工具未返回有效数据') from error
        if not isinstance(result, dict):
            raise ValueError('Robotics Library 对照结果格式错误')
        if run.returncode not in (0, 2) or result.get('ok') is not True:
            raise ValueError(result.get('error') or '无法完成 Robotics Library 离线对照')
        if result.get('positions') != positions or any(result.get(key) != identity[key]
                                                       for key in ('joint_names', 'base_frame', 'tool_frame')):
            raise ValueError('对照结果与当前模型或关节位置不匹配，请重新加载模型')
        errors = [result.get(key) for key in ('position_error_m', 'rotation_error_rad', 'jacobian_error')]
        if result.get('within_tolerance') is not (run.returncode == 0) or not all(
                type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in errors):
            raise ValueError('Robotics Library 对照结果缺少有效的误差数据')
        return result

    @staticmethod
    def _numbers(value, count, default):
        if not value: return list(default)
        parts = value.split()
        if len(parts) != count: raise ValueError(f'expected {count} numeric values, got {value!r}')
        result = [float(item) for item in parts]
        if any(not math.isfinite(item) for item in result): raise ValueError('non-finite numeric value')
        return result

    @staticmethod
    def _origin(node):
        origin = node.find('origin') if node is not None else None
        return {'xyz': Inspector._numbers(origin.get('xyz') if origin is not None else '', 3, (0, 0, 0)),
                'rpy': Inspector._numbers(origin.get('rpy') if origin is not None else '', 3, (0, 0, 0))}

    def _resolve_mesh(self, value, urdf, roots):
        value = text(value)
        if value.startswith('file://'):
            parsed = urlparse(value)
            if parsed.netloc not in ('', 'localhost'): raise ValueError('mesh file URI must be local')
            value = unquote(parsed.path)
        if value.startswith('package://'):
            tail = value[len('package://'):]
            package, sep, relative = tail.partition('/')
            if not sep: raise ValueError('invalid package mesh URI: ' + value)
            return str((self.share(package, roots) / relative).resolve())
        path = Path(value).expanduser()
        if not path.is_absolute(): path = Path(urdf).parent / path
        return str(path.resolve())

    def _geometry(self, geometry, urdf, roots, mesh_files):
        if geometry is None: raise ValueError('missing geometry')
        box = geometry.find('box')
        if box is not None: return {'type': 'box', 'size': self._numbers(box.get('size'), 3, (1, 1, 1))}
        cylinder = geometry.find('cylinder')
        if cylinder is not None:
            return {'type': 'cylinder', 'radius': float(cylinder.get('radius')), 'length': float(cylinder.get('length'))}
        sphere = geometry.find('sphere')
        if sphere is not None: return {'type': 'sphere', 'radius': float(sphere.get('radius'))}
        mesh = geometry.find('mesh')
        if mesh is not None:
            path = self._resolve_mesh(mesh.get('filename'), urdf, roots)
            if not Path(path).is_file(): raise ValueError('mesh file not found: ' + path)
            mesh_files.add(path)
            return {'type': 'mesh', 'path': path, 'source': mesh.get('filename'),
                    'scale': self._numbers(mesh.get('scale') or '', 3, (1, 1, 1))}
        raise ValueError('unsupported URDF geometry')

    @staticmethod
    def _inertia_valid(matrix, mass):
        if not math.isfinite(mass) or mass <= 0: return False, 'mass must be finite and greater than zero'
        a, b, c = matrix[0]
        _, d, e = matrix[1]
        _, _, f = matrix[2]
        det2 = a * d - b * b
        det3 = a * (d * f - e * e) - b * (b * f - e * c) + c * (b * e - d * c)
        if not all(math.isfinite(x) for row in matrix for x in row): return False, 'inertia contains non-finite values'
        if a <= 0 or det2 <= 0 or det3 <= 0: return False, 'inertia matrix is not positive definite'
        # Physical inertia requires 0.5*trace(I)*Identity-I to be positive semidefinite
        import numpy as np
        values = np.linalg.eigvalsh(np.asarray(matrix, dtype=float))
        if values[-1] > values[0] + values[1] + 1e-10:
            return False, 'inertia principal moments violate the triangle inequality'
        return True, ''

    def _parse_urdf(self, urdf, roots):
        root = ET.parse(urdf).getroot()
        if root.tag != 'robot': raise ValueError('URDF root must be robot')
        material_colors = {}
        for material in root.findall('material'):
            color = material.find('color')
            if material.get('name') and color is not None and color.get('rgba'):
                material_colors[material.get('name')] = color.get('rgba')
        links, joints, mesh_files = [], [], set()
        for link in root.findall('link'):
            item = {'name': text(link.get('name')), 'visuals': [], 'collisions': [], 'inertial': None}
            inertial = link.find('inertial')
            if inertial is not None:
                mass_node, inertia_node = inertial.find('mass'), inertial.find('inertia')
                if mass_node is None or inertia_node is None:
                    item['inertial'] = {'valid': False, 'reason': 'inertial requires mass and inertia'}
                else:
                    mass = float(mass_node.get('value'))
                    ixx, ixy, ixz = (float(inertia_node.get(k)) for k in ('ixx', 'ixy', 'ixz'))
                    iyy, iyz, izz = (float(inertia_node.get(k)) for k in ('iyy', 'iyz', 'izz'))
                    matrix = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
                    valid, reason = self._inertia_valid(matrix, mass)
                    item['inertial'] = {'origin': self._origin(inertial), 'mass': mass, 'inertia': matrix,
                                        'valid': valid, 'reason': reason}
            for kind in ('visual', 'collision'):
                target = item[kind + 's']
                for index, node in enumerate(link.findall(kind)):
                    try:
                        entry = {'name': node.get('name') or f'{kind}-{index}', 'origin': self._origin(node),
                                 'geometry': self._geometry(node.find('geometry'), urdf, roots, mesh_files)}
                        material = node.find('material')
                        color = material.find('color') if material is not None else None
                        rgba = color.get('rgba') if color is not None else None
                        if not rgba and kind == 'visual' and material is not None:
                            rgba = material_colors.get(material.get('name'))
                        if rgba:
                            entry['rgba'] = self._numbers(rgba, 4, (0.7, 0.7, 0.7, 1))
                        target.append(entry)
                    except ValueError as error:
                        target.append({'name': node.get('name') or f'{kind}-{index}', 'origin': self._origin(node),
                                       'error': str(error)})
            links.append(item)
        for joint in root.findall('joint'):
            parent, child, axis, limit, mimic = joint.find('parent'), joint.find('child'), joint.find('axis'), joint.find('limit'), joint.find('mimic')
            entry = {'name': text(joint.get('name')), 'type': text(joint.get('type')), 'origin': self._origin(joint),
                     'parent': text(parent.get('link')) if parent is not None else '',
                     'child': text(child.get('link')) if child is not None else '',
                     'axis': self._numbers(axis.get('xyz') if axis is not None else '', 3, (1, 0, 0))}
            if limit is not None:
                entry['limit'] = {key: float(limit.get(key)) for key in ('lower', 'upper', 'effort', 'velocity') if limit.get(key) is not None}
            if mimic is not None:
                entry['mimic'] = {'joint': text(mimic.get('joint')), 'multiplier': float(mimic.get('multiplier', '1')),
                                  'offset': float(mimic.get('offset', '0'))}
            joints.append(entry)
        return {'robot_name': root.get('name') or '', 'links': links, 'joints': joints, 'mesh_files': sorted(mesh_files)}

    @staticmethod
    def validate_positions(positions):
        if positions is None: return
        if not isinstance(positions, list) or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in positions):
            raise ValueError('positions must be a finite numeric array')

    def model_payload(self, config, native, info=None):
        c = config_values(config)
        info = info or self.inspect(c)
        core = info['resources'].get('core')
        if not core or not Path(core).is_file(): raise ValueError('Core model configuration is unavailable')
        if not isinstance(native, dict) or not native.get('ok'): raise ValueError((native or {}).get('error') or 'model probe failed')
        roots = self.roots(c, info['profile_file'])
        urdf = native['config']['urdf_path']
        raw = self._parse_urdf(urdf, roots)
        controlled = set(native['config']['joint_names'])
        for joint in raw['joints']:
            joint['controlled'] = joint['name'] in controlled
            if joint['controlled']:
                joint['preview_status'] = 'controlled'
            elif joint['type'] == 'fixed':
                joint['preview_status'] = 'fixed'
            elif joint.get('mimic'):
                joint['preview_status'] = 'mimic-readonly'
            else:
                joint['preview_status'] = 'noncontrolled-locked'
        description_path = info['resources'].get('description', '')
        description_mismatch = bool(description_path and Path(description_path).resolve() != Path(urdf).resolve())
        return {'profile': info['profile'], 'core_config': core, 'urdf': urdf, 'description_urdf': description_path,
                'description_mismatch': description_mismatch, 'native': native, 'model': raw,
                'mesh_files': raw['mesh_files'], 'offline': True}

    def model(self, config, positions=None):
        c = config_values(config)
        info = self.inspect(c)
        core = info['resources'].get('core')
        if not core or not Path(core).is_file(): raise ValueError('Core model configuration is unavailable')
        probe = self.model_probe()
        if not probe: raise ValueError('serial_arm_model_probe is not installed')
        self.validate_positions(positions)
        argv = [probe, '--config', core]
        if positions is not None:
            argv += ['--positions', ','.join(format(float(v), '.17g') for v in positions)]
        result = subprocess.run(argv, capture_output=True, text=True, timeout=8, check=False)
        try: native = json.loads(result.stdout.strip())
        except json.JSONDecodeError: raise ValueError('model probe returned invalid JSON')
        if result.returncode != 0 or not native.get('ok'): raise ValueError(native.get('error') or result.stderr.strip() or 'model probe failed')
        return self.model_payload(c, native, info)

    def inspect(self, config, *, preview_files=None):
        c = config_values(config)
        listing = self.profiles(c)
        if not c['profile']:
            raise ValueError('尚未选择机器人 Profile，请先在机器人配置中选择 Profile，历史任务文件夹可直接离线加载和导出，无需连接真机')
        profile = next((p['data'] for p in listing['profiles'] if p['name'] == c['profile']), None)
        if profile is None:
            raise ValueError(f'未找到机器人 Profile {c["profile"]!r}，请检查 Profile 清单 {listing["profile_file"]} 及外部 Profile 路径，无需连接真机即可加载历史任务')
        canonical = 'chains' in profile
        profile, chain, chains = profile_chain_entry(profile, c['chain_id'])
        scope = {'profile': c['profile'], 'profile_file': listing['profile_file'],
                 'chain_id': chain['id'], 'device_id': c['device_id'], 'named_chains': canonical,
                 'legacy_profile': not canonical, 'legacy_default': not canonical and c.get('legacy_default') is True}
        roots = self.roots(c, listing['profile_file'])
        resources, checks = {}, []
        specs = [('core', 'core', 'package', 'config'), ('hardware', 'hardware', 'config_package', 'config'),
                 ('description', 'description', 'package', 'xacro' if (profile.get('description') or {}).get('xacro') else 'urdf'),
                 ('ros2_control', 'description', 'package', 'ros2_control_xacro'),
                 ('controllers', 'controllers', 'package', 'config')]
        for key, section, pkgkey, filekey in specs:
            try:
                data = profile.get(section, {})
                if not isinstance(data, dict): raise ValueError(f'invalid {section} mapping')
                relative = text(data.get(filekey))
                if not relative: raise ValueError(f'missing {section}.{filekey}')
                path = self.share(data.get(pkgkey), roots) / relative
                if preview_files is not None:
                    preview_files.add(path)
                path = path.resolve()
                resources[key] = str(path)
                if not path.is_file(): raise ValueError('file not found: ' + str(path))
                checks.append({'name': key, 'ok': True, 'detail': str(path)})
            except (ValueError, OSError) as error:
                checks.append({'name': key, 'ok': False, 'detail': str(error)})
        config_entry = listing['profile_file']
        if scope['device_id'] and any(x['name'] == 'core' and x['ok'] for x in checks):
            target, config_entry, profile = device_configuration(scope, self.root, resources, profile)
            for check in checks:
                name = check['name']
                if name not in ('core', 'hardware'): continue
                path = target / (name + '.yaml')
                if name == 'hardware' and not path.is_file() and not check['ok']: continue
                resources[name] = str(path)
                check.update(ok=path.is_file(), detail=str(path))
        core = read_yaml(resources['core']) if any(x['name'] == 'core' and x['ok'] for x in checks) else {}
        write_enabled = (core.get('control', {}).get('runtime', {}) or {}).get('write_enabled')
        if not isinstance(write_enabled, bool): write_enabled = None
        try:
            hw = read_yaml(resources['hardware']) if any(x['name'] == 'hardware' and x['ok'] for x in checks) else {}
        except (ValueError, OSError, yaml.YAMLError):
            if write_enabled is not False: raise
            hw = {}
            for check in checks:
                if check['name'] == 'hardware': check.update(ok=False, detail='硬件 YAML 无法读取 / Cannot read hardware YAML')
        buses = hw.get('buses', {})
        if not isinstance(buses, dict): raise ValueError('hardware buses must be a mapping')
        overrides = {key: c[key] for key in ('serial_port', 'baudrate', 'bus') if c[key]}
        connection_problem = ''
        bus_name = c['bus'] or (hw.get('damiao') or {}).get('bus', '')
        if c['bus'] and c['bus'] not in buses:
            connection_problem = '所选总线不在硬件配置中 / The selected bus is missing from the hardware configuration'
            bus_name = (hw.get('damiao') or {}).get('bus', '')
        if not bus_name and len(buses) == 1: bus_name = next(iter(buses))
        if c['serial_port'] and not bus_name and len(buses) > 1:
            connection_problem = '请先选择要覆盖串口的总线 / Select a bus before overriding its serial port'
        if overrides and not connection_problem:
            try:
                effective_hardware(hw, overrides)
            except ValueError as error:
                connection_problem = str(error)
        selected = buses.get(bus_name, {})
        default_port = selected.get('device', '')
        devices = [text(v.get('device')) for v in buses.values() if isinstance(v, dict) and v.get('device')]
        if c['serial_port'] and not connection_problem:
            devices = [d for d in devices if d != default_port] + [c['serial_port']]
        devices = list(dict.fromkeys(d for d in devices if d.startswith('/')))
        for device in devices:
            checks.append({'name': 'device', 'ok': os.path.exists(device) and os.access(device, os.R_OK | os.W_OK), 'detail': device})
        m = self.manifest()
        native_prefix = Path(m.get('native_prefix') or m.get('install_prefix', '/missing'))
        installed = m.get('status') == 'verified' and any(native_prefix.glob('lib*/libserial_arm_core.so*'))
        okay = {x['name']: x['ok'] for x in checks if x['name'] != 'device'}
        components = m.get('installed_components', [])
        def ament_ready(package):
            try:
                from ament_index_python.packages import get_package_share_directory
                return Path(get_package_share_directory(package)).is_dir()
            except Exception:
                prefixes = [m.get('install_prefix', ''), *os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)]
                return any((Path(p) / 'share/ament_index/resource_index/packages' / package).is_file() for p in prefixes if p)
        adapter_problems = {mode: self.adapter_problem(mode) for mode in ROS_LAUNCH}
        ros_installed = (installed and 'ros2' in components and 'python' in components
                         and ament_ready('serial_arm_ros2_control'))
        terminal_installed = installed and 'terminal' in components and bool(self.machine_terminal())
        terminal_configured = not connection_problem and all(okay.get(key, False) for key in ('core', 'hardware'))
        ros_configured = not connection_problem and all(okay.get(key, False) for key in ('core', 'hardware', 'ros2_control', 'controllers'))
        ros_packages = all(ament_ready((profile.get(key) or {}).get('package', '')) for key in ('description', 'controllers'))
        moveit_package = (profile.get('moveit') or {}).get('package', '')
        try:
            moveit_configured = bool(moveit_package and (self.share(moveit_package, roots) / 'package.xml').is_file())
        except ValueError:
            moveit_configured = False
        moveit_installed = ros_installed and bool(moveit_package and ament_ready(moveit_package))
        urdf_path = (core.get('model') or {}).get('urdf_path')
        model_path = (Path(resources['core']).parent / urdf_path).resolve() if isinstance(urdf_path, str) and urdf_path else None
        rl_installed = bool(self.rl_probe(m))
        rl_configured = False
        joint_units = {}
        if model_path and model_path.is_file():
            try:
                root = ET.parse(model_path).getroot()
                rl_configured = self._rl_chain_configured(root, core['model'])
                for node in root.findall('joint'):
                    linear = node.get('type') == 'prismatic'
                    joint_units[node.get('name')] = {'position': 'm' if linear else 'rad',
                        'velocity': 'm/s' if linear else 'rad/s', 'effort': 'N' if linear else 'Nm'}
            except ET.ParseError:
                pass
        available = {
            'terminal': terminal_installed and terminal_configured,
            'model': okay.get('core', False) and bool(self.model_probe()),
            'rl': rl_installed and rl_configured,
            'workbench': okay.get('core', False) and bool(self.machine_terminal())
                         and (write_enabled is False or okay.get('hardware', False) and not connection_problem),
            'hardware': ros_installed and ros_configured and ros_packages and not adapter_problems['hardware'],
        }
        available['moveit'] = available['hardware'] and moveit_configured and moveit_installed and not adapter_problems['moveit']
        adapter_status = {
            'rl': {'installed': rl_installed, 'configured': rl_configured},
            'terminal': {'installed': terminal_installed, 'configured': terminal_configured},
            'hardware': {'installed': ros_installed, 'configured': ros_configured},
            'moveit': {'installed': moveit_installed, 'configured': ros_configured and moveit_configured},
        }
        model_digest = hashlib.sha256(model_path.read_bytes()).hexdigest() if model_path and model_path.is_file() else ''
        correction = (core.get('model') or {}).get('gravity_correction_path')
        correction_path = (Path(resources['core']).parent / correction).resolve() if correction else None
        correction_digest = hashlib.sha256(correction_path.read_bytes()).hexdigest() if correction_path and correction_path.is_file() else ''
        if preview_files is not None:
            preview_files.update(Path(value) for value in (c['profile_file'], listing['profile_file'], config_entry,
                                 *resources.values()) if value)
            preview_files.add(self.root / '.install/manifest.json')
            if model_path:
                preview_files.add(Path(resources['core']).parent / urdf_path)
            if correction:
                preview_files.add(Path(resources['core']).parent / correction)
        identity_config = {key: value for key, value in c.items() if key not in ('chain_id', 'device_id', 'legacy_default')}
        if canonical: identity_config['chain_id'] = chain['id']
        if c['device_id']: identity_config['device_id'] = c['device_id']
        fingerprint = hashlib.sha256((model_digest + correction_digest + json.dumps(profile, sort_keys=True) + json.dumps(identity_config, sort_keys=True) + ''.join(Path(v).read_text(errors='replace') for k, v in resources.items() if k in ('core', 'hardware') and Path(v).is_file())).encode()).hexdigest()
        return {'fingerprint': fingerprint, 'model_identity': {
                    'urdf_path': str(model_path) if model_path else '', 'urdf_sha256': model_digest,
                    'joint_names': (core.get('model') or {}).get('joint_names', []),
                    'base_frame': (core.get('model') or {}).get('base_frame', ''),
                    'tool_frame': (core.get('model') or {}).get('tool_frame', '')},
                **scope, 'resources': resources, 'chains': chains, 'profile_entry': profile,
                'configuration_entry_path': str(config_entry),
                'checks': checks, 'available': available, 'adapter_status': adapter_status,
                'unavailable_reasons': adapter_problems, 'write_enabled': write_enabled,
                'devices': devices, 'default_port': default_port, 'default_baudrate': selected.get('baudrate', ''),
                'serial_buses': [{'name': name, 'device': item.get('device', '')} for name, item in buses.items() if isinstance(item, dict)],
                'joint_units': joint_units, 'bus': bus_name, 'hardware_plugin': (profile.get('hardware') or {}).get('plugin', ''),
                'connection_overrides': overrides, 'connection_override_problem': connection_problem,
                'controllers': (profile.get('controllers') or {}).get('spawn', ['joint_state_broadcaster', 'joint_trajectory_controller']),
                'moveit_package': moveit_package, 'resource_paths': c['resource_paths']}
