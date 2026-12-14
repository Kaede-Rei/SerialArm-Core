"""Offline poses belong to a Profile, with separate lists for incompatible models."""
import fcntl
import hashlib
import json
import math
import os
import re
import tempfile
from pathlib import Path

from model_calibration_source import recorded_file_fingerprint
from profile_storage import profile_home


def _digest(value):
    payload = json.dumps(value, allow_nan=False, sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(payload.encode()).hexdigest()


def _validate(items, size):
    if not isinstance(items, list):
        raise ValueError('姿态库格式无效')
    names = set()
    for item in items:
        if not isinstance(item, dict) or item.keys() - {'name', 'q', 'preview'}:
            raise ValueError('姿态格式无效')
        name, q = item.get('name'), item.get('q')
        if not isinstance(name, str) or not name.strip() or len(name) > 40 or name in names:
            raise ValueError('姿态名称为空、重复或超过 40 个字符')
        names.add(name)
        if (not isinstance(q, list) or len(q) != size or
                not all(type(v) in (int, float) and math.isfinite(v) for v in q)):
            raise ValueError(f'姿态「{name}」的关节数或关节值无效')
        if 'preview' in item and (not isinstance(item['preview'], str) or not re.fullmatch(
                r'data:image/webp;base64,[A-Za-z0-9+/]+=*', item['preview'])):
            raise ValueError(f'姿态「{name}」的缩略图格式无效')


def _read(path):
    if not path.exists():
        return {'version': 1, 'libraries': []}
    data = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict) or data.get('version') != 1 or not isinstance(data.get('libraries'), list):
        raise ValueError('无法识别姿态库格式，请检查 poses.json')
    return data


def _write(path, data):
    file = tempfile.NamedTemporaryFile(dir=path.parent, mode='w', encoding='utf-8', delete=False)
    temp = Path(file.name)
    try:
        with file:
            json.dump(data, file, indent=2, allow_nan=False, ensure_ascii=False)
            file.flush()
            os.fsync(file.fileno())
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)


def _merge(items, legacy):
    # Never overwrite an existing pose or trim the imported list to the shelf limit.
    by_name = {item['name']: item for item in items}
    for item in legacy:
        name = item['name']
        index = 1
        while name in by_name and by_name[name] != dict(item, name=name):
            index += 1
            suffix = f' ({index})'
            name = item['name'][:40 - len(suffix)] + suffix
        by_name[name] = dict(item, name=name)
    return list(by_name.values())


def pose_library(info, root, params):
    identity = info['model_identity']
    model = {'urdf_fingerprint': recorded_file_fingerprint(identity['urdf_path']),
             'joint_names': identity['joint_names'], 'tool_frame': identity['tool_frame']}
    if not model['joint_names'] or params.get('model') != model:
        raise ValueError('姿态库与当前模型不匹配，请重新加载模型')
    path = profile_home(info, root) / '.serialarm' / 'poses.json'
    action = params.get('action', 'load')

    def current(data):
        library = next((entry for entry in data['libraries'] if entry['model'] == model), None)
        if library is None:
            library = {'model': model, 'items': []}
            data['libraries'].append(library)
        _validate(library['items'], len(model['joint_names']))
        return library

    if action == 'load':
        items = current(_read(path))['items']
        return {'items': items, 'revision': _digest(items)}
    if action not in ('save', 'import'):
        raise ValueError('未知的姿态库操作')
    items = params.get('items')
    _validate(items, len(model['joint_names']))
    path.parent.mkdir(parents=True, exist_ok=True)
    # Lock the directory, since atomic replacement changes the file's inode.
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        data = _read(path)
        library = current(data)
        if action == 'import':
            receipt = _digest(items)
            imports = library.setdefault('imports', [])
            if receipt in imports:
                return {'items': library['items'], 'revision': _digest(library['items'])}
            items = _merge(library['items'], items)
            imports.append(receipt)
        elif params.get('revision') != _digest(library['items']):
            raise ValueError('姿态库已变更，请重新加载模型后再保存')
        library['items'] = items
        _write(path, data)
        os.fsync(directory)
        if _read(path) != data:
            raise ValueError('姿态库写入后校验失败，请检查 poses.json')
        return {'items': items, 'revision': _digest(items)}
    finally:
        os.close(directory)
