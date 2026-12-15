"""Read-only gain source selection and explicit conversion of measured teaching paths."""
from __future__ import annotations

import csv
from datetime import datetime
import json
from pathlib import Path
import shutil
import tempfile
import uuid

from model_calibration_source import recorded_file_fingerprint
from persistence import list_model_calibration_records
from profile_storage import profile_home, scoped_profile
import teach_record
import workflow_registry


def _model(info, scope):
    core = Path(info['resources']['core'])
    return dict(profile=info['profile'], joint_names=scope['joints'],
                core_fingerprint=recorded_file_fingerprint(core),
                urdf_fingerprint=recorded_file_fingerprint(scope['_urdf']))


def _reason(item):
    if item.get('kind') != 'general':
        return 'special'
    if item.get('input_type') == 'waypoints':
        return 'waypoints'
    if item.get('input_type') != 'teaching' or item.get('time_source') != 'observed':
        return 'unmeasured'
    if not item.get('compatible'):
        return 'mismatch'
    if not item.get('content_revision') or item.get('format_version') != 2:
        return 'unverified'
    return ''


def inventory(library, info):
    """Separate compatible tasks, reviewable results and paths needing a new task."""
    scope = library.scope(info, library.root)
    model = _model(info, scope)
    records = list_model_calibration_records(profile_home(info, library.root), None,
        profile_name=info['profile'], legacy_root=None if scoped_profile(info) else library.root)
    tasks = []
    for record in records:
        if 'gain' not in workflow_registry.classify(record):
            continue
        metadata = record['metadata']
        matches = all(metadata.get(key) == value for key, value in model.items() if key != 'profile')
        result = (Path(record['directory']) / 'gain-candidate.json').is_file()
        if not matches or not (record['trajectory']['valid'] or result):
            continue
        origin = metadata.get('trajectory_origin')
        tasks.append(dict(task_id=record['task_id'], directory=record['directory'],
                          name=(origin.get('name') if isinstance(origin, dict) else None) or record['task_id'],
                          trajectory=record['trajectory'], has_candidate=result))
    paths = [{**{key: item.get(key) for key in ('id', 'name', 'samples', 'duration_s', 'content_revision',
                                                'timing_edited')}, 'reason': _reason(item)}
             for item in library.list(scope)]
    return {'tasks': tasks, 'paths': paths, 'model': model}


def create_task(library, info, params):
    """Create a new reference from raw recorded positions, never a result or permission."""
    if params.get('confirmed') is not True:
        raise ValueError('请确认从原始示教数据创建标定任务')
    scope = library.scope(info, library.root)
    model = _model(info, scope)
    if model != params.get('model'):
        raise ValueError('当前设备配置有变化，请刷新后重新选择轨迹')
    folder, meta = library.ensure(scope, params.get('id'))
    if _reason({**meta, 'compatible': True}) or not meta.get('sha256') or meta.get('units') != scope['_joint_units']:
        raise ValueError('需要与当前模型匹配且包含实测时间的拖拽示教轨迹，请重新采集')
    # Bind the confirmation to exactly the validated CSV and timing data, even for imported ZIPs.
    if folder.is_symlink() or any((folder / name).is_symlink() for name in teach_record.members(meta)):
        raise ValueError('轨迹目录不支持符号链接')
    parent = profile_home(info, library.root) / '.serialarm' / 'model-calibration'
    parent.mkdir(parents=True, exist_ok=True)
    task_id = 'model-calibration-' + datetime.now().strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:10]
    target = parent / task_id
    with tempfile.TemporaryDirectory(dir=parent, prefix='.gain-source-') as temp:
        task = Path(temp) / 'task'
        source = task / 'source'
        source.mkdir(parents=True)
        raw = source / 'recording'
        raw.mkdir()
        for name in teach_record.members(meta):
            shutil.copyfile(folder / name, raw / name)
        if json.loads((raw / 'metadata.json').read_text(encoding='utf-8')) != meta:
            raise ValueError('轨迹已改变，请刷新后重新选择')
        teach_record.update_summary(raw, meta, check_hashes=True)
        if meta['content_revision'] != params.get('content_revision'):
            raise ValueError('轨迹版本已变化，请刷新后重新确认')
        positions, times, _, fresh = teach_record.data_rows(raw, meta)
        if len(positions) > 300000 or not all(fresh) or any(b-a > .5 for a, b in zip(times, times[1:])):
            raise ValueError('采集反馈不连续或样本数量超过限制，请重新采集')
        if all(row == positions[0] for row in positions):
            raise ValueError('未记录到关节运动，请重新采集')
        for name, path, key in (('model.urdf', scope['_urdf'], 'urdf_fingerprint'),
                                ('core.yaml', info['resources']['core'], 'core_fingerprint')):
            shutil.copyfile(path, source / name)
            if recorded_file_fingerprint(source / name) != model[key]:
                raise ValueError('模型或参数在创建任务期间已变化，请重新核对')
        if library.scope(info, library.root) != scope:
            raise ValueError('关节映射已变化，请重新核对')
        # Calibration retimes the geometric reference in Core. The nominal interval
        # preserves the measured duration, while the original timing stays in source.
        with (task / 'trajectory.csv').open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(['sample_dt', times[-1] / (len(positions)-1)])
            writer.writerow(['index', *scope['joints']])
            writer.writerows([index, *row] for index, row in enumerate(positions))
        origin = {key: meta[key] for key in ('id', 'name', 'scope', 'content_revision', 'sha256', 'time_source')}
        metadata = dict(**model, task_id=task_id, workflow_kind='teaching', trajectory_origin=origin,
                        source_type='revalidated_teaching_reference', gain_budget_source_duration_s=times[-1],
                        gain_budget_source='original_recorded_samples', gain_budget_source_task_id=task_id)
        (task / 'metadata.json').write_text(json.dumps(metadata, ensure_ascii=False, allow_nan=False), encoding='utf-8')
        record = workflow_registry.load(task, 'gain')
        if not record['trajectory']['valid']:
            raise ValueError('未生成有效的标定轨迹')
        task.rename(target)
    return workflow_registry.load(target, 'gain')
