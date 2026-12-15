#!/usr/bin/env python3
"""Check path provenance and native import against a disposable, write-disabled Profile."""
import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys
import tempfile

from check_adaptive_gain_flow import Native, ROOT, prepare_config

sys.path.insert(0, str(ROOT / 'apps' / 'launcher' / 'backend'))
import gain_sources
from persistence import CalibrationTrajectoryPreview
from trajectory_library import TrajectoryLibrary
import teach_record


def check(terminal, root):
    config, names = prepare_config(root)
    info = dict(profile='demo', profile_file=str(root / 'profiles.yaml'), named_chains=True,
                chain_id='left', resources={'core': str(config)})
    library = TrajectoryLibrary(root)
    scope = library.scope(info, root)
    folder = library.folder(scope) / 'measured'
    assert folder.is_relative_to(root)
    folder.mkdir(parents=True)
    meta = dict(id='a'*32, name='drag', scope=library._identity(scope), kind='general', format_version=2,
                input_type='teaching', time_source='observed', data_file='trajectory.csv',
                timing_file='timing.bin', units=scope['_joint_units'])
    count = 501
    with (folder / 'trajectory.csv').open('w', newline='') as stream, (folder / 'timing.bin').open('wb') as binary:
        writer = csv.writer(stream)
        writer.writerows([['sample_dt', .05], names])
        binary.write(struct.pack('<8sII', b'SATIME02', len(names), count))
        for i in range(count):
            t = i / (count - 1)
            q = [(.45 * (1 - math.cos(4*math.pi*t)) if axis in (1, 2) else .45 * math.sin(4*math.pi*t))
                 + .04 * math.sin((axis + 2)*2*math.pi*t) for axis in range(len(names))]
            writer.writerow(q)
            ns = 50_000_000*i
            binary.write(struct.pack('<QQB'+'q'*len(names)+'B', ns, i, 1, *([ns]*len(names)), (1<<len(names))-1))
    teach_record.update_summary(folder, meta)
    library._write_meta(folder, meta)
    original = {file: file.read_bytes() for file in folder.iterdir()}
    inventory = gain_sources.inventory(library, info)
    assert not inventory['tasks'] and not inventory['paths'][0]['reason']
    params = dict(inventory['paths'][0], confirmed=True, model=inventory['model'])

    def reject(**changes):
        try:
            gain_sources.create_task(library, info, {**params, **changes})
        except ValueError:
            return
        raise AssertionError('Accepted an unreviewed source')

    reject(confirmed=False)
    reject(content_revision='old')
    reject(model={})
    library._write_meta(folder, {**meta, 'scope': {**meta['scope'], 'mapping_sha256': 'old'}})
    reject()
    library._write_meta(folder, {**meta, 'input_type': 'waypoints'})
    reject()
    library._write_meta(folder, meta)
    timing = folder / 'timing.bin'
    timing.write_bytes(original[timing][:-1])
    reject()
    timing.write_bytes(original[timing])
    assert not gain_sources.inventory(library, info)['tasks']
    task = gain_sources.create_task(library, info, params)
    assert task['trajectory']['samples'] == count and not task['has_result']
    assert task['source_name'] == meta['name']
    preview = CalibrationTrajectoryPreview().sample(task['directory'], task['task_id'], .25)
    assert preview['samples'] == count and preview['joint_names'] == names
    assert preview['urdf_fingerprint'] == inventory['model']['urdf_fingerprint']
    assert preview['sample_index'] == 125 and math.isclose(preview['positions'][1], .9 + .04*math.sin(1.5*math.pi))
    assert task['metadata']['trajectory_origin']['content_revision'] == params['content_revision']
    assert not (Path(task['directory']) / 'gain-candidate.json').exists()
    assert all(file.read_bytes() == data for file, data in original.items())
    assert gain_sources.inventory(library, info)['tasks'][0]['task_id'] == task['task_id']
    assert not gain_sources.inventory(library, {**info, 'chain_id': 'right'})['tasks']
    native = Native(terminal, config, root / 'mock')
    try:
        native.request('activate')
        native.ready()
        plan = native.request('model_calibration_import_trajectory', {'directory': task['directory']})
        assert plan['phase'] == 'waiting_replay_confirmation' and plan['task_id'] != task['task_id']
        assert plan['source_task_id'] == task['task_id']
    finally:
        native.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--terminal', type=Path, required=True)
    with tempfile.TemporaryDirectory(prefix='serialarm-gain-sources-') as temporary:
        check(parser.parse_args().terminal.resolve(), Path(temporary))
    print('GAIN_SOURCES_PASS')
