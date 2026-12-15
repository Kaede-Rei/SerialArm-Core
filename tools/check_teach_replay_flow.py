#!/usr/bin/env python3
"""Regression checks for the native planner using temporary, write-disabled fixtures."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
import time

from check_adaptive_gain_flow import Native, prepare_config


def check_rate(probe: Path, config: Path, names: list[str], folder: Path):
    folder.mkdir()
    record = folder / 'trajectory.csv'

    def preview(step, rate, **options):
        with record.open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerows([['sample_dt', .02], names, [0] * len(names)])
            writer.writerows([[step] + [0] * (len(names) - 1)] * 19)
        response = subprocess.run([str(probe), '--config', str(config), '--teach-preview', str(folder),
                                   '--teach-options', json.dumps({'direction': 'forward', 'rate': rate, **options})],
                                  text=True, capture_output=True, timeout=10)
        result = json.loads(response.stdout)
        assert response.returncode == (0 if result['ok'] else 2), result
        return result

    original = preview(.0004, 1)
    assert original['ok'] and original['rate'] == 1 and math.isclose(original['duration_s'], .38), original
    def limit(mode, **options):
        plan = preview(.0004, 1, mode=mode, arrival_preset='teaching', **options)
        assert plan['ok'], plan
        return plan['diagnostics']['endpoint_position'][0]
    assert math.isclose(limit('RIGID'), math.radians(1))
    assert math.isclose(limit('COMPLIANT'), math.radians(3))
    assert math.isclose(limit('COMPLIANT', direction='cycle', cycles=1), .001)
    assert math.isclose(limit('RIGID', position_tolerance=[.002] * len(names)), .002)
    assert math.isclose(original['diagnostics']['endpoint_position'][0], .001)
    assert math.isclose(preview(.0004, 1, mode='COMPLIANT', arrival_preset='precision')['diagnostics']['endpoint_position'][0], .001)
    csp = json.loads(config.read_text())
    csp['control']['runtime']['control_path'] = 'CSP'
    csp['safety_policy']['max_tracking_error'] = dict.fromkeys(names, .05)
    mit_config = config
    config = folder.parent / 'offline-csp.yaml'
    config.write_text(json.dumps(csp))
    assert math.isclose(limit('COMPLIANT'), .001)
    config = mit_config
    blocked = preview(.004, 1)
    assert not blocked['ok'] and 'joint1 acceleration' in blocked['error'], blocked
    suggested = float(re.search(r'\[verified_rate=([\d.]+)\]', blocked['error'])[1])
    assert .50 < suggested < 1, blocked
    verified = preview(.004, suggested)
    assert verified['ok'] and math.isclose(verified['duration_s'], .38 / suggested), verified
    assert not preview(.004, suggested + .01)['ok']
    return {'original_rate': original['rate'], 'verified_rate': suggested}


def check_handover(terminal: Path, config: Path, names: list[str], folder: Path):
    folder.mkdir()
    native = Native(terminal, config, folder)
    try:
        native.request('activate')
        target = [float(pos) + .025 for pos in native.ready()['joint']['pos']]
        record, manifest = folder / 'waypoints.csv', folder / 'metadata.json'
        with record.open('w', newline='') as stream:
            csv.writer(stream, lineterminator='\n').writerows([names, target, [pos + .01 for pos in target]])
        manifest.write_text(json.dumps({'format_version': 2, 'input_type': 'waypoints', 'time_source': 'untimed',
                                       'units': ['rad'] * len(names), 'scope': {'joints': names},
                                       'data_file': record.name, 'algorithm': 'stop', 'visits': []}))
        identity = {'loaded_id': 'pair', 'context': 'mock', 'content_revision': 'v1', 'source_kind': 'general'}
        native.request('teach_replay_load', {**identity, 'path': str(record), 'manifest_path': str(manifest)})
        options = {'direction': 'forward', 'cycles': 1, 'mode': 'RIGID', 'rate': 1, 'algorithm': 'stop', 'arrival_preset': 'teaching'}

        def prepare(request_id):
            params = {**identity, 'options': options, 'request_id': request_id}
            plan = native.request('teach_replay_prepare', params)
            return {**params, 'plan_id': plan['plan_id'], 'confirmed': True,
                    'deadline_ns': time.monotonic_ns() + 8_000_000_000}

        def refused(params):
            try:
                native.request('teach_replay_play', params)
            except RuntimeError as exc:
                return str(exc)
            raise AssertionError('Unexpected replay admission')

        native.request('move_to', {'positions': target, 'speed_scale': .05})
        pending = prepare('moving')
        assert native.request('status')['motion']['state'] == 'running'
        busy = refused(pending)
        assert 'stale replay confirmation' in refused(pending)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            motion = native.request('status')['motion']
            if motion['state'] == 'completed':
                break
            assert motion['state'] == 'running', motion
            time.sleep(.02)
        assert motion['reference_complete'] and motion['target_reached'], motion
        playing = native.request('teach_replay_play', prepare('settled'))
        assert playing['phase'] == 'playing', playing
        assert 'point motion' in busy, busy
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            replay = native.request('teach_replay_status')
            if replay['phase'] != 'playing':
                break
            time.sleep(.02)
        assert replay['phase'] == 'ready' and replay['completed'] == 1, replay
        review = replay['review']
        assert math.isclose(review['endpoint_position'][0], math.radians(1), rel_tol=1e-5), review
        assert math.isclose(review['position_tolerance'][0], .001)
        for field in ('motion_peak', 'endpoint_error', 'endpoint_speed'):
            assert len(review['passes'][0][field]) == len(names), review
        return {'moving_refused': True, 'settled_replay': replay['phase']}
    finally:
        native.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--terminal', type=Path, required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='serialarm-replay-') as temporary:
        directory = Path(temporary)
        config, names = prepare_config(directory)
        rate = check_rate(args.probe.resolve(), config, names, directory / 'teaching')
        handover = check_handover(args.terminal.resolve(), config, names, directory / 'storage')
        print(json.dumps({**rate, **handover}))


if __name__ == '__main__':
    main()
