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

from check_adaptive_gain_flow import prepare_config


def check_rate(probe: Path, config: Path, names: list[str], folder: Path):
    folder.mkdir()
    record = folder / 'trajectory.csv'

    def preview(step, rate):
        with record.open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerows([['sample_dt', .02], names, [0] * len(names)])
            writer.writerows([[step] + [0] * (len(names) - 1)] * 19)
        response = subprocess.run([str(probe), '--config', str(config), '--teach-preview', str(folder),
                                   '--teach-options', json.dumps({'direction': 'forward', 'rate': rate})],
                                  text=True, capture_output=True, timeout=10)
        result = json.loads(response.stdout)
        assert response.returncode == (0 if result['ok'] else 2), result
        return result

    original = preview(.0004, 1)
    assert original['ok'] and original['rate'] == 1 and math.isclose(original['duration_s'], .38), original
    blocked = preview(.004, 1)
    assert not blocked['ok'] and 'joint1 acceleration' in blocked['error'], blocked
    suggested = float(re.search(r'\[verified_rate=([\d.]+)\]', blocked['error'])[1])
    assert .50 < suggested < 1, blocked
    verified = preview(.004, suggested)
    assert verified['ok'] and math.isclose(verified['duration_s'], .38 / suggested), verified
    assert not preview(.004, suggested + .01)['ok']
    return {'original_rate': original['rate'], 'verified_rate': suggested}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', type=Path, required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='serialarm-replay-') as temporary:
        directory = Path(temporary)
        config, names = prepare_config(directory)
        print(json.dumps(check_rate(args.probe.resolve(), config, names, directory / 'teaching')))


if __name__ == '__main__':
    main()
