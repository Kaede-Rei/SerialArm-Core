#!/usr/bin/env python3
"""Offline regression checks for per-robot pose storage and browser import."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
from model_calibration_source import recorded_file_fingerprint
from pose_library import pose_library


class PoseLibraryTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        urdf = self.root / 'arm.urdf'
        urdf.write_text('<robot name="test"/>')
        self.identity = dict(urdf_path=str(urdf), joint_names=['a', 'b'], tool_frame='tcp')
        self.info = dict(profile='robot', profile_file=str(self.root / 'catalog.yaml'),
                         model_identity=self.identity, legacy_default=True)
        self.model = dict(urdf_fingerprint=recorded_file_fingerprint(urdf),
                          joint_names=['a', 'b'], tool_frame='tcp')
        self.poses = [dict(name='测试', q=[0.123456789, -0.25], preview='data:image/webp;base64,UklGRg=='),
                      dict(name='零位', q=[0, 0])]
        self.file = self.root / 'robot' / '.serialarm' / 'poses.json'

    def request(self, action='load', info=None, model=None, **payload):
        return pose_library(info or self.info, self.root, dict(action=action, model=model or self.model, **payload))

    def test_scope(self):
        self.assertEqual(self.request()['items'], [])
        self.assertFalse(self.file.exists())
        saved = self.request('import', items=self.poses)
        self.assertEqual(json.loads(self.file.read_text())['libraries'][0]['items'], self.poses)
        for scope in [dict(profile='other'), dict(device_id='left'), dict(named_chains=True, chain_id='arm')]:
            self.assertEqual(self.request(info={**self.info, **scope})['items'], [])
        for change in [dict(tool_frame='other'), dict(joint_names=['b', 'a'])]:
            different = dict(self.info, model_identity={**self.identity, **change})
            with self.assertRaises(ValueError):
                self.request('save', info=different, revision=saved['revision'], items=[])
            scoped = dict(self.model, **change)
            self.assertEqual(self.request(info=different, model=scoped)['items'], [])
            self.request('import', info=different, model=scoped, items=self.poses[1:])
        self.assertEqual(self.request(), saved)
        Path(self.identity['urdf_path']).write_text('<robot name="new"/>')
        with self.assertRaises(ValueError):
            self.request('import', items=self.poses)

    def test_conflicting_import_retry_and_stale_edit(self):
        previous = [dict(name='测试', q=[1, 1]), self.poses[1]]
        start = self.request('save', items=previous, revision=self.request()['revision'])
        imported = self.request('import', items=self.poses)
        self.assertEqual(imported['items'], previous + [dict(self.poses[0], name='测试 (2)')])
        with self.assertRaises(ValueError):
            self.request('save', items=[], revision=start['revision'])
        edited = self.request('save', items=self.poses[1:], revision=imported['revision'])
        # A crash after writing and before clearing localStorage must not resurrect a deleted pose.
        self.assertEqual(self.request('import', items=self.poses), edited)
        self.assertEqual(self.request(), edited)

    def test_invalid_data_and_failed_writes_preserve_disk(self):
        saved = self.request('import', items=self.poses)
        for bad in [[{}], [self.poses[0]] * 2, [dict(name='a', q=[1])],
                    [dict(name='a', q=[0, float('nan')])], [dict(name='a', q=[True, 0])],
                    [dict(name='a', q=[0, 1], preview='file:///tmp/file')]]:
            with self.assertRaises(ValueError):
                self.request('import', items=bad)
        with patch.object(Path, 'replace', side_effect=OSError('disk full')), self.assertRaises(OSError):
            self.request('save', revision=saved['revision'], items=[])
        self.assertEqual(self.request(), saved)
        self.file.write_text('{')
        with self.assertRaises(ValueError):
            self.request('import', items=self.poses)
        self.assertEqual(self.file.read_text(), '{')


if __name__ == '__main__':
    unittest.main()
