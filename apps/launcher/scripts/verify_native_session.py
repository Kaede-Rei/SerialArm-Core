#!/usr/bin/env python3
"""Check native startup readiness and process-exit diagnostics without hardware."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'backend'))
import bridge
from machine import NativeSession
from teach_preview import ReplayReview, ReplaySource


RESPONDING_NATIVE = '''
import json, sys
for line in sys.stdin:
    request = json.loads(line)
    if request["method"] in ("connect", "teach_replay_play"):
        continue
    result = {"robot_state": "INACTIVE"} if request["method"] == "status" else True
    if request["method"] == "teach_replay_status":
        result = {"phase": "playing", "plan_id": "once"}
    print(json.dumps({"id": request["id"], "result": result}), flush=True)
    if request["method"] == "shutdown":
        break
'''


class NativeSessionTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='serialarm-native-session-')
        self.events = []
        self.native = NativeSession(self.events.append, self.directory.name)

    def tearDown(self):
        self.native.close()
        self.directory.cleanup()

    def start(self, script):
        return self.native.start([sys.executable, '-u', '-c', script], os.environ.copy(), [])

    def test_config_failure_reports_native_stderr_and_exit_code(self):
        failure = "import sys; print(\"配置加载失败: capability.admittance.observer: missing field 'mode'\", file=sys.stderr); sys.exit(1)"
        with self.assertRaisesRegex(ValueError, "native process exited \\(code 1\\).*missing field 'mode'"):
            self.start(failure)
        self.assertEqual(self.native.status()['state'], 'exited')
        self.assertEqual(self.native.status()['exit_code'], 1)
        self.assertFalse(any(event.get('event') == 'session' and event.get('state') == 'running'
                             for event in self.events))

    def test_start_waits_for_status_before_reporting_running(self):
        self.start(RESPONDING_NATIVE)
        self.assertEqual(self.native.seq, 1)
        self.assertFalse(self.events)
        self.native.announce_running()
        self.assertEqual(self.events[-1]['state'], 'running')
        self.assertEqual(self.native.status()['state'], 'running')
        self.assertEqual(self.native.request('status'), {'robot_state': 'INACTIVE'})

    def test_connect_timeout_reports_recovery_before_normal_running_announcement(self):
        self.start(RESPONDING_NATIVE)
        try:
            with self.assertRaises(TimeoutError):
                self.native.request('connect', timeout=0.05)
            self.assertEqual(self.events[-1]['state'], 'running')
            self.assertTrue(self.events[-1]['recovery_required'])
            self.assertEqual(self.events[-1]['recovery_reason'], 'connect')
        finally:
            self.native.stop(force=True)

    def test_replay_timeout_keeps_stop_and_ordered_reconciliation_available(self):
        # Simulate acceptance with a lost start receipt, independently of
        # the transport recovery rule for unrelated hardware commands.
        state = self.start(RESPONDING_NATIVE)
        params = {'deadline_ns': time.monotonic_ns() + 8_000_000_000}
        with self.assertRaises(TimeoutError):
            self.native.request('teach_replay_play', params, timeout=.04)
        self.assertTrue(self.native.status()['replay_unknown'])
        self.assertFalse(self.native.status()['recovery_required'])
        with self.assertRaisesRegex(ValueError, '状态未知'):
            self.native.request('teach_replay_play', params)
        with self.assertRaisesRegex(ValueError, '会话'):
            self.native.request('teach_replay_status', expected_session='old')
        status = self.native.request('teach_replay_status', expected_session=state['session_id'])
        self.assertEqual(status, {'phase': 'playing', 'plan_id': 'once'})
        self.assertFalse(self.native.status()['replay_unknown'])
        self.assertTrue(self.native.request('teach_replay_stop'))

    def test_loaded_replay_is_one_shot_and_cancellable_before_dispatch(self):
        native = Mock()
        native.status.return_value = {'session_id': 'session'}
        source = ReplaySource('scope', {'loaded_id': '', 'content_revision': 'recording-1',
                                         'source_kind': 'contact_first'})
        options = {'kind': 'cycle', 'cycles': 2, 'rate': .2, 'mode': 'RIGID', 'endpoint_dwell_s': 1}
        with self.assertRaises(ValueError):
            source.require('scope', 'B', 'contact_first')
        with self.assertRaises(ValueError):
            source.require('other', '', 'contact_first')
        with self.assertRaises(ValueError):
            source.require('scope', '', 'general')
        for cancel in (True, False):
            review = ReplayReview('session', source, options)
            native.request.side_effect = [{'plan_id': 'once', 'duration_s': 3}, TimeoutError(),
                                          {'phase': 'playing', 'plan_id': 'once'}]
            plan = review.prepare(native, ['joint1'])
            self.assertEqual(native.request.call_args.args[1]['options']['direction'], 'contact_cycle')
            params = {**options, 'confirmed': True, 'plan_id': plan['plan_id'], 'id': ''}
            for change in ({'kind': 'withdraw'}, {'endpoint_dwell_s': 0}, {'cycles': 3},
                           {'mode': 'DRAG'}, {'plan_id': 'old'}, {'confirmed': False}):
                with self.assertRaises(ValueError):
                    review.confirm(native, {**params, **change})
            start = review.confirm(native, params)
            if cancel:
                review.cancelled.set()
                with self.assertRaises(ValueError):
                    start()
                self.assertEqual(native.request.call_count, 1)
            else:
                self.assertEqual(start(), {'phase': 'playing', 'plan_id': 'once'})
                self.assertEqual([c.args[0] for c in native.request.call_args_list],
                                 ['teach_replay_prepare', 'teach_replay_play', 'teach_replay_status'])
            with self.assertRaises(ValueError):
                review.confirm(native, params)
            native.reset_mock()

    def test_retry_after_failed_start_discards_old_diagnostics(self):
        with self.assertRaises(ValueError):
            self.start("import sys; print('first startup failed', file=sys.stderr); sys.exit(2)")
        self.start(RESPONDING_NATIVE)
        self.assertEqual(list(self.native.stderr_tail), [])
        self.assertNotIn('exit_error', self.native.status())

    def test_runtime_exit_reports_the_failure_to_pending_request(self):
        native = '''
import json, sys
for line in sys.stdin:
    request = json.loads(line)
    if request["method"] != "status":
        print("native runtime failed", file=sys.stderr)
        sys.exit(3)
    print(json.dumps({"id": request["id"], "result": {"robot_state": "INACTIVE"}}), flush=True)
'''
        self.start(native)
        with self.assertRaisesRegex(ValueError, r'native process exited \(code 3\): native runtime failed'):
            self.native.request('trigger_failure')
        self.assertEqual(self.native.status()['state'], 'exited')

    def test_startup_timeout_releases_process_and_device_for_retry(self):
        request = self.native.request
        self.native.request = lambda method, **kwargs: request(method, timeout=0.05, **kwargs)
        device = str(Path(self.directory.name) / 'mock-device')
        with self.assertRaises(TimeoutError):
            self.native.start([sys.executable, '-u', '-c', 'import sys; sys.stdin.read()'],
                              os.environ.copy(), [device])
        self.assertIsNotNone(self.native.proc.poll())
        self.assertEqual(self.native.status()['state'], 'exited')
        self.assertEqual(self.native.leases, [])
        self.assertFalse(any(event.get('state') == 'running' for event in self.events))
        self.native.request = request
        self.native.start([sys.executable, '-u', '-c', RESPONDING_NATIVE], os.environ.copy(), [device])
        self.assertEqual(self.native.status()['state'], 'running')


class HardwareBridgeTests(unittest.TestCase):
    def start_hardware(self, mode, permissions=None):
        script = '''
import json, sys
mode = sys.argv[1]
connected = False
for line in sys.stdin:
    request = json.loads(line)
    method = request['method']
    reply = {'id': request['id'], 'result': True}
    if method == 'connect':
        if mode == 'failed':
            reply = {'id': request['id'], 'error': 'connect failed: MOTOR_BUS_CONNECT_FAILED'}
        connected = mode == 'connected'
    if method == 'status':
        reply['result'] = {'hardware_connected': connected}
    print(json.dumps(reply), flush=True)
    if method == 'shutdown':
        break
'''
        with tempfile.TemporaryDirectory(prefix='serialarm-native-bridge-') as temp:
            native = NativeSession(bridge.emit, temp)
            spawn_native = native.start
            inspector = Mock()
            inspector.inspect.return_value = {
                'profile': 'fixture', 'profile_file': str(Path(temp) / 'profiles.yaml'), 'fingerprint': 'fixture',
                'write_enabled': True, 'available': {'workbench': True}, 'hardware_plugin': 'fixture',
                'resources': {'core': 'core.yaml', 'hardware': 'hardware.yaml'}, 'checks': [], 'devices': [],
            }
            inspector.machine_terminal.return_value = 'mock terminal'
            profiles = Mock()
            profiles._readiness.return_value = {
                'connection_readiness': {'hardware_connectable': True},
                'commissioning_operator_permissions': permissions or {},
            }
            rpc = json.dumps({'id': 1, 'method': 'workbench_start', 'params': {
                'config': {'profile': 'fixture'}, 'confirmed': True, 'fingerprint': 'fixture', 'require_hardware': True,
            }}) + '\n'
            stdout, stderr = io.StringIO(), io.StringIO()
            with patch.object(bridge, 'NativeSession', return_value=native), \
                    patch.object(bridge, 'Inspector', return_value=inspector), \
                    patch.object(bridge, 'ProfileLibrary', return_value=profiles), \
                    patch.object(bridge.signal, 'signal'), patch('sys.stdin', io.StringIO(rpc)), \
                    patch.object(native, 'start', side_effect=lambda _argv, env, _devices:
                                 spawn_native([sys.executable, '-u', '-c', script, mode], env, [])) as start, \
                    redirect_stdout(stdout), redirect_stderr(stderr):
                bridge.main()
            messages = [json.loads(line) for line in stdout.getvalue().splitlines()]
        reply = next(message for message in messages if message.get('id') == 1)
        running = [message for message in messages if message.get('event') == 'session' and message.get('state') == 'running']
        return reply, running, start.call_args.args[0]

    def test_hardware_start_reports_running_after_confirmed_connection(self):
        reply, running, argv = self.start_hardware('connected')
        self.assertTrue(reply['result']['hardware_connected'])
        self.assertEqual(len(running), 1)
        self.assertEqual(running[0]['session_id'], reply['result']['session_id'])
        self.assertNotIn('--commissioning-acceptance', argv)

    def test_hardware_start_loads_only_current_operator_acceptances(self):
        reply, _, argv = self.start_hardware('connected', {
            'gravity_model_validated': True, 'observation_validated': True, 'response_validated': False,
        })
        self.assertTrue(reply['result']['hardware_connected'])
        self.assertEqual([argv[index + 1] for index, arg in enumerate(argv) if arg == '--commissioning-acceptance'],
                         ['gravity_model_validated', 'observation_validated'])

    def test_stale_operator_acceptance_leaves_read_and_disable_available(self):
        library, native = Mock(), Mock()
        library._readiness.return_value = {'commissioning_operator_permissions': {}}
        options = {'operator_permissions': ('gravity_model_validated',)}
        with self.assertRaisesRegex(ValueError, '人工确认需复查'):
            bridge.verify_machine_admission(library, {}, 'activate', {}, native, **options)
        bridge.verify_machine_admission(library, {}, 'status', {}, native, **options)
        bridge.verify_machine_admission(library, {}, 'deactivate', {}, native, **options)
        native.request.assert_not_called()

    def test_gravity_permission_request_never_uses_native_validation(self):
        library, native = Mock(), Mock()
        library.set_gravity_operator_permission.return_value = {'requires_reconnect': True}
        params = {'config': {'profile': 'fixture'}, 'stage': 'gravity_verification',
                  'gravity_permission': True, 'scope': 'current'}
        requests = [params, {**params, 'stage': 'model_connection'}, {**params, 'force_complete': True}]
        rpc = '\n'.join(json.dumps({'id': index, 'method': 'readiness_record', 'params': item})
                        for index, item in enumerate(requests, 1)) + '\n'
        stdout = io.StringIO()
        with patch.object(bridge, 'NativeSession', return_value=native), \
                patch.object(bridge, 'ProfileLibrary', return_value=library), \
                patch.object(bridge.signal, 'signal'), patch('sys.stdin', io.StringIO(rpc)), \
                redirect_stdout(stdout), redirect_stderr(io.StringIO()):
            bridge.main()
        replies = {item['id']: item for item in map(json.loads, stdout.getvalue().splitlines()) if 'id' in item}
        self.assertFalse(replies[1]['result']['requires_reconnect'])
        self.assertIn('error', replies[2])
        self.assertIn('error', replies[3])
        library.set_gravity_operator_permission.assert_called_once_with(bridge.config_values(params['config']), True, 'current')
        library.record_stage.assert_not_called()
        native.request.assert_not_called()

    def test_hardware_start_does_not_report_running_on_definite_failure(self):
        for mode, expected in (('failed', '无法连接执行器通信设备'), ('unconfirmed', '原生工作台未确认真机连接')):
            with self.subTest(mode=mode):
                reply, running, _ = self.start_hardware(mode)
                self.assertIn(expected, reply['error']['message'])
                self.assertFalse(running)


if __name__ == '__main__':
    unittest.main()
