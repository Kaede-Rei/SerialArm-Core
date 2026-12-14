"""File previews and one-shot plans for the currently loaded recording."""
import json
import math
from pathlib import Path
import select
import subprocess
import tempfile
import threading
import time
import uuid

from profiles import file_versions
from teach_record import members


def validate_rate(options, kind):
    if not isinstance(options, dict):
        raise ValueError('回放参数必须是对象')
    rate = options.get('rate', 1)
    lo, hi = (.05, 1.) if kind == 'contact_first' else (.2, 2.)
    if type(rate) not in (int, float) or not math.isfinite(rate) or not lo <= rate <= hi:
        raise ValueError(f'回放倍率必须在 {lo:.2f}× 至 {hi:.2f}× 之间')


class TeachPreview:
    def __init__(self):
        self.process = None
        self.plan_id = None
        self.session = None
        self.record_id = None

    def close(self):
        process, self.process = self.process, None
        self.plan_id = self.session = self.record_id = None
        if process is not None:
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            finally:
                process.stdout.close()

    def _read(self, timeout):
        if not select.select([self.process.stdout], [], [], timeout)[0]:
            raise ValueError('离线轨迹预览超时')
        line = self.process.stdout.readline()
        if not line:
            raise ValueError('离线轨迹预览进程已退出')
        result = json.loads(line)
        if result.get('ok') is not True:
            raise ValueError(result.get('error') or '轨迹生成失败')
        return result

    def prepare(self, inspector, library, native, config, record_id, options, session, root, draft=None):
        self.close()
        info = inspector.inspect(config)
        scope = library.scope(info, root)
        if draft is not None:
            validate_rate(options, 'general')
            if record_id != 'pose-draft' or not isinstance(draft, dict) or draft.get('algorithm') != options.get('algorithm'):
                raise ValueError('组合草稿和生成选项不一致')
            # The probe retains the immutable plan in memory after preparation.
            with tempfile.TemporaryDirectory(prefix='serialarm-poses-') as tmp:
                meta = library.write_waypoints(Path(tmp), scope, '', draft)
                return self._prepare(inspector, native, info, Path(tmp), meta, record_id, options, session, offline=True)
        directory, meta = library.ensure(scope, record_id)
        validate_rate(options, 'general')
        return self._prepare(inspector, native, info, directory, meta, record_id, options, session, offline=not session)

    def _prepare(self, inspector, native, info, directory, meta, record_id, options, session, *, offline):
        if meta.get('visits') and (options.get('algorithm', meta['algorithm']) != meta['algorithm']
                or options.get('blend_radius_mm', 0) != meta.get('blend_radius_mm', 0)):
            raise ValueError('路径设置已更改，请重新生成预览')
        try:
            if not offline:
                result = native.request('teach_replay_prepare', {'options': options, 'directory': str(directory)},
                                        timeout=60, expected_session=session)
            else:
                core = info['resources'].get('core')
                probe = inspector.model_probe()
                if not core or not Path(core).is_file() or not probe:
                    raise ValueError('离线轨迹预览需要当前模型配置和 serial_arm_model_probe')
                self.process = subprocess.Popen(
                    [probe, '--config', str(core), '--teach-preview', str(directory),
                     '--teach-options', json.dumps(options, allow_nan=False)],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
                result = self._read(60)
            duration = result.get('duration_s')
            if (not result.get('plan_id') or not isinstance(duration, (float, int))
                    or not math.isfinite(duration) or duration < 0):
                raise ValueError('Core 未返回有效的轨迹计划和时长')
            self.plan_id, self.session, self.record_id = result['plan_id'], session, record_id
            return {**result, 'id': record_id, 'joint_names': meta['scope']['joints'],
                    'preview_context': 'offline' if offline else 'native'}
        except Exception:
            self.close()
            raise

    def sample(self, native, record_id, plan_id, time_s, session, *, executing=False, trace=False):
        if not executing and (not self.plan_id or (record_id, plan_id, session) != (self.record_id, self.plan_id, self.session)):
            raise ValueError('轨迹计划或设备连接已经改变，请重新生成预览')
        if not trace and (type(time_s) not in (int, float) or not math.isfinite(time_s) or time_s < 0):
            raise ValueError('轨迹预览时间无效')
        timeout = 15 if trace else 5
        if executing or self.process is None:
            query = {'trace': True} if trace else {'time_s': time_s}
            result = native.request('teach_replay_sample', {'plan_id': plan_id, **query}, timeout=timeout, expected_session=session)
        else:
            try:
                self.process.stdin.write('trace\n' if trace else format(float(time_s), '.17g') + '\n')
                self.process.stdin.flush()
                result = self._read(timeout)
            except Exception:
                self.close()
                raise
        if result.get('plan_id') != plan_id:
            raise ValueError('Core 返回的轨迹与所选计划不一致')
        return result


class ReplaySource:
    """A successful native load or capture, scoped to one device and Profile."""

    def __init__(self, context, status):
        self.identity = dict(context=context, loaded_id=status['loaded_id'], source_kind=status['source_kind'],
                             content_revision=status['content_revision'])
        self.paths = ()
        if self.identity['loaded_id']:
            self.paths = tuple(Path(status['directory']) / name for name in members(status))
        self.versions = file_versions(self.paths)

    def require(self, context, record_id, kind):
        if (context != self.identity['context'] or record_id != self.identity['loaded_id']
                or kind != self.identity['source_kind'] or self.versions != file_versions(self.paths)):
            raise ValueError('所选轨迹、内容版本或设备会话与已载入记录不一致，请重新载入')


def replay_options(kind, options):
    validate_rate(options, kind)
    options = dict(options)
    if kind == 'contact_first':
        action = options.pop('kind', None)
        if action not in ('cycle', 'withdraw'):
            raise ValueError('无效的几何回放类型')
        options['direction'] = 'contact_cycle' if action == 'cycle' else 'forward'
        if action == 'withdraw':
            options.update(cycles=1, endpoint_dwell_s=0)
    elif kind != 'general' or options.get('direction') not in ('forward', 'reverse', 'return', 'cycle'):
        raise ValueError('无效的示教回放方向')
    # Preserve numeric types and a stable mapping order across both IPC calls
    return json.loads(json.dumps(options, sort_keys=True, allow_nan=False))


class ReplayReview:
    """Only the bridge loop grants or revokes permission to submit this plan."""

    def __init__(self, session, source, options):
        self.source = source
        self.session = session
        self.cancelled = threading.Event()
        self.plan_id = None
        self.started = False
        self.finished = threading.Event()
        self.params = {**source.identity, 'request_id': uuid.uuid4().hex,
                       'options': replay_options(source.identity['source_kind'], options)}

    def prepare(self, native, joints):
        result = native.request('teach_replay_prepare', self.params, timeout=60,
                                cancel_event=self.cancelled, expected_session=self.session)
        if self.cancelled.is_set():
            raise ValueError('已撤销轨迹准备')
        if not result.get('plan_id') or not math.isfinite(result['duration_s']) or result['duration_s'] < 0:
            raise ValueError('Core 未返回有效的轨迹计划和时长')
        self.plan_id = result['plan_id']
        return {**result, 'id': self.params['loaded_id'], 'content_revision': self.params['content_revision'],
                'joint_names': joints, 'preview_context': 'native', 'execution': self.params['source_kind']}

    def confirm(self, native, params, authorize=None):
        options = {k: v for k, v in params.items() if k not in ('confirmed', 'plan_id', 'id', 'config')}
        options = replay_options(self.params['source_kind'], options)
        if (self.cancelled.is_set() or self.started or not self.plan_id or params.get('plan_id') != self.plan_id
                or params.get('confirmed') is not True or options != self.params['options']
                or native.status().get('replay_unknown')):
            raise ValueError('请核对当前会话和轨迹计划并重新确认')
        self.started = True
        deadline = time.monotonic_ns() + 8_000_000_000

        def start():
            try:
                if self.cancelled.is_set() or time.monotonic_ns() >= deadline:
                    raise ValueError('回放启动已撤销或过期')
                if authorize is not None:
                    authorize()
                return self._start(native, deadline)
            finally:
                self.finished.set()
        return start

    def _start(self, native, deadline):
        try:
            return native.request('teach_replay_play', {**self.params, 'plan_id': self.plan_id, 'confirmed': True,
                                  'deadline_ns': deadline}, timeout=8, cancel_event=self.cancelled,
                                  expected_session=self.session)
        except TimeoutError:
            # A status read on the same pipe follows the expired start, including
            # the case where the terminal accepted it but its response was lost.
            actual = native.request('teach_replay_status', {}, timeout=2, expected_session=self.session)
            if actual.get('plan_id') == self.plan_id:
                return actual
            raise ValueError('启动已过期，原生会话未执行本次计划')
