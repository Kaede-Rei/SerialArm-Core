"""Read-only teach plan preview shared by the Studio timeline and comparison view."""
import json
import math
from pathlib import Path
import select
import subprocess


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

    def prepare(self, inspector, library, native, config, record_id, options, session, root):
        self.close()
        info = inspector.inspect(config)
        scope = library.scope(info, root)
        directory, meta = library.ensure(scope, record_id)
        if not isinstance(options, dict):
            raise ValueError('轨迹预览参数无效')
        try:
            if session:
                result = native.request('teach_replay_prepare', {**options, 'directory': str(directory)}, timeout=60)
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
                    'preview_context': 'native' if session else 'offline'}
        except Exception:
            self.close()
            raise

    def sample(self, native, record_id, plan_id, time_s, session):
        if not self.plan_id or (record_id, plan_id, session) != (self.record_id, self.plan_id, self.session):
            raise ValueError('轨迹计划或设备连接已经改变，请重新生成预览')
        if isinstance(time_s, bool) or not isinstance(time_s, (int, float)) or not math.isfinite(time_s) or time_s < 0:
            raise ValueError('轨迹预览时间无效')
        if session:
            result = native.request('teach_replay_sample', {'plan_id': plan_id, 'time_s': time_s}, timeout=5)
        else:
            try:
                self.process.stdin.write(format(float(time_s), '.17g') + '\n')
                self.process.stdin.flush()
                result = self._read(5)
            except Exception:
                self.close()
                raise
        if result.get('plan_id') != plan_id:
            raise ValueError('Core 返回的轨迹与所选计划不一致')
        return result
