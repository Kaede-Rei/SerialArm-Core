"""Named joint trajectories stored under the owning Profile .serialarm directory"""
from __future__ import annotations
from bisect import bisect_left
from contextlib import contextmanager
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import tempfile
import uuid
from xml.etree import ElementTree
import teach_record as record
import zipfile
from profiles import file_versions


def safe_profile(name):
    return hashlib.sha256(name.encode()).hexdigest()[:18]


class TrajectoryLibrary:
    def __init__(self, root):
        self.root = Path(root).resolve()
        self.legacy_root = self.root / '.install' / 'teach-replay'
        self._preview_cache = None
        self._preview_scope = None

    @staticmethod
    def _identity(scope):
        return {key: value for key, value in scope.items() if not key.startswith('_')}

    def folder(self, scope):
        home = scope.get('_storage_home')
        if not home or not Path(home).is_absolute():
            raise ValueError('无法确定当前 Profile 的存储位置')
        return Path(home).resolve() / '.serialarm' / 'teach-replay'

    @staticmethod
    def validate_name(name):
        if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80 or any(c in name for c in '\\/:*?"<>|\r\n\0'):
            raise ValueError('轨迹名称长度必须为 1 至 80 个字符且不能包含路径特殊字符')
        return name.strip()

    @classmethod
    def _slug(cls, name):
        name = cls.validate_name(name)
        value = re.sub(r'\s+', '-', name).strip('. -')[:60]
        if value in ('', '.', '..') or value.startswith('.'):
            raise ValueError('轨迹名称不能是隐藏目录或空目录')
        return value

    @classmethod
    @contextmanager
    def _staging(cls, base, name):
        base.mkdir(parents=True, exist_ok=True)
        stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        final=base/(cls._slug(name)+'-'+stamp)
        with tempfile.TemporaryDirectory(dir=base,prefix='.staging-') as dirname:
            work=Path(dirname)/'record'
            work.mkdir()
            yield work,final
            work.rename(final)

    @staticmethod
    def _write_meta(folder, meta):
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=folder, delete=False) as out:
            temp=Path(out.name)
            try:
                json.dump(meta,out,ensure_ascii=False,separators=(',', ':'),allow_nan=False)
            except Exception:
                temp.unlink(missing_ok=True)
                raise
        try:
            temp.replace(folder/'metadata.json')
        finally:
            temp.unlink(missing_ok=True)

    @staticmethod
    def scope(info, repository_root=None):
        core = info['resources']['core']
        import yaml
        from profile_storage import profile_home, scoped_profile
        conf = yaml.safe_load(Path(core).read_text())
        model = conf['model']
        urdf = (Path(core).parent / model['urdf_path']).resolve()
        if not urdf.is_file():
            raise ValueError('当前 URDF 不存在')
        hardware_path = Path(info['resources'].get('hardware', ''))
        hardware = yaml.safe_load(hardware_path.read_text()) if hardware_path.is_file() else {}
        calibration = conf.get('calibration') or {}
        mapping = {'calibration': calibration,
                   'hardware_plugin': info.get('hardware_plugin'),
                   'actuators': (hardware.get('damiao') or {}).get('actuators')}
        mapping_hash = hashlib.sha256(json.dumps(mapping, sort_keys=True, ensure_ascii=False, default=str).encode()).hexdigest()
        root = Path(repository_root).resolve() if repository_root is not None else Path(__file__).resolve().parents[3]
        joint_types={j.get('name'):j.get('type') for j in ElementTree.parse(urdf).getroot().findall('joint')}
        return dict(_urdf=str(urdf), _joint_units=['m' if joint_types.get(name)=='prismatic' else 'rad' for name in model['joint_names']],profile=info['profile'], joints=model['joint_names'],
                    urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),
                    mapping_sha256=mapping_hash,
                    base_frame=model['base_frame'], tool_frame=model['tool_frame'],
                    _storage_home=str(profile_home(info, root)), _scoped=scoped_profile(info))

    @staticmethod
    def validate_csv(path, joints):
        if (not isinstance(joints, list) or not joints or
                not all(isinstance(name, str) and name for name in joints) or len(set(joints)) != len(joints)):
            raise ValueError('轨迹缺少有效且唯一的关节名称')
        with Path(path).open(newline='', encoding='utf-8') as handle:
            reader = csv.reader(handle)
            dt = next(reader, None)
            if not dt or len(dt) != 2 or dt[0] != 'sample_dt':
                raise ValueError('轨迹缺少 sample_dt')
            interval = float(dt[1])
            if not math.isfinite(interval) or not .001 <= interval <= 1.0:
                raise ValueError('轨迹采样周期无效')
            if next(reader, None) != joints:
                raise ValueError('轨迹关节名称或顺序与当前机械臂不一致')
            count = 0
            start = end = None
            for row in reader:
                if not row or len(row) != len(joints):
                    raise ValueError('轨迹存在空行或缺失的关节列')
                values = [float(x) for x in row]
                if not all(math.isfinite(x) for x in values):
                    raise ValueError('轨迹包含非法数值')
                if start is None:
                    start = values
                end = values
                count += 1
                if count > 300000:
                    raise ValueError('轨迹样本数量超限')
        if count < 20:
            raise ValueError('有效轨迹需要至少 20 个采样点')
        return {'samples':count, 'duration_s':round((count-1)*interval,3), 'start':start,'end':end}

    def _roots(self, scope):
        if scope.get('_scoped'):
            return [self.folder(scope)]
        return [self.folder(scope), self.legacy_root / safe_profile(scope['profile'])]

    def preview_scope(self, info):
        # inspect_preview returns the same inspection until one of its inputs changes.
        if self._preview_scope is None or self._preview_scope[0] is not info:
            self._preview_scope = (info, self.scope(info, self.root))
        return self._preview_scope[1]

    @classmethod
    def compatibility(cls, scope, metadata):
        recorded = metadata.get('scope') or {}
        if recorded == cls._identity(scope):
            return {'compatible': True, 'model_preview_available': True, 'incompatibility_reason': ''}
        fields = [('joints', '关节名称或顺序'), ('mapping_sha256', '执行器映射'),
                  ('base_frame', '基坐标系'), ('tool_frame', '工具坐标系'), ('urdf_sha256', '模型')]
        changed = [label for key, label in fields if recorded.get(key) != scope.get(key)]
        # Positions are already expressed in joint coordinates. A changed
        # actuator mapping prevents execution but still permits FK on this model.
        model_matches = all(recorded.get(key) == scope.get(key)
                            for key in ('profile', 'joints', 'base_frame', 'tool_frame', 'urdf_sha256'))
        changes = '、'.join(changed or ['配置来源'])
        available = '可在模型中预览' if model_matches else '可查看和导出'
        return {'compatible': False, 'model_preview_available': model_matches,
                'incompatibility_reason': f'{changes}已变化，{available}，真机回放前需按当前配置重新采集'}

    def list(self, scope):
        found = []
        for base in self._roots(scope):
            if not base.is_dir():
                continue
            for meta_path in base.glob('*/metadata.json'):
                try:
                    data = json.loads(meta_path.read_text(encoding='utf-8'))
                    if not isinstance(data, dict) or not isinstance(data.get('scope'), dict):
                        continue
                    if data['scope'].get('profile') != scope['profile'] or not (meta_path.parent/record.DATA_FILES.get(data.get('input_type','teaching'),'')).is_file():
                        continue
                    found.append({**record.summary(data), **self.compatibility(scope, data), 'directory':str(meta_path.parent.resolve())})
                except (OSError, ValueError):
                    continue
        return sorted(found, key=lambda x: str(x.get('created_at', x.get('id',''))), reverse=True)

    def ensure(self, scope, record_id, *, require_compatible=True):
        if not isinstance(record_id,str) or not re.fullmatch(r'[0-9a-f]{32}',record_id):
            raise ValueError('轨迹 ID 无效')
        for base in self._roots(scope):
            if not base.is_dir():
                continue
            for path in base.glob('*/metadata.json'):
                try:
                    info = json.loads(path.read_text(encoding='utf-8'))
                except (OSError,ValueError):
                    continue
                if not isinstance(info, dict) or not isinstance(info.get('scope'), dict):
                    continue
                if info.get('id') == record_id and (info.get('scope') or {}).get('profile') == scope['profile']:
                    compatibility = self.compatibility(scope, info)
                    if require_compatible and not compatibility['compatible']:
                        raise ValueError(compatibility['incompatibility_reason'])
                    return path.parent, info
        raise ValueError('轨迹不存在，或来源与当前机械臂不匹配')

    def select(self, scope, record_id):
        folder, metadata = self.ensure(scope, record_id, require_compatible=False)
        joints = (metadata.get('scope') or {}).get('joints')
        if not isinstance(joints, list) or not joints or not all(isinstance(name, str) and name for name in joints):
            raise ValueError('轨迹缺少有效关节名称，请检查记录文件')
        record.update_summary(folder,metadata,check_hashes=True)
        return {**record.summary(metadata), **self.compatibility(scope,metadata), 'directory':str(folder)}

    def preview(self, scope, record_id, fraction=0.0, *, sample_limit=None):
        if sample_limit is not None and (type(sample_limit) is not int or not 2 <= sample_limit <= 512):
            raise ValueError('曲线采样上限必须为 2 到 512 之间的整数')
        if type(fraction) not in (int,float) or not math.isfinite(fraction) or not 0<=fraction<=1:
            raise ValueError('预览时间比例必须在 0 到 1 之间')
        key = (scope['_storage_home'], scope.get('_scoped'), scope['profile'], record_id)
        cached = self._preview_cache
        if cached is None or cached[0] != key or file_versions(cached[1]) != cached[2]:
            folder, meta = self.ensure(scope, record_id, require_compatible=False)
            paths = (*self._roots(scope), *(folder / name for name in record.members(meta)))
            versions = file_versions(paths)
            cached = (key, paths, versions, meta, record.data_rows(folder, meta))
            self._preview_cache = cached
        meta = cached[3]
        positions, times, interval, _valid = cached[4]
        if times:
            target=fraction*times[-1]; right=min(len(times)-1,bisect_left(times,target))
            i=right-1 if right and target-times[right-1]<times[right]-target else right
        else:i=round(fraction*(len(positions)-1))
        compatible=self.compatibility(scope,meta)
        result = {**record.summary(meta),**compatible,'joint_names':meta['scope']['joints'],'positions':positions[i],
                'sample_index':i,'time_s':times[i] if times else None,'duration_s':times[-1] if times else None,
                'sample_dt':interval}
        if sample_limit is not None:
            # Preserve endpoints and original time stamps, including irregular sampling
            count = min(len(positions), sample_limit)
            indices = [i * (len(positions) - 1) // (count - 1) for i in range(count)]
            result['series'] = [{'index': i, 'time': times[i] if times else None,
                                 'positions': positions[i]} for i in indices]
            result['samples'] = len(positions)
        return result

    def events(self, scope, record_id, first=0, limit=100):
        _,meta=self.ensure(scope,record_id,require_compatible=False)
        if type(first)!=int or first<0 or type(limit)!=int or not 1<=limit<=256:raise ValueError('事件分页参数无效')
        values=meta.get('events',[])
        return {'events':values[first:first+limit],'count':len(values),'content_revision':meta.get('content_revision')}

    def edit_events(self, scope, record_id, params):
        folder,meta=self.ensure(scope,record_id)
        if 'visits' in meta:
            raise ValueError('请在姿态组合中修改各点的停稳与驻留时间')
        if meta.get('content_revision')!=params.get('content_revision'):raise ValueError('轨迹版本已变化，请重新选择轨迹')
        if meta.get('format_version',1)==1:
            units=scope.get('_joint_units')
            if not units:raise ValueError('无法确定轨迹关节单位')
            meta.update(format_version=2,input_type='teaching',data_file='trajectory.csv',time_unit='s',
                        time_source='nominal',units=units,pause_policy='geometry',events=[])
        if 'pause_policy' in params:
            if meta.get('input_type')!='teaching' or params['pause_policy'] not in ('preserve','geometry'):
                raise ValueError('该输入不支持所选停顿策略')
            meta['pause_policy']=params['pause_policy']
        if 'pause_detection' in params:
            if not isinstance(params['pause_detection'],dict):raise ValueError('无效停顿检测设置')
            meta['pause_detection']=params['pause_detection']
        events=[e for e in meta.get('events',[]) if e.get('origin')!='pause_candidate']
        if params.get('delete_id'):
            if all(e['id']!=params['delete_id'] for e in events):raise ValueError('未找到人工标记')
            events=[e for e in events if e['id']!=params['delete_id']]
        if 'event' in params:
            new=params['event']
            if not isinstance(new,dict):raise ValueError('无效事件')
            events.append(dict(id=uuid.uuid4().hex,visit=max((e['visit'] for e in meta.get('events',[])),default=0)+1,
                               type=new.get('type'),first=new.get('first'),last=new.get('last'),duration_s=new.get('duration_s',0)))
        meta['events']=events
        record.update_summary(folder,meta,check_hashes=True,detect=True)
        self._write_meta(folder,meta)
        return {**record.summary(meta),'directory':str(folder)}

    def write_waypoints(self, folder, scope, name, draft):
        from model_calibration_source import matches_recorded_fingerprint
        if (not isinstance(draft, dict) or draft.get('joint_names') != scope['joints']
                or draft.get('base_frame') != scope['base_frame']
                or draft.get('tool_frame') != scope['tool_frame']
                or not matches_recorded_fingerprint(scope['_urdf'], draft.get('urdf_fingerprint'))):
            raise ValueError('组合姿态的模型、工具或关节顺序已变化，请重新选择')
        visits, algorithm = draft.get('visits'), draft.get('algorithm')
        radius = draft.get('blend_radius_mm', 0)
        events = record.composition_events(visits, algorithm, len(scope['joints']), radius)
        meta = dict(format_version=2, input_type='waypoints', time_source='untimed', data_file='waypoints.csv',
                    units=scope['_joint_units'], time_unit='s', kind='general', scope=self._identity(scope),
                    id=uuid.uuid4().hex, name=name, created_at=datetime.now().isoformat(timespec='seconds'),
                    algorithm=algorithm, visits=visits, events=events)
        if radius:
            meta['blend_radius_mm'] = radius
        with (folder/'waypoints.csv').open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(scope['joints'])
            writer.writerows(v['q'] for v in visits)
        record.update_summary(folder, meta)
        self._write_meta(folder, meta)
        return meta

    def save_waypoints(self, scope, name, draft):
        name = self.validate_name(name)
        with self._staging(self.folder(scope), name) as (folder, final):
            meta = self.write_waypoints(folder, scope, name, draft)
        return {**record.summary(meta), **self.compatibility(scope, meta), 'directory': str(final)}

    def save(self, scope, name, native, kind='general'):
        name=self.validate_name(name)
        if kind not in ('general','contact_first'):raise ValueError('未知轨迹用途')
        with self._staging(self.folder(scope),name) as (folder,final):
            path=folder/'metadata.json'
            native.request('teach_replay_save',{'path':str(folder/'trajectory.csv'),'manifest_path':str(path)},timeout=30)
            meta=json.loads(path.read_text()) if path.exists() else {}
            meta.update(id=uuid.uuid4().hex,name=name,scope=self._identity(scope),kind=kind,
                        created_at=datetime.now().isoformat(timespec='seconds'))
            if kind=='contact_first':
                meta['pause_policy']='geometry'
                meta['events']=[e for e in meta.get('events',[]) if e.get('origin')!='pause_candidate']
            record.update_summary(folder,meta,detect=True)
            self._write_meta(folder,meta)
        return {**record.summary(meta),'directory':str(final)}

    def load(self,scope,record_id,native,*,context='',source_kind='general'):
        folder,meta=self.ensure(scope,record_id)
        paths=tuple(folder/name for name in record.members(meta))
        versions=file_versions(paths)
        record.update_summary(folder,meta,check_hashes=True)
        revision=meta.get('content_revision') or record.digest(folder/'trajectory.csv')
        if source_kind=='contact_first' and meta.get('kind')!='contact_first':
            raise ValueError('该轨迹未标记为触点 B 到安全点 A 的轨迹')
        args={'path':str(folder/record.DATA_FILES[meta.get('input_type','teaching')]),
              'loaded_id':record_id,'content_revision':revision,'context':context,'source_kind':source_kind}
        if meta.get('format_version')==2:args['manifest_path']=str(folder/'metadata.json')
        status=native.request('teach_replay_load',args,timeout=30)
        if (versions!=file_versions(paths) or status.get('phase')!='ready' or status.get('loaded_id')!=record_id or
                status.get('content_revision')!=revision or status.get('source_kind')!=source_kind):
            raise ValueError('原生会话未确认当前轨迹版本，请更新 Terminal 并重新载入')
        return {**record.summary(meta),**status,'directory':str(folder)}

    def rename(self,scope,record_id,name):
        folder,meta=self.ensure(scope,record_id,require_compatible=False)
        name=self.validate_name(name)
        new_folder=folder
        if folder.parent.resolve()==self.folder(scope).resolve():
            old_stamp=re.search(r'(\d{8}-\d{6}-\d{6})(?:-[0-9]+)?$', folder.name)
            stamp=old_stamp.group(1) if old_stamp else datetime.now().strftime('%Y%m%d-%H%M%S-%f')
            target=folder.parent/(self._slug(name)+'-'+stamp)
            if target!=folder:
                if target.exists():raise ValueError('同名轨迹文件夹已存在')
                folder.rename(target);new_folder=target
        meta['name']=name
        self._write_meta(new_folder,meta)
        return {**record.summary(meta), **self.compatibility(scope,meta),'directory':str(new_folder)}

    def remove(self,scope,record_id):
        folder,_=self.ensure(scope,record_id,require_compatible=False)
        shutil.rmtree(folder)
        return {'removed':record_id}

    def export(self,scope,record_id,destination):
        folder,meta=self.ensure(scope,record_id,require_compatible=False)
        output=Path(destination).expanduser().resolve() if destination else self.folder(scope).parent/'exports'/'teach-replay'
        if destination and not output.is_dir():raise ValueError('请选择存在的导出目录')
        output.mkdir(parents=True,exist_ok=True)
        target=output/(self._slug(meta['name'])+'-'+meta['id']+'.zip')
        files=record.members(meta)
        for name in files:
            size=(folder/name).stat().st_size
            if size>record.ZIP_LIMIT:raise ValueError(f'{name} 大小 {size} 字节超过 30,000,000 字节归档限制，原始记录保留')
        with tempfile.NamedTemporaryFile(dir=output,delete=False) as out:tmp=Path(out.name)
        try:
            with zipfile.ZipFile(tmp,'w',compression=zipfile.ZIP_DEFLATED) as archive:
                for name in sorted(files):archive.write(folder/name,name)
            size=tmp.stat().st_size
            if size>record.ZIP_LIMIT:raise ValueError(f'ZIP 大小 {size} 字节超过 30,000,000 字节，原始记录保留')
            tmp.replace(target)
        finally:tmp.unlink(missing_ok=True)
        return {'path':str(target),'directory':str(output)}

    def import_file(self,scope,source):
        source=Path(source).expanduser().resolve()
        if not source.is_file() or source.stat().st_size>record.ZIP_LIMIT:raise ValueError('导入文件不存在或超过 30 MB')
        if source.suffix.lower()!='.zip':raise ValueError('仅支持导入 SerialArm-Core 轨迹 ZIP')
        with zipfile.ZipFile(source) as archive:
            infos=archive.infolist(); names={entry.filename for entry in infos}
            if len(infos)!=len(names) or 'metadata.json' not in names:raise ValueError('归档清单缺失或成员重复')
            for info in infos:
                if info.file_size>record.ZIP_LIMIT:raise ValueError(f'{info.filename} 大小 {info.file_size} 字节超过归档限制')
            raw=archive.read('metadata.json')
            if len(raw)>record.ZIP_LIMIT:raise ValueError('metadata.json 展开大小超限')
            meta=json.loads(raw)
            if not isinstance(meta,dict) or not isinstance(meta.get('scope'),dict) or names!=record.members(meta):
                raise ValueError('归档成员与版本或输入类型不匹配')
            if meta['scope'].get('profile')!=scope['profile']:raise ValueError('轨迹属于其他机械臂')
            name=self.validate_name(meta.get('name'))
            if meta.get('kind','general') not in ('general','contact_first'):raise ValueError('未知轨迹用途')
            if meta.get('format_version')==2 and self.compatibility(scope,meta)['compatible'] and scope.get('_joint_units') and meta.get('units')!=scope['_joint_units']:
                raise ValueError('轨迹单位与当前机械臂不符')
            with self._staging(self.folder(scope),name) as (folder,final):
                for filename in names-{'metadata.json'}:
                    with archive.open(filename) as f, (folder/filename).open('wb') as out:
                        size=0
                        while block:=f.read(262144):
                            size+=len(block)
                            if size>record.ZIP_LIMIT:raise ValueError(f'{filename} 展开大小超限')
                            out.write(block)
                        if size!=archive.getinfo(filename).file_size:raise ValueError(f'{filename} 展开长度不匹配')
                record.update_summary(folder,meta,check_hashes=True,detect=True)
                now=datetime.now().isoformat(timespec='seconds')
                meta.update(id=uuid.uuid4().hex,name=name,kind=meta.get('kind','general'),source_id=meta.get('source_id') or meta.get('id'),
                            created_at=meta.get('created_at') or now,imported_at=now)
                self._write_meta(folder,meta)
        return {**record.summary(meta), **self.compatibility(scope,meta),'directory':str(final)}
