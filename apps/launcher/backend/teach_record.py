"""Storage contract shared with serial_arm/trajectory/teach_record.hpp."""
from array import array
import csv
import hashlib
import json
import math
import struct
from pathlib import Path

MAX_ROWS = 300_000
ZIP_LIMIT = 30_000_000
DATA_FILES = {'teaching': 'trajectory.csv', 'waypoints': 'waypoints.csv', 'timed': 'timed.csv'}


def members(meta):
    version = meta.get('format_version', 1)
    if type(version) is not int or version not in (1, 2):
        raise ValueError('不支持的轨迹格式版本')
    result = {'metadata.json', 'trajectory.csv'}
    if version == 2:
        kind = meta.get('input_type')
        if kind not in DATA_FILES or meta.get('data_file') != DATA_FILES[kind]:
            raise ValueError('轨迹清单类型与数据文件不符')
        result = {'metadata.json', DATA_FILES[kind]}
        source = meta.get('time_source')
        if source not in {'teaching': ('observed', 'nominal'), 'waypoints': ('untimed',), 'timed': ('specified',)}[kind]:
            raise ValueError('输入类型与时间来源不匹配')
        if source == 'observed':
            if meta.get('timing_file') != 'timing.bin':
                raise ValueError('记录缺少 timing.bin')
            result.add('timing.bin')
        elif 'timing_file' in meta:
            raise ValueError('此类记录不接受 timing.bin')
    return result


def checked_events(events, count):
    if not isinstance(events, list):
        raise ValueError('事件必须为数组')
    ids, visits = set(), set()
    for index, e in enumerate(events):
        label = f'轨迹事件 {index}'
        if not isinstance(e, dict) or e.get('type') not in ('waypoint','stop','dwell','remove_pause'):
            raise ValueError(label+' 类型错误')
        kind, ident, visit = e['type'], e.get('id'), e.get('visit')
        if not isinstance(ident, str) or not ident or ident in ids or type(visit) is not int or visit < 1 or visit in visits:
            raise ValueError(label+' 标识或访问序号无效或重复')
        first, last = e.get('first'), e.get('last')
        if type(first) is not int or type(last) is not int or not 0 <= first <= last < count:
            raise ValueError(label+' 样本索引超界')
        if (kind in ('waypoint','stop') and first!=last) or (kind=='remove_pause' and first==last):
            raise ValueError(label+' 不符合点或区间事件契约')
        seconds=e.get('duration_s', 0)
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or (seconds<=0 if kind=='dwell' else seconds!=0):
            raise ValueError(label+' 驻留秒数无效')
        ids.add(ident);visits.add(visit)
    return sorted(events, key=lambda e: (e['first'],e['visit']))


def composition_events(visits, algorithm, axes, radius=0):
    """One ordered visit per waypoint, even for repeated poses."""
    if not isinstance(visits, list) or not 2 <= len(visits) <= MAX_ROWS:
        raise ValueError('请加入至少两个姿态')
    if algorithm not in ('stop', 'smooth'):
        parts = algorithm.split(':') if isinstance(algorithm, str) else []
        modes = {'ptp': ('stop',), 'lin': ('stop', 'smooth', 'blend'), 'circ': ('stop', 'smooth')}
        if (len(parts) != 3 or parts[1] not in modes.get(parts[0], ())
                or parts[2] not in ('quintic', 'scurve', 'trapezoid') or algorithm == 'ptp:stop:quintic'):
            raise ValueError('路径、过点方式与时间规划不匹配')
        if parts[0] == 'circ' and len(visits) % 2 == 0:
            raise ValueError('每段圆弧需要起点、途经点和终点，请再加一个姿态')
        if parts[0] != 'ptp' and len(visits) > 2049:
            raise ValueError('直线和圆弧组合最多支持 2049 个姿态')
    if (type(radius) not in (int, float) or not math.isfinite(radius)
            or (radius <= 0 if algorithm.startswith('lin:blend:') else radius != 0)):
        raise ValueError('仅圆角过渡需要半径，请填写大于 0 的毫米数')
    events = []
    for i, item in enumerate(visits):
        if not isinstance(item, dict):
            raise ValueError(f'姿态 {i+1} 数据无效')
        name, q = item.get('name'), item.get('q')
        stop, dwell = item.get('stop', False), item.get('dwell_s', 0)
        if (not isinstance(name, str) or not name.strip() or not isinstance(q, list) or len(q) != axes
                or not all(type(x) in (float, int) and math.isfinite(x) for x in q)
                or type(stop) is not bool or type(dwell) not in (float, int) or not math.isfinite(dwell) or dwell < 0):
            raise ValueError(f'姿态 {i+1} 名称、关节值或驻留时间无效')
        kind = 'dwell' if dwell else 'stop' if stop else 'waypoint'
        events.append(dict(id=item.get('id'), visit=i+1, first=i, last=i, type=kind, duration_s=dwell))
    if all(item['q'] == visits[0]['q'] for item in visits):
        raise ValueError('请加入至少两个不同的姿态')
    return checked_events(events, len(visits))


def digest(path):
    result=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(256*1024), b''):
            result.update(chunk)
    return result.hexdigest()


def read_timing(path, axes, count):
    row=struct.Struct('<QQB'+'q'*axes+f'{(axes+7)//8}s')
    if path.stat().st_size != 16+row.size*count:
        raise ValueError('timing.bin 行宽或长度与 CSV 不一致')
    times=array('d')
    valid=bytearray()
    with path.open('rb') as src:
        if struct.unpack('<8sII',src.read(16)) != (b'SATIME02',axes,count):
            raise ValueError('timing.bin 版本、轴数或行数不匹配')
        prev_t=prev_c=-1
        for i in range(count):
            ns,cycle,source,*axis=row.unpack(src.read(row.size))
            if ns<=prev_t or cycle<=prev_c or (i==0 and ns!=0) or not 0<source<=15:
                raise ValueError(f'timing.bin 样本 {i} 时间、周期或端点标识无效')
            mask=int.from_bytes(axis[-1],'little')
            if mask>>axes:raise ValueError(f'timing.bin 样本 {i} 有效位越界')
            if i:
                for j, stamp in enumerate(axis[:-1]):
                    if (mask & previous_mask & (1<<j)) and stamp<previous_axis[j]:
                        raise ValueError(f'timing.bin 样本 {i} 轴 {j} 反馈时间倒退')
            # A saturated cycle gap or retained feedback ends a stationarity interval.
            fresh=mask==(1<<axes)-1 and (i==0 or (cycle-prev_c<=4 and all(a>b for a,b in zip(axis[:-1],previous_axis))))
            valid.append(bool(fresh))
            previous_axis=axis[:-1];previous_mask=mask;prev_t,prev_c=ns,cycle;times.append(ns*1e-9)
    return times,valid


def data_rows(folder, meta):
    members(meta)
    kind=meta.get('input_type','teaching')
    names=(meta.get('scope') or {}).get('joints')
    if not isinstance(names,list) or not names or not all(isinstance(x,str) and x for x in names) or len(set(names))!=len(names):
        raise ValueError('轨迹关节名无效或重复')
    axes=len(names)
    if meta.get('format_version')==2:
        units=meta.get('units')
        if (not isinstance(units,list) or len(units)!=axes or any(x not in ('rad','m') for x in units)
                or meta.get('time_unit','s')!='s' or meta.get('pause_policy','geometry') not in ('geometry','preserve')):
            raise ValueError('轨迹单位或停顿策略无效')
    path=folder/DATA_FILES[kind];positions=[];times=array('d');dt=None
    with path.open(newline='',encoding='utf-8') as f:
        rows=csv.reader(f)
        if kind=='teaching':
            header=next(rows,None)
            if not header or len(header)!=2 or header[0]!='sample_dt':
                raise ValueError('轨迹缺少 sample_dt')
            dt=float(header[1])
            if not math.isfinite(dt) or not .001<=dt<=1.0:
                raise ValueError('轨迹 sample_dt 无效')
        header=next(rows,None)
        layouts=[names]
        if kind=='timed':
            q=['time_from_start_s',*names];v=q+['dq:'+n for n in names]
            layouts=[q,v,v+['ddq:'+n for n in names]]
        if header not in layouts:raise ValueError('轨迹关节名、顺序或导数列不符')
        for i,row in enumerate(rows):
            if i>=MAX_ROWS or len(row)!=len(header):raise ValueError(f'轨迹样本 {i} 列数或数量无效')
            try:values=[float(x) for x in row]
            except ValueError as e:raise ValueError(f'轨迹样本 {i} 不是数值') from e
            if not all(map(math.isfinite,values)):raise ValueError(f'轨迹样本 {i} 存在非有限数值')
            if kind=='timed':
                t=values[0]
                if (not times and t!=0) or (times and t<=times[-1]):raise ValueError(f'轨迹样本 {i} 的执行时间无效')
                times.append(t);q=values[1:1+axes]
            else:
                q=values
                if dt is not None:times.append(dt*i)
            positions.append(q)
    if len(positions)<(20 if kind=='teaching' else 2):raise ValueError('轨迹采样点不足')
    if meta.get('time_source')=='observed':times,valid=read_timing(folder/'timing.bin',axes,len(positions))
    else:valid=bytearray([1])*len(positions)
    checked_events(meta.get('events',[]),len(positions))
    return positions,times,dt,valid


def pause_candidates(positions,times,valid,units,policy):
    """Without calibrated noise, suggest only exact plateaus on every axis."""
    if len(times)!=len(positions):return []
    axes=len(positions[0])
    noise=policy.get('stationary_noise', [0.0]*axes)
    seconds=policy.get('minimum_s',.25)
    if (not isinstance(noise,list) or len(noise)!=axes or any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in noise)
            or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<=0):
        raise ValueError('停顿检测噪声或持续时间无效')
    # Sum of all revolute excursions is a conservative upper bound on net tool rotation.
    rotation=policy.get('tool_angle_rad',0.)
    if type(rotation) not in (int,float) or not math.isfinite(rotation) or rotation<0:raise ValueError('停顿工具角容差无效')
    result=[];start=None;confirmed=False
    def finish(last):
        if start is not None and confirmed and last>start and times[last]-times[start]>=seconds:
            result.append((start,last,times[last]-times[start]))
    for i,q in enumerate(positions):
        if not valid[i]:
            finish(i-1);start=None;confirmed=False;continue
        if start is None:start=i;continue
        excursion=[abs(a-b) for a,b in zip(q,positions[start])]
        scale=2.0 if confirmed else 1.0
        if any(d>scale*t for d,t in zip(excursion,noise)) or sum(d for d,u in zip(excursion,units) if u=='rad')>scale*rotation:
            finish(i-1);start=i;confirmed=False
        elif times[i]-times[start]>=seconds:confirmed=True
    finish(len(positions)-1)
    return result


def update_summary(folder,meta, *, check_hashes=False, detect=False):
    files=members(meta)-{'metadata.json'}
    hashes={name:digest(folder/name) for name in sorted(files)}
    if check_hashes and meta.get('sha256') is not None and meta['sha256']!=hashes:raise ValueError('轨迹数据内容摘要不匹配')
    q,times,dt,valid=data_rows(folder,meta)
    if detect and meta.get('pause_policy')=='preserve' and meta.get('input_type')=='teaching':
        manual=[e for e in meta.get('events',[]) if e.get('origin')!='pause_candidate']
        visit=max((e['visit'] for e in manual),default=0)
        for a,b,duration in pause_candidates(q,times,valid,meta['units'],meta.get('pause_detection',{})):
            if any(e['type'] in ('dwell','remove_pause') and e['first']<=b and a<=e['last'] for e in manual):continue
            visit+=1
            manual.append(dict(id=f'candidate-{a}-{b}',type='dwell',first=a,last=b,visit=visit,duration_s=duration,origin='pause_candidate'))
        meta['events']=checked_events(manual,len(q))
    meta.update(samples=len(q),duration_s=round(times[-1],9) if times else None,start=q[0],end=q[-1])
    if meta.get('format_version')==2:
        meta['sha256']=hashes
        identity=[hashes,meta['input_type'],meta['units'],meta.get('pause_policy'),meta.get('events',[]),meta.get('pause_detection')]
        if 'visits' in meta:
            visits = meta['visits']
            if meta['input_type'] != 'waypoints' or meta.get('kind','general') != 'general':
                raise ValueError('姿态组合只能用于普通路点轨迹')
            events = composition_events(visits, meta.get('algorithm'), len(meta['units']), meta.get('blend_radius_mm', 0))
            if [item['q'] for item in visits] != q or events != meta.get('events'):
                raise ValueError('姿态组合与路点文件或驻留设置不一致')
            identity.extend([meta['algorithm'], visits])
            if meta.get('blend_radius_mm'):
                identity.append(meta['blend_radius_mm'])
        meta['content_revision']=hashlib.sha256(json.dumps(identity,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def summary(meta):
    edits = any(e.get('type') == 'remove_pause' or
                (e.get('type') == 'dwell' and e.get('origin') != 'pause_candidate' and e.get('last') != e.get('first'))
                for e in meta.get('events', []) if isinstance(e, dict))
    return {**{k:v for k,v in meta.items() if k not in ('events','timing','sha256','pause_detection')},
            'timing_edited':edits, 'event_count':len(meta.get('events',[])), 'time_source':meta.get('time_source','nominal')}
