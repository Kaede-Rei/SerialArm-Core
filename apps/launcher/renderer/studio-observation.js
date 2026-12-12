'use strict';

const studioRuntimeEntries = {
    'workbench:control': ['workbench','编辑关节目标，预览姿态并执行整次运动','Edit joint targets, preview the pose and move'],
    'workbench:replay': ['folder','记录示教轨迹，预览端点并回放','Record trajectories, preview endpoints and play them back'],
    'workbench:tuning': ['moveit','查看响应曲线，调整交互参数并查阅记录','Inspect response curves, tune interaction and review recordings'],
    'calibration:gain': ['calibration','按用途整定增益并审阅测量结果','Tune gains by purpose and review measurements'],
    'calibration:response': ['calibration','记录受扰、退让和松手回位','Record disturbance, yielding and release return'],
    'calibration:gravity_verify': ['check','采集稳定姿态，验证重力补偿','Capture stable poses and verify gravity compensation'],
    parking: ['stop','设置停放目标与到位判定，查看验收记录','Set the parking target and arrival criteria, and review acceptance'],
    'workbench:monitor': ['moveit','查看关节时序、参考值与反馈','Inspect joint history, references and feedback'],
    'calibration:observation': ['calibration','拟合无接触残差，并用独立采样验证','Fit contact-free residuals and validate against independent samples'],
    events: ['diagnostics','按会话、状态和故障查看本次工作区事件','Browse workspace events by session, state and fault'],
};

function studioRuntimeEntryHtml(route, feature = false) {
    const [glyph, ...summary] = studioRuntimeEntries[route];
    return `<button type="button" data-studio-route="${route}" class="studio-directory-link studio-runtime-entry${feature?' studio-runtime-feature':''}" ${studioNavigationLocked(route)?'disabled':''}>
        <span class="studio-runtime-symbol">${icon(glyph)}</span><span class="studio-runtime-entry-text"><strong>${esc(studioPageLabel(route))}</strong><small>${busyText(...summary)}</small></span>${icon('arrow')}
    </button>`;
}

function studioRuntimeDirectoryHtml(route, children) {
    const available = children.map(([key])=>key);
    if (route === 'motion') {
        const tools = available.filter(key=>key.startsWith('calibration:') || key==='parking');
        return `<div class="studio-runtime-directory studio-motion-directory"><div class="studio-runtime-directory-grid">
            <section aria-labelledby="studio-motion-operation"><h2 id="studio-motion-operation">${busyText('操作与回放','Operate and replay')}</h2>
                ${studioRuntimeEntryHtml('workbench:control',true)}
                <div class="studio-runtime-entry-list">${['workbench:replay','workbench:tuning'].map(key=>studioRuntimeEntryHtml(key)).join('')}</div>
            </section>
            <section aria-labelledby="studio-motion-verification"><h2 id="studio-motion-verification">${busyText('整定、验证与停放','Tune, verify and park')}</h2>
                <div class="studio-runtime-entry-list">${tools.map(key=>studioRuntimeEntryHtml(key)).join('')}</div>
            </section>
        </div></div>`;
    }
    if (route === 'observation') {
        const others = available.filter(key=>key!=='workbench:monitor');
        return `<div class="studio-runtime-directory studio-observation-directory"><div class="studio-runtime-directory-grid">
            ${studioRuntimeEntryHtml('workbench:monitor',true)}
            <div class="studio-runtime-entry-list">${others.map(key=>studioRuntimeEntryHtml(key)).join('')}</div>
        </div></div>`;
    }
    if (route !== 'parking') return null;
    return `<section class="studio-runtime-directory studio-parking-directory" aria-labelledby="studio-parking-directory-title"><div class="studio-runtime-directory-grid">
        <header><span class="studio-runtime-symbol">${icon('stop')}</span><h2 id="studio-parking-directory-title">${busyText('停放设置与验收','Parking setup and acceptance')}</h2><p class="hint">${busyText('核对当前执行路径的停放参数，在机械臂操作区执行停放并失能','Review parking parameters for the current path, then park and disable from the robot controls')}</p></header>
        <div class="studio-parking-links">
            <div><strong>${busyText('目标与到位判定','Target and arrival criteria')}</strong>${setupActionHtml({page:'profile_setup',group:'shutdown'},busyText('停放配置','Parking parameters'))}</div>
            <div><strong>${busyText('试运行与验收记录','Trial and acceptance record')}</strong><button type="button" class="button" data-studio-commissioning="parking_validation">${busyText('停放检查','Parking check')}</button></div>
        </div>
    </div></section>`;
}

function studioRecordEvent(event) {
    const list=state.studioEvents ||= [];
    let kind=event.event,title='',detail=event;
    if(kind==='telemetry') {
        if(!workbenchConnected()||(event.session_id&&event.session_id!==state.session?.session_id))return;
        const current=event.data?.robot_state,prior=state.telemetry?.robot_state;
        if(!current||current===prior)return;
        kind=current==='FAULT'?'fault':'state';title=busyText('机械臂状态','Robot state')+` · ${current}`;detail={robot_state:current,previous:prior||null,session_id:event.session_id,...(current==='FAULT'?{fault:event.data?.fault||{code:event.data?.last_fault||'FAULT'},description:describeRuntimeFault(event.data)}:{})};
    } else if(kind==='session')title=busyText('会话','Session')+` · ${event.state}`;
    else if(kind==='error'){kind='error';title=String(event.error||busyText('后端错误','Backend error'));}
    else return;
    list.unshift({id:`${Date.now()}-${list.length}`,time:new Date().toISOString(),kind,title,detail});
    if(list.length>300)list.length=300;
    if(state.page==='events'&&event.event!=='session')refreshStudioEvents();
}
function studioEventExplanation(item) {
    const detail=item.detail||{},description=detail.description;
    const message=(typeof description==='string'?description:description?.message)||detail.error||detail.reason||detail.message||item.title;
    const impact=description?.advice||(item.kind==='session'?busyText('连接状态已更新；实时反馈以当前会话为准','Session state has changed; live feedback follows the current session'):item.kind==='state'?busyText('机械臂状态由原生控制会话上报','Robot state reported by the native control session'):busyText('查看连接诊断与当前反馈，按具体原因处理','Review connection diagnostics and current feedback for the reported cause'));
    return `<dl class="studio-event-facts"><dt>${busyText('发生了什么','What happened')}</dt><dd>${esc(localizedError(message))}</dd><dt>${busyText('影响与处理','Effect and action')}</dt><dd>${esc(impact)}</dd>${detail.fault?.joint_name?`<dt>${t('joint')}</dt><dd>${esc(detail.fault.joint_name)}</dd>`:''}</dl><div class="workspace-actions"><button class="button" data-studio-route="workbench:monitor">${busyText('查看当前观测','View current observation')}</button><button class="button" data-studio-route="diagnostics">${busyText('连接诊断','Connection diagnostics')}</button>${description?.action?setupActionHtml(description.action,busyText('查看相关配置','View related configuration')):''}</div>`;
}
function studioEventKindLabel(kind) {
    return busyText(...({fault:['故障','Fault'],error:['错误','Error'],state:['状态','State'],session:['会话','Session']}[kind] || [kind,kind]));
}
function studioEventDetailHtml(item) {
    return `<header><h3>${esc(item.title)}</h3><time datetime="${esc(item.time)}">${esc(new Date(item.time).toLocaleString())}</time></header>${studioEventExplanation(item)}
        <details><summary>${busyText('原始诊断','Raw diagnostics')}</summary><pre>${esc(JSON.stringify(item.detail,null,2))}</pre></details>`;
}
function studioEventsContent() {
    const all = state.studioEvents || [], filter = state.studioEventFilter || 'all';
    const items = all.filter(item=>filter==='all'||(filter==='fault'?['error','fault'].includes(item.kind):!['error','fault'].includes(item.kind)));
    const selected = items.find(item=>item.id===state.studioEventId) || items[0];
    const toolbar = `<header class="studio-task-heading studio-event-toolbar"><div><h2>${busyText('当前工作区事件','Workspace events')}</h2><p class="hint">${busyText('记录本次打开工作区后的会话、状态变化与错误','Sessions, state changes and errors since this workspace was opened')}</p></div>
        <label class="studio-field"><span>${busyText('筛选','Filter')}</span><select id="studio-event-filter"><option value="all" ${filter==='all'?'selected':''}>${busyText('全部事件','All events')}</option><option value="fault" ${filter==='fault'?'selected':''}>${busyText('故障与错误','Faults & errors')}</option><option value="state" ${filter==='state'?'selected':''}>${busyText('会话与状态','Sessions & state')}</option></select></label></header>`;
    if (!selected) return `${toolbar}<div class="studio-event-empty"><span class="studio-runtime-symbol">${icon('diagnostics')}</span><div><h3>${all.length?busyText('暂无匹配事件','No matching events'):busyText('暂无事件','No events yet')}</h3>${all.length?`<p>${busyText('切换筛选条件查看其他事件','Change the filter to see other events')}</p>`:''}</div></div>`;
    return `${toolbar}<div class="studio-record-layout"><nav class="studio-record-list" data-studio-subpage-nav="events" data-studio-nav-axis="vertical" aria-label="${busyText('事件列表','Event list')}">${items.map(item=>`<button type="button" class="studio-record-row${selected.id===item.id?' selected':''}" data-studio-event="${esc(item.id)}" aria-pressed="${selected.id===item.id}"><span class="pill ${['fault','error'].includes(item.kind)?'error':''}">${esc(studioEventKindLabel(item.kind))}</span><strong>${esc(item.title)}</strong><time datetime="${esc(item.time)}">${esc(new Date(item.time).toLocaleTimeString())}</time></button>`).join('')}</nav>
        <section class="studio-record-detail" data-studio-event-detail="${esc(selected.id)}">${studioEventDetailHtml(selected)}</section></div>`;
}
function studioEventsPage(){return pageHead(studioPageLabel(),'',workspaceSessionActionHtml())+`<div id="studio-events">${studioEventsContent()}</div>`;}
function refreshStudioEvents() {
    const host = $('studio-events');
    if (!host) return;
    const view = capturePageView(host);
    host.innerHTML = studioEventsContent();
    bindStudioWorkspaces();
    host.querySelectorAll('[data-setup-target]').forEach(button=>button.onclick=()=>operation(()=>openSetupTarget(JSON.parse(button.dataset.setupTarget))));
    window.serialArmStudio?.enhanceSelects();
    restorePageView(view,host);
}
function selectStudioEvent(id) {
    const item = state.studioEvents?.find(item=>item.id===id);
    const detail = document.querySelector('[data-studio-event-detail]');
    if (!item || !detail || detail.dataset.studioEventDetail===id) return;
    const previous = detail.dataset.studioEventDetail;
    window.serialArmStudio?.prepareContentChange(detail,id,previous);
    state.studioEventId = id;
    detail.dataset.studioEventDetail = id;
    detail.innerHTML = studioEventDetailHtml(item);
    document.querySelectorAll('[data-studio-event]').forEach(button=>{
        const active = button.dataset.studioEvent===id;
        button.classList.toggle('selected',active);
        button.setAttribute('aria-pressed',String(active));
    });
    bindStudioWorkspaces();
    detail.querySelectorAll('[data-setup-target]').forEach(button=>button.onclick=()=>operation(()=>openSetupTarget(JSON.parse(button.dataset.setupTarget))));
    window.serialArmStudio?.finishContentChange(detail,id);
}
function studioObservationChartHtml(){
    const names=state.telemetry?.joint_names?.length?state.telemetry.joint_names:state.modelData?.native?.config?.joint_names||state.profileEditor?.joint_names||state.info?.joint_names||[];
    const selected=names.includes(state.studioObservedJoint)?state.studioObservedJoint:names[0]||'';
    state.studioObservedJoint=selected;
    const signals=[['pos','位置 / 参考','Position / reference'],['vel','速度','Velocity'],['tor','力矩 / 推力','Effort'],['residual_raw','模型残差','Model residual']];
    const pause=busyText('暂停曲线','Pause chart');
    return `<section class="workspace-section studio-observation-chart">
        <div class="studio-observation-fields">
            <label><span>${busyText('关节','Joint')}</span><select id="studio-observed-joint">${names.map(name=>`<option ${name===selected?'selected':''}>${esc(name)}</option>`).join('')}</select></label>
            <label><span>${busyText('信号','Signal')}</span><select id="studio-observed-signal">${signals.map(([key,zh,en])=>`<option value="${key}" ${(state.studioObservedSignal||'pos')===key?'selected':''}>${busyText(zh,en)}</option>`).join('')}</select></label>
            <label><span>${busyText('窗口','Window')}</span><select id="studio-observed-window">${[5,10,30].map(n=>`<option value="${n}">${n} s</option>`).join('')}</select></label>
            <button type="button" class="button" id="studio-chart-pause" aria-pressed="false" disabled>${pause}</button>
            <button type="button" class="button" id="studio-chart-export" disabled>${busyText('导出 CSV','Export CSV')}</button>
        </div>
        <canvas id="workbench-chart" height="240" tabindex="0" aria-label="${busyText('关节历史曲线，左右方向键移动时间游标，End 回到最新帧','Joint history, use arrows to step or End for the newest frame')}"></canvas>
        <output id="studio-observation-value" class="studio-observation-value" aria-live="off"></output>
        <p class="hint">${busyText('曲线仅显示当前会话的有效反馈，虚线为位置参考，过期或缺失区间留空，暂停仅影响曲线','Only valid session feedback is plotted, dashed lines indicate position references, gaps indicate missing feedback and pause affects the plot only')}</p>
    </section>`;
}
let studioObservedCanvas = null;
const studioObservationResize = new ResizeObserver(()=>studioDrawObservationChart());

function studioBindObservation(canvas) {
    const pause=$('studio-chart-pause'),joint=$('studio-observed-joint');
    $('studio-observed-window').onchange=()=>{
        state.studioObservedTime=null;
        studioDrawObservationChart();
    };
    pause.onclick=()=>{
        canvas.pausedSamples=canvas.pausedSamples?null:state.telemetryHistory.slice();
        state.studioObservedTime=null;
        studioDrawObservationChart();
    };
    $('studio-chart-export').onclick=()=>{
        const plot=canvas.studioHistory;
        if (!plot) return;
        const {times,timed,series,reference,unit,signal}=plot;
        const value=n=>Number.isFinite(n)?n:'';
        const rows=series.map((v,i)=>[timed?times[i]-times[0]:i+1,value(v),...(reference.length?[value(reference[i])]:[])]);
        const headers=[timed?'elapsed_s':'sample',signal+'_'+unit,...(reference.length?['ref_pos_'+unit]:[])];
        const csv=[headers,...rows].map(row=>row.join(',')).join('\r\n');
        const a=document.createElement('a');
        a.href=URL.createObjectURL(new Blob(['\ufeff',csv],{type:'text/csv;charset=utf-8'}));
        a.download='J'+(joint.selectedIndex+1)+'-'+signal+'.csv';
        a.click();
        setTimeout(()=>URL.revokeObjectURL(a.href),1000);
    };
    joint.addEventListener('change',()=>window.serialArmReference?.select?.(joint.value));
    const body=$('monitor-joint-body');
    if (body) body.onclick=event=>{
        const row=event.target.closest('tr');
        if(!row || !Array.from(joint.options).some(option=>option.value===row.cells[0]?.textContent))return;
        joint.value=row.cells[0].textContent;
        joint.dispatchEvent(new Event('change',{bubbles:true}));
    };
}
function studioObservationFrame(canvas,sample) {
    if(canvas.referenceSample===sample)return;
    canvas.referenceSample=sample;
    const names=state.modelData?.native?.config?.joint_names;
    const q=names?.map(name=>sample?.joint?.pos?.[sample.joint_names?.indexOf(name)]);
    window.serialArmReference?.observe?.(q?.length && q.every(Number.isFinite)?q:null);
}
function studioDrawObservationChart(){
    const canvas = document.querySelector('.studio-observation-chart #workbench-chart');
    if (canvas !== studioObservedCanvas) {
        studioObservationResize.disconnect();
        studioObservedCanvas = canvas;
        if (canvas) {
            studioBindObservation(canvas);
            studioObservationResize.observe(canvas);
        }
    }
    const w = canvas?.clientWidth || 0;
    if (!w || document.hidden) return;
    const h=canvas.clientHeight||240,ratio=devicePixelRatio||1,ctx=canvas.getContext('2d');
    canvas.width=w*ratio;canvas.height=h*ratio;ctx.scale(ratio,ratio);
    const style=getComputedStyle(canvas),token=name=>style.getPropertyValue(name).trim();
    ctx.font=`12px ${token('--studio-mono-font')||'sans-serif'}`;
    ctx.fillStyle=token('--muted');

    if(canvas.sourceHistory!==state.telemetryHistory || canvas.epoch!==state.workbenchEpoch){
        if (state.studioObservedEpoch!==state.workbenchEpoch) state.studioObservedTime=null;
        state.studioObservedEpoch=state.workbenchEpoch;
        canvas.sourceHistory=state.telemetryHistory;
        canvas.epoch=state.workbenchEpoch;
        canvas.pausedSamples=null;
    }
    const source=canvas.pausedSamples||state.telemetryHistory;
    const seconds=Number($('studio-observed-window').value);
    const end=source.at(-1)?.monotonic_ns;
    const samples=Number.isFinite(end)?source.filter(s=>end-s.monotonic_ns<=seconds*1e9):source;
    const name=state.studioObservedJoint,signal=state.studioObservedSignal||'pos';
    const unit=jointNativeUnits(name||'')[signal==='pos'?'position':signal==='vel'?'velocity':'effort'];
    const read=(sample,key)=>{
        const i=sample.joint_names?.indexOf(name);
        if(sample.valid===false || sample.feedback_age_ms>500 || !(i>=0))return null;
        if(key==='residual_raw' && sample.observer_valid!==true)return null;
        return sample.joint?.[key]?.[i];
    };
    const series=samples.map(s=>read(s,signal));
    const reference=signal==='pos'?samples.map(s=>read(s,'ref_pos')):[];
    const output=$('studio-observation-value'),pause=$('studio-chart-pause');
    const values=[...series,...reference].filter(Number.isFinite);
    const paused=!!canvas.pausedSamples;
    if(pause.getAttribute('aria-pressed')!==String(paused)){
        pause.setAttribute('aria-pressed',String(paused));
        pause.textContent=paused?busyText('继续曲线','Resume chart'):busyText('暂停曲线','Pause chart');
    }
    pause.disabled=!paused&&!values.length;
    $('studio-chart-export').disabled=!values.length;
    for(const row of $('monitor-joint-body')?.rows||[])row.classList.toggle('observed',row.cells[0]?.textContent===name);
    if(!values.length){
        canvas.studioHistory=null;
        studioObservationFrame(canvas,null);
        output.textContent='';
        ctx.textAlign='center';
        ctx.fillText(busyText('等待有效反馈','Waiting for valid feedback'),w/2,h/2);
        return;
    }
    const min=Math.min(...values),max=Math.max(...values),padding=Math.max((max-min)*.12,.01),lo=min-padding,hi=max+padding;
    const times=samples.map(sample=>Number(sample.monotonic_ns)/1e9),duration=times.at(-1)-times[0],timed=duration>0&&times.every((t,i)=>Number.isFinite(t)&&(!i||t>=times[i-1]));
    const left=60,right=Math.max(left+1,w-26),top=14,bottom=h-30;
    const px=i=>left+(timed?(times[i]-times[0])/duration:i/Math.max(1,samples.length-1))*(right-left),py=v=>bottom-(v-lo)/(hi-lo)*(bottom-top);
    ctx.strokeStyle=token('--line');
    ctx.lineWidth=.75;
    ctx.beginPath();
    ctx.textAlign='right';
    for(let i=0;i<5;i++){
        const value=lo+(hi-lo)*i/4,y=py(value);
        ctx.moveTo(left,y);ctx.lineTo(right,y);
        ctx.fillText(value.toFixed(3),left-9,y+4,left-12);
    }
    ctx.textAlign='center';
    const divisions=Math.min(timed?4:Math.max(1,samples.length-1),Math.max(1,Math.floor((right-left)/90)));
    for(let i=0;i<=divisions;i++){
        const x=left+(right-left)*i/divisions;
        ctx.moveTo(x,top);ctx.lineTo(x,bottom);
        ctx.fillText(timed?(duration*i/divisions).toFixed(1)+'s':'#'+(1+Math.round((samples.length-1)*i/divisions)),x,h-9);
        if(samples.length===1)break;
    }
    ctx.stroke();
    const line=(data,color,width,dash)=>{
        ctx.beginPath();
        let open=false;
        data.forEach((v,i)=>{
            if(!Number.isFinite(v)){open=false;return;}
            if(open)ctx.lineTo(px(i),py(v));else ctx.moveTo(px(i),py(v));
            open=true;
        });
        ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();
    };
    line(reference,token('--muted'),1.3,[5,4]);
    line(series,token('--brand-foreground'),2,[]);
    // An expired cursor must never silently select a different historical pose
    if(timed && state.studioObservedTime<times[0])state.studioObservedTime=null;
    const selected=Number.isFinite(state.studioObservedTime)&&timed;
    const chosen=selected?times.reduce((best,time,i)=>Math.abs(time-state.studioObservedTime)<Math.abs(times[best]-state.studioObservedTime)?i:best,0):samples.length-1;
    const x=px(chosen);
    ctx.lineWidth=1;ctx.strokeStyle=token('--muted');ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,bottom);ctx.stroke();
    if(Number.isFinite(series[chosen])){
        ctx.fillStyle=token('--brand-foreground');
        ctx.beginPath();ctx.arc(x,py(series[chosen]),4,0,2*Math.PI);ctx.fill();
    }
    canvas.studioHistory={times,timed,left,right,duration,series,reference,signal,unit};
    studioObservationFrame(canvas,(selected||paused)&&Number.isFinite(series[chosen])?samples[chosen]:null);
    output.textContent=`${name} · ${timed?(times[chosen]-times[0]).toFixed(3)+' s':'#'+(chosen+1)} · ${Number.isFinite(series[chosen])?series[chosen].toFixed(5):'—'} ${unit}${signal==='pos'?' · '+busyText('参考','Reference')+' '+(Number.isFinite(reference[chosen])?reference[chosen].toFixed(5):'—')+' '+unit:''}`;
}
