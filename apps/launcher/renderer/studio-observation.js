'use strict';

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
function studioEventsContent() {
    const all=state.studioEvents||[],filter=state.studioEventFilter||'all',items=all.filter(item=>filter==='all'||(filter==='fault'?['error','fault'].includes(item.kind):!['error','fault'].includes(item.kind)));
    const selected=items.find(item=>item.id===state.studioEventId)||items[0];
    return `<header class="studio-task-heading"><div><h2>${busyText('当前工作区事件','Workspace events')}</h2><p class="hint">${busyText('记录本次打开工作区后的会话、状态变化与错误','Sessions, state changes and errors since this workspace was opened')}</p></div><label class="studio-field"><span>${busyText('筛选','Filter')}</span><select id="studio-event-filter"><option value="all" ${filter==='all'?'selected':''}>${busyText('全部事件','All events')}</option><option value="fault" ${filter==='fault'?'selected':''}>${busyText('故障与错误','Faults & errors')}</option><option value="state" ${filter==='state'?'selected':''}>${busyText('会话与状态','Sessions & state')}</option></select></label></header><div class="studio-record-layout"><div class="studio-record-list" aria-label="${busyText('事件列表','Event list')}">${items.length?items.map(item=>`<button type="button" class="studio-record-row ${selected?.id===item.id?'selected':''}" data-studio-event="${esc(item.id)}" aria-pressed="${selected?.id===item.id}"><span class="pill ${['fault','error'].includes(item.kind)?'error':''}">${esc(item.kind)}</span><strong>${esc(item.title)}</strong><time>${esc(new Date(item.time).toLocaleTimeString())}</time></button>`).join(''):`<div class="empty-state">${busyText('暂无匹配事件','No matching events')}</div>`}</div><section class="studio-record-detail">${selected?`<h3>${esc(selected.title)}</h3><p class="hint">${esc(new Date(selected.time).toLocaleString())}</p>${studioEventExplanation(selected)}<details><summary>${busyText('原始诊断','Raw diagnostics')}</summary><pre>${esc(JSON.stringify(selected.detail,null,2))}</pre></details>`:`<p class="hint">${busyText('事件发生后在这里查看完整详情','Event details will appear here')}</p>`}</section></div>`;
}
function studioEventsPage(){return pageHead(studioPageLabel(),'',workspaceSessionActionHtml())+`<div id="studio-events">${studioEventsContent()}</div>`;}
function refreshStudioEvents(){const host=$('studio-events');if(host){host.innerHTML=studioEventsContent();bindStudioWorkspaces();window.serialArmStudio?.enhanceSelects();}}
function studioObservationChartHtml(){
    const names=state.telemetry?.joint_names?.length?state.telemetry.joint_names:state.modelData?.native?.config?.joint_names||state.profileEditor?.joint_names||state.info?.joint_names||[];
    const selected=names.includes(state.studioObservedJoint)?state.studioObservedJoint:names[0]||'';
    state.studioObservedJoint=selected;
    return `<section class="workspace-section studio-observation-chart"><div class="studio-task-heading"><h3>${busyText('关节时序','Joint history')}</h3><div class="studio-observation-fields"><label><span>${busyText('对象','Joint')}</span><select id="studio-observed-joint">${names.map(name=>`<option ${name===selected?'selected':''}>${esc(name)}</option>`).join('')}</select></label><label><span>${busyText('信号','Signal')}</span><select id="studio-observed-signal">${[['pos','位置 / 参考','Position / reference'],['vel','速度','Velocity'],['tor','力矩 / 推力','Effort'],['residual_raw','模型残差','Model residual']].map(([key,zh,en])=>`<option value="${key}" ${(state.studioObservedSignal||'pos')===key?'selected':''}>${busyText(zh,en)}</option>`).join('')}</select></label></div></div><canvas id="workbench-chart" height="240" tabindex="0" aria-label="${busyText('关节历史曲线；左右方向键移动时间游标','Joint history; left and right arrows move the time cursor')}"></canvas><output id="studio-observation-value" class="studio-observation-value" aria-live="off"></output><p class="hint">${busyText('来自当前会话的有效反馈；灰线为位置参考，过期或缺失区间断开显示','Current-session feedback; grey line shows position reference, stale or missing intervals are gaps')}</p></section>`;
}
function studioDrawObservationChart(){
    const canvas=$('workbench-chart');if(!canvas||canvas.getBoundingClientRect().width<=0||document.hidden)return;
    const w=canvas.getBoundingClientRect().width,h=240,ratio=devicePixelRatio||1,ctx=canvas.getContext('2d');canvas.width=w*ratio;canvas.height=h*ratio;ctx.scale(ratio,ratio);
    const style=getComputedStyle(canvas),token=name=>style.getPropertyValue(name).trim();ctx.fillStyle=token('--viz-canvas');ctx.fillRect(0,0,w,h);ctx.font=`12px ${token('--studio-mono-font')||'sans-serif'}`;ctx.fillStyle=token('--viz-axis');
    const samples=state.telemetryHistory.slice(-300),names=state.telemetry?.joint_names||[],name=state.studioObservedJoint||names[0],signal=state.studioObservedSignal||'pos',unit=jointNativeUnits(name||'')[signal==='pos'?'position':signal==='vel'?'velocity':'effort'];
    const series=samples.map(sample=>{const i=sample.joint_names?.indexOf(name);return sample.valid===false||sample.feedback_age_ms>500||i<0?null:sample.joint?.[signal]?.[i];});
    const reference=signal==='pos'?samples.map(sample=>{const i=sample.joint_names?.indexOf(name);return sample.valid===false||sample.feedback_age_ms>500||i<0?null:sample.joint?.ref_pos?.[i];}):[];
    const values=[...series,...reference].filter(Number.isFinite);if(!values.length){ctx.fillText(busyText('等待有效反馈','Waiting for valid feedback'),12,24);return;}
    const min=Math.min(...values),max=Math.max(...values),padding=Math.max((max-min)*.12,.01),lo=min-padding,hi=max+padding,times=samples.map(sample=>Number(sample.monotonic_ns)/1e9),duration=times.at(-1)-times[0],timed=times.every(Number.isFinite)&&duration>0;
    const left=70,right=w-16,top=32,bottom=h-30,px=i=>left+(timed?(times[i]-times[0])/duration:i/Math.max(1,samples.length-1))*(right-left),py=v=>bottom-(v-lo)/(hi-lo)*(bottom-top);
    for(let i=0;i<5;i++){const value=lo+(hi-lo)*i/4,y=py(value);ctx.strokeStyle=token('--viz-grid');ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillStyle=token('--viz-axis');ctx.fillText(value.toFixed(3),4,y+4);}
    const line=(data,color)=>{ctx.beginPath();let open=false;data.forEach((v,i)=>{if(!Number.isFinite(v)){open=false;return;}if(open)ctx.lineTo(px(i),py(v));else ctx.moveTo(px(i),py(v));open=true;});ctx.strokeStyle=color;ctx.lineWidth=1.8;ctx.stroke();};
    line(reference,token('--viz-axis'));line(series,token('--brand-solid'));ctx.fillStyle=token('--viz-axis');ctx.fillText(`${name} · ${signal} / ${unit}`,12,18);ctx.fillText(timed?`0 — ${duration.toFixed(2)} s`:`1 — ${samples.length} ${busyText('样本','samples')}`,left,h-8);
    const chosen=Number.isFinite(state.studioObservedTime)&&timed?times.reduce((best,time,i)=>Math.abs(time-state.studioObservedTime)<Math.abs(times[best]-state.studioObservedTime)?i:best,0):samples.length-1;
    const x=px(chosen);ctx.strokeStyle=token('--viz-axis');ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(x,top);ctx.lineTo(x,bottom);ctx.stroke();ctx.setLineDash([]);
    canvas.studioHistory={times,timed,left,right,duration};
    const output=$('studio-observation-value');if(output)output.textContent=`${name} · ${timed?(times[chosen]-times[0]).toFixed(3)+' s':'#'+(chosen+1)} · ${Number.isFinite(series[chosen])?series[chosen].toFixed(5):'—'} ${unit}${signal==='pos'?' · '+busyText('参考','Reference')+' '+(Number.isFinite(reference[chosen])?reference[chosen].toFixed(5):'—')+' '+unit:''}`;
}
