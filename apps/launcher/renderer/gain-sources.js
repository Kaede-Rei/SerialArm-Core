'use strict';
// Selection and acquisition are separate from importing a trajectory into Core.
// Entry, file browsing and conversion never issue a motion command.
function gainSourceKey() {
    return JSON.stringify([profileWorkspaceIdentity(),profileLoadGeneration,state.profileEditor?.core_sha,state.workbenchEpoch]);
}
function gainNeedsSource(status,selected) {
    if ((status.phase && modelCalibrationActive(status)) || status.phase==='waiting_replay_confirmation' || state.calibrationRuntimeCandidates?.gain_applied) return false;
    return !!state.gainSourceView || (!selected && !(status.workflow_kind==='gain' && status.directory && status.task_id));
}
function gainSourceSummary(item) {
    const trajectory=item.trajectory || item, tx=busyText;
    return [trajectory.samples?trajectory.samples+tx(' 点',' samples'):'',
        Number.isFinite(trajectory.duration_s)?trajectory.duration_s.toFixed(2)+' s':'',
        item.has_candidate?tx('查看结果','Review results'):''].filter(Boolean).join(' · ');
}
function gainSourceReason(code) {
    const reasons={
        waypoints:['姿态组合没有实测时间，请按原路径重新采集','Waypoints have no measured timing, record a demonstration'],
        special:['专用轨迹无法用于增益标定','This trajectory has a different purpose'],
        unmeasured:['缺少实测时间，请重新采集','Missing measured timestamps, record again'],
        unverified:['缺少轨迹版本，请重新采集','Missing recording revision, record again'],
        mismatch:['模型或关节映射不匹配，请重新采集','Model or joint mapping differs, record again']
    };
    return code?busyText(...(reasons[code] || reasons.unverified)):'';
}
function gainSourcePanelHtml() {
    const tx=busyText, fromLibrary=state.gainSourceView==='library';
    const sources=state.gainSources?.key===gainSourceKey()?state.gainSources:null;
    const tasks=sources?.tasks || [], paths=sources?.paths || [], available=paths.filter(p=>!p.reason).length;
    const title=fromLibrary?tx('从轨迹库选择','Choose a recorded path'):
        tasks.length?tx('选择标定任务','Choose a calibration task'):tx('准备标定轨迹','Prepare a calibration path');
    const hint=fromLibrary?tx('使用原始采样点创建独立任务，保留原轨迹和停顿编辑','Use raw samples for a separate task, keeping the original path and edits'):
        tasks.length?tx('以下任务与当前模型和参数匹配，选择后可导入轨迹或查看结果','Choose a matching task to import its path or review results'):
        tx('增益标定需要一条实测轨迹，用于比较不同增益下的跟踪和到位表现','Use a measured path to compare tracking and settling across gains');
    const items=fromLibrary?paths:tasks;
    const rows=items.map((item,index)=>{
        const reason=gainSourceReason(item.reason), description=reason||gainSourceSummary(item);
        return `<button type="button" class="gain-source-row" data-gain-record="${index}" ${reason?'disabled':''}>
            <span>${esc(item.name || item.task_id)}</span><small>${esc(description)}</small>${reason?'':wbIcon('arrow-right')}</button>`;
    }).join('');
    const ready=sources && !sources.loading;
    const firstVisit=!fromLibrary&&!tasks.length;
    const canReturn=fromLibrary || state.calibrationToolSelected.gain || (workbenchConnected() && state.telemetry?.model_calibration?.workflow_kind==='gain' && state.telemetry.model_calibration.task_id);
    return `<section class="workspace-section calibration-standalone-card gain-preparation" id="gain-source-view" aria-busy="${!ready}">
        <div class="workspace-section-head"><h3>${title}</h3></div>
        <p class="hint">${hint}</p>
        ${!ready?`<p role="status">${tx('正在检查当前机械臂的轨迹和标定任务','Checking recordings and tasks')}</p>`:
            sources.error?`<p role="alert" class="workspace-error">${esc(sources.error)}</p>`:
            rows?`<div class="gain-source-list">${rows}</div>`:
            fromLibrary?`<p role="status">${tx('轨迹库暂无记录，可先采集标定轨迹','No paths yet, start a new recording')}</p>`:''}
        <div class="workspace-actions gain-source-actions">
            ${canReturn?
                `<button type="button" class="button" id="gain-source-back">${tx('返回','Back')}</button>`:''}
            <button type="button" id="gain-capture" class="button${(firstVisit||fromLibrary) && !available?' primary':''}">${tx('采集标定轨迹','Record a calibration path')}</button>
            ${!fromLibrary?`<button type="button" id="gain-library" class="button${firstVisit&&available?' primary':''}">${tx('从轨迹库选择','Trajectory library')}${available?' · '+available:''}</button>
                <button type="button" class="button" id="gain-folder">${tx('打开任务文件夹','Open task folder')}</button>`:''}
            <button type="button" class="button" id="gain-sources-refresh">${tx('刷新','Refresh')}</button>
        </div>
        ${firstVisit&&ready&&!sources.error?`<p class="hint">${available?
            tx('从轨迹库创建标定任务会保留原始示教文件','Creating a task keeps the original recording intact'):
            tx('保存采集轨迹后将自动返回这里','Saving a recording returns here')} </p>`:''}
    </section>${calibrationToolHistoryHtml('gain')}`;
}
async function loadGainSources() {
    const request={key:gainSourceKey(),loading:true};
    state.gainSources=request;
    try {
        const inventory=await api.request('gain_source_inventory',{config:state.config});
        Object.assign(request,inventory);
    } catch(error) {
        request.error=busyText('未能读取当前任务，请刷新或打开任务文件夹','Could not read tasks, refresh or open a task folder')+' · '+localizedError(error.message);
    }
    request.loading=false;
    if(state.gainSources===request && gainSourceKey()===request.key && $('gain-source-view') && !$('gain-source-view').hidden)render();
}
function gainSourceSelected(record) {
    state.gainSourceView=null;
    state.gainSources=null;
    state.gainCaptureIntent=null;
    studioTaskViewState.set(studioTaskViewKey('records-gain'),false);
    state.calibrationToolSelected.gain=record;
}
async function chooseGainSource(item,fromLibrary) {
    const context=profileRequestContext(), source=state.gainSources;
    const current=()=>source===state.gainSources && source?.key===gainSourceKey() && profileContextCurrent(context) && !!$('gain-source-view');
    if (!item || item.reason || !current())return;
    if (fromLibrary) {
        const tx=busyText;
        const approved=await safetyConfirmation(tx('创建增益标定任务','Create a gain calibration task'),
            item.name+' · '+gainSourceSummary(item),
            `<p>${tx('保留原轨迹，按当前模型核对原始采样点，标定时由控制器重新规划时间，不使用回放倍率和停顿编辑','The original stays intact, Core retimes the recorded positions without playback speed or pause edits')}</p>
             <p>${tx('只创建参考轨迹，导入和运动需另行确认','This creates a reference only, import and motion are separate steps')}</p>`,[],'general');
        if(!approved || !current())return;
    }
    await blockingOperation(busyText('正在核对标定轨迹','Checking the calibration path'),async()=>{
        const record=fromLibrary?await api.request('gain_source_create',{config:state.config,id:item.id,
            content_revision:item.content_revision,model:source.model,confirmed:true}):
            await api.request('calibration_tool_load',{kind:'gain',directory:item.directory});
        if(!current())return;
        if(!fromLibrary && record.task_id!==item.task_id)throw Error(busyText('任务已变化，请刷新后重新选择','Task changed, refresh the list'));
        if(fromLibrary)resetGainTaskList();
        await selectCalibrationToolRecord('gain',record);
    });
}
function resetGainTaskList(){
    state.calibrationToolRecords.gain=[];
    state.calibrationHistoryPages.gain={};
}
function gainCaptureActive(){
    return state.gainCaptureIntent?.profile===studioTaskViewKey('gain-capture');
}
function gainCaptureInstruction(status){
    const tx=busyText;
    if(!workbenchConnected())return tx('连接工作台并使能后可开始采集','Connect and activate the robot to record');
    if(status.phase==='teaching')return tx('完成拖拽后结束示教，再保存轨迹','Stop teaching after guiding the arm, then save the path');
    if(status.phase==='waiting_replay_confirmation')return tx('保存后将返回增益标定并选中本次轨迹','Saving returns to gain calibration with this path selected');
    return state.telemetry?.robot_state!=='ACTIVE'?tx('开始示教前请先使能机械臂','Activate the robot before recording'):
        tx('记录要验证的路径，保存后自动返回增益标定','Record the path you want to test, saving returns to gain calibration');
}
function gainCaptureHintHtml(status) {
    if(!gainCaptureActive())return '';
    return `<span class="gain-capture-hint">${busyText('用于增益标定','For gain calibration')} · <span id="gain-capture-instruction">${gainCaptureInstruction(status)}</span></span>`;
}
async function finishGainCapture(result, epoch) {
    const intent=state.gainCaptureIntent;
    if(!gainCaptureActive() || !intent.task || result?.task_id!==intent.task || !result.directory ||
        result.phase!=='complete' || result.workflow_kind!=='teaching' || state.calibrationEntry!=='teaching')return false;
    const record=await api.request('calibration_tool_load',{kind:'gain',directory:result.directory});
    if(epoch!==state.workbenchEpoch || state.gainCaptureIntent!==intent || !gainCaptureActive() ||
        state.page!=='calibration' || state.calibrationEntry!=='teaching')return false;
    if(record.task_id!==intent.task || !record.trajectory?.valid)throw Error(busyText('请从任务记录重新核对采集轨迹','Check the saved path in task records'));
    resetGainTaskList();
    gainSourceSelected(record);
    return studioNavigate('calibration:gain');
}
function gainChangeButtonHtml(){
    return `<button class="button" type="button" id="gain-change-source">${busyText('更换轨迹','Change path')}</button>`;
}
function gainSourceBarHtml(selected,actions,preparing,status) {
    const tx=busyText;
    // The loaded reference, not a more recently browsed record, owns the pending run.
    const running=status.phase==='waiting_replay_confirmation' || (status.phase && modelCalibrationActive(status));
    const identity=(running && status.source_task_id) || selected?.task_id || status.task_id || studioFileName(selected?.directory || '');
    const name=selected?.task_id===identity?selected.source_name:'';
    const title=preparing?selected.source_name || identity || tx('已选任务','Selected task'):name || tx('当前记录','Current record');
    const detail=preparing?gainSourceSummary(selected):identity;
    if(!identity && !preparing && !actions)return '';
    return `<div class="gain-source-bar">
        ${preparing||identity?`<div class="gain-source-name"><b>${esc(title)}</b><small>${esc(detail)}</small></div>`:''}
        <div class="workspace-actions gain-task-actions">${preparing?gainChangeButtonHtml():''}${actions}</div>
        ${preparing?'<p class="hint" id="gain-source-instruction"></p>':''}</div>`;
}
function refreshGainSourceHint(){
    const capture=$('gain-capture-instruction');
    if(capture){
        const message=gainCaptureInstruction(state.telemetry?.model_calibration || {});
        if(capture.textContent!==message)capture.textContent=message;
    }
    const hint=$('gain-source-instruction');
    if(!hint)return;
    const tx=busyText;
    const text=state.calibrationToolSelected.gain?.trajectory?.valid===false?tx('当前任务没有可导入的轨迹，请更换轨迹','No path to import, select another recording'):
        !workbenchConnected()?tx('连接工作台并使能机械臂后可导入轨迹','Connect and activate the robot to import the path'):
        state.telemetry?.robot_state!=='ACTIVE'?tx('使能机械臂后可导入轨迹','Activate the robot to import the path'):
        tx('导入只检查轨迹，核对起点后再确认标定','Import checks the path, confirm calibration after reviewing the starting pose');
    if(hint.textContent!==text)hint.textContent=text;
}
function bindGainSources() {
    const bind=(id,handler)=>{if($(id))$(id).onclick=()=>operation(handler);};
    const show=view=>{state.gainSourceView=view;render({resetScroll:true});};
    bind('gain-change-source',()=>{state.gainSources=null;show('tasks');});
    bind('gain-library',()=>show('library'));
    bind('gain-source-back',()=>show(state.gainSourceView==='library'?'tasks':null));
    bind('gain-sources-refresh',()=>{state.gainSources=null;render();});
    bind('gain-folder',()=>document.querySelector('[data-tool-load="gain"]')?.click());
    bind('gain-capture-back',()=>studioNavigate('calibration:gain'));
    bind('gain-capture',()=>studioNavigate('calibration:teaching',{prepareView:()=>{
        state.gainCaptureIntent={profile:studioTaskViewKey('gain-capture')};
        studioTaskViewState.set(studioTaskViewKey('records-teaching'),false);
    }}));
    const fromLibrary=state.gainSourceView==='library';
    const items=state.gainSources?.[fromLibrary?'paths':'tasks'];
    document.querySelectorAll('[data-gain-record]').forEach(button=>{
        const item=items?.[Number(button.dataset.gainRecord)];
        button.onclick=()=>operation(()=>chooseGainSource(item,fromLibrary));
    });
    if($('gain-source-view') && state.gainSources?.key!==gainSourceKey())loadGainSources();
    refreshGainSourceHint();
}
