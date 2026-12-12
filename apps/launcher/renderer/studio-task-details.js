'use strict';

const studioTaskViewState = new Map();
const studioTaskStages = {
    'geometry-fixed': [
        ['setup','实验设置','Experiment setup'],['training','训练采样','Training poses'],
        ['fit','候选求解','Fit candidate'],['validation','独立验证','Independent validation'],['result','结果与采用','Results & adoption'],
    ],
    'geometry-repeat': [
        ['setup','测试设置与轨迹','Test setup & trajectory'],['capture','执行与采集','Run & capture'],['result','结果与记录','Results & records'],
    ],
    gravity: [
        ['setup','设置与采集','Setup & acquisition'],['fit','候选求解','Fit candidate'],
        ['validation','独立验证','Independent validation'],['result','采用','Adoption'],
    ],
    dynamics: [
        ['data','数据准备与采集','Data preparation & acquisition'],['fit','拟合','Fit'],
        ['validation','独立轨迹验证','Independent trajectory validation'],['result','结果与采用','Results & adoption'],
    ],
    'dynamics-static': [
        ['data','已有数据','Saved data'],['fit','辨识设置','Fit settings'],['result','审核与导出','Review & export'],
    ],
    gain: [
        ['setup','条件与设置','Conditions & setup'],['run','整定执行','Tuning run'],
        ['measurement','用途测量','Use-specific measurements'],['result','结果与应用','Results & application'],
    ],
    response: [
        ['setup','设置','Setup'],['capture','退让与释放记录','Yield & release recording'],
        ['analysis','分析','Analysis'],['result','验证结果','Validation result'],
    ],
    observation: [
        ['setup','校准设置与采集','Calibration setup & acquisition'],['fit','参数结果','Parameter results'],
        ['validation','独立验证','Independent validation'],['result','保存验收','Save acceptance'],
    ],
};
function studioTaskViewKey(tool, record='draft') {
    return JSON.stringify([...profileWorkspaceIdentity(),tool,record]);
}
function studioStageViewKey(tool,record) {
    return studioTaskViewKey(tool,record||'draft');
}
function studioPivotGuide(fixed) {
    const fan=[-54,-35,-16,3,22,41,60];
    const tips=fan.map((a,i)=>`<g transform="rotate(${a})" opacity="${i===2?1:.24}"><path d="M0 -97 V-22 L0 -3"/><rect x="-6" y="-108" width="12" height="45" rx="1" fill="var(--surface)"/><path d="M-5 -81 H5 M-5 -75 H5 M-4 -62 V-54 H4 V-62"/></g>`).join('');
    const count = x => Number.isFinite(x) ? x.toFixed(3)+' mm' : '—';
    const stats = [
        [busyText('训练姿态','Training poses'), fixed.train || 0],
        [busyText('验证姿态','Validation poses'), fixed.validation || 0],
        [busyText('训练 RMS','Training RMS'), count(fixed.candidate?.training_rms_mm)],
        [busyText('独立 RMS','Validation RMS'), count(fixed.report?.rms_mm)],
    ];
    return `<section class="pivot-guide">
        <h3>${busyText('固定点残差','Fixed-point residuals')}</h3>
        <div class="pivot-illustration">
            <svg viewBox="0 0 300 175" width="300" height="175" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.5"><g transform="translate(150,130)">
                <g stroke="var(--line)" stroke-width="1"><path d="M-123 0 H123 M0 -125V29" stroke-dasharray="3 4"/><ellipse rx="88" ry="20"/><ellipse rx="48" ry="11"/></g>
                <path d="M-99 -66A119 119 0 0 1 100 -65" stroke-dasharray="3 5" stroke="var(--muted)" stroke-opacity=".55"/>
                ${tips}<circle r="4" fill="var(--brand-foreground)" stroke="var(--surface)"/>
            </g></svg>
            <p class="hint">${busyText('改变工具朝向，保持针尖位置不变','Keep the tip fixed while changing the tool orientation')}</p>
        </div>
        <dl>${stats.map(([label,value])=>`<div><dt>${label}</dt><dd>${esc(value)}</dd></div>`).join('')}</dl>
    </section>`;
}
function studioTaskStagesHtml(tool, record, panels, initial) {
    const stages=studioTaskStages[tool],identity=studioStageViewKey(tool,record);
    const selected=studioTaskViewState.get(identity)?.stage||initial||stages[0][0];
    const id=stage=>'task-stage-'+tool+'-'+stage;
    return `<div class="task-stage-host" data-task-view="${esc(identity)}">
        <div class="task-stage-layout">
            <nav class="task-stage-navigation" aria-label="${busyText('任务阶段','Task stages')}">${stages.map(([key,zh,en])=>
                `<button type="button" class="task-stage-button ${key===selected?'selected':''}" id="${id(key)}-button" data-task-stage="${key}" aria-controls="${id(key)}" ${key===selected?'aria-current="step"':''}>${busyText(zh,en)}</button>`).join('')}</nav>
            ${tool==='geometry-fixed'?studioPivotGuide(state.geometryState||{}):''}
            <div class="task-stage-content">${stages.map(([key])=>
                `<section class="task-stage-panel" id="${id(key)}" data-task-panel="${key}" aria-labelledby="${id(key)}-button" ${key===selected?'':'hidden'}>
                    ${panels[key]||''}
                </section>`).join('')}</div>
        </div>
    </div>`;
}
function studioTaskScroll(host) {
    const body=host.closest('.studio-page-body'),main=host.closest('.content');
    return body&&getComputedStyle(body).overflowY==='auto'?body:main;
}
function bindStudioTaskStages(root) {
    root.querySelectorAll('[data-task-view]').forEach(host=>{
        if(host.dataset.taskBound)return;
        host.dataset.taskBound='true';
        const identity=host.dataset.taskView,stageView=studioTaskViewState.get(identity)||{scroll:{}};
        const buttons=[...host.querySelectorAll('[data-task-stage]')],panels=[...host.querySelectorAll('[data-task-panel]')];
        const content=host.querySelector('.task-stage-content');
        const initial=buttons.find(button=>button.getAttribute('aria-current')==='step')?.dataset.taskStage;
        stageView.stage=initial;
        studioTaskViewState.set(identity,stageView);
        window.serialArmStudio?.finishContentChange(content,identity+':'+initial);
        const scroll=studioTaskScroll(host),show=button=>{
            const key=button.dataset.taskStage;
            if(stageView.stage===key)return;
            if(scroll)stageView.scroll[stageView.stage]=scroll.scrollTop;
            const motionKey=identity+':'+key;
            window.serialArmStudio?.prepareContentChange(content,motionKey);
            stageView.stage=key;
            panels.forEach(panel=>panel.hidden=panel.dataset.taskPanel!==key);
            buttons.forEach(item=>{
                const active=item===button;
                item.classList.toggle('selected',active);
                if(active)item.setAttribute('aria-current','step');else item.removeAttribute('aria-current');
            });
            if(scroll)scroll.scrollTop=stageView.scroll[key]??Math.min(scroll.scrollTop,Math.max(0,scroll.scrollTop+host.getBoundingClientRect().top-scroll.getBoundingClientRect().top));
            window.serialArmStudio?.finishContentChange(content,motionKey);
            drawWorkbenchChart();
            drawResponseChart();
            modelView?.resize();
        };
        buttons.forEach(button=>button.onclick=()=>show(button));
        if(scroll&&stageView.scroll[initial]!=null)requestAnimationFrame(()=>{
            if(host.isConnected&&stageView.stage===initial)scroll.scrollTop=stageView.scroll[initial];
        });
    });
}
function studioRememberTaskScroll(root=$('page')) {
    root?.querySelectorAll('[data-task-view]').forEach(host=>{
        const view=studioTaskViewState.get(host.dataset.taskView),scroll=studioTaskScroll(host);
        if(view&&scroll&&!host.closest('[hidden]'))view.scroll[view.stage]=scroll.scrollTop;
    });
}
function bindStudioTeachDetails(root) {
    const panel=root.querySelector('.teach-replay-panel');if(!panel||panel.dataset.taskDetailsReady)return;
    panel.dataset.taskDetailsReady='true';
    const sections=[...panel.querySelectorAll(':scope > .workspace-section')];if(sections.length!==3)return;
    const [recording,library,playback]=sections, selected=activeTrajectoryRecord();
    const heading=document.createElement('div');heading.className='task-record-heading';
    const back=document.createElement('button');back.type='button';back.className='button';back.textContent=busyText('返回轨迹列表','Back to trajectories');
    const title=document.createElement('h3');title.textContent=selected?.name||busyText('记录详情','Record details');heading.append(back,title);
    const detail=document.createElement('section');detail.className='teach-record-detail';
    const list=library.querySelector('.teach-trajectory-list'), timeline=library.querySelector('.teach-timeline');
    const selectedPath=selected?.directory && timeline?.previousElementSibling?.matches('.teach-storage-location')?timeline.previousElementSibling:null;
    const detailActions=document.createElement('div');detailActions.className='workspace-actions';
    for(const id of ['teach-export','teach-rename','teach-delete']){const action=library.querySelector(`#${id}`);if(action)detailActions.append(action);}
    detail.append(heading);if(selectedPath)detail.append(selectedPath);detail.append(detailActions);detail.append(playback);panel.append(detail);
    const preview=document.createElement('section');preview.className='teach-record-preview';
    const previewTitle=document.createElement('h3');previewTitle.textContent=selected?.name||busyText('轨迹预览','Trajectory preview');preview.append(previewTitle);
    const previewInfo=document.createElement('p');previewInfo.className='hint';previewInfo.textContent=selected?`${Number(selected.duration_s).toFixed(1)} s · ${selected.samples} ${busyText('点','samples')}`:busyText('选择轨迹可离线预览，连接工作台后可载入回放','Select a trajectory to preview it offline, then connect the workspace to load it for playback');preview.append(previewInfo);
    if(selected || list.querySelector('[data-teach-select]')){
        const split=document.createElement('div');split.className='teach-record-browser';list.before(split);split.append(list,preview);
    }
    const identity=studioTaskViewKey('teach-detail'), selectionKey=identity+':selected';
    if(selected&&studioTaskViewState.get(selectionKey)!==selected.id)studioTaskViewState.set(identity,false);
    studioTaskViewState.set(selectionKey,selected?.id||'');
    const showDetail=show=>{
        const key=identity+':'+(show?selected?.id:'list');
        window.serialArmStudio?.prepareContentChange(panel,key);
        library.hidden=show;
        detail.hidden=!show;
        recording.hidden=show;
        if(timeline)(show?detail:preview).insertBefore(timeline,show?playback:preview.querySelector('button'));
        studioTaskViewState.set(identity,show);
        window.serialArmStudio?.finishContentChange(panel,key);
    };
    back.onclick=()=>{showDetail(false);list?.querySelector('.selected')?.focus({preventScroll:true});};
    if(selected){
        const open=document.createElement('button');open.type='button';open.className='button';open.textContent=busyText('打开所选记录详情','Open selected record');open.onclick=()=>showDetail(true);preview.append(open);
    }
    root.querySelectorAll('[data-teach-select]').forEach(button=>button.addEventListener('click',()=>studioTaskViewState.set(identity,false)));
    showDetail(!!selected&&(studioTaskViewState.get(identity)??false));
    if(selected&&timeline)refreshTeachTimeline();
}
function bindStudioCalibrationRecords(root) {
    const panel=root.querySelector('#calibration-task-panel'),history=panel?.querySelector(':scope > .calibration-tool-history');
    if(!panel||!history||history.dataset.taskRecordReady)return;
    history.dataset.taskRecordReady='true';
    const kind=state.calibrationEntry,identity=studioTaskViewKey(`records-${kind}`),toolbar=document.createElement('div');toolbar.className='task-record-toolbar';
    const open=document.createElement('button');open.type='button';open.className='button';
    open.textContent=busyText('浏览任务记录','Browse task records');
    const back=document.createElement('button');back.type='button';back.className='button';back.textContent=busyText('返回当前任务','Back to current task');
    const context=document.createElement('div');context.className='task-record-active-context';
    const selected=state.calibrationToolSelected[kind];
    if(selected){const label=document.createElement('span');label.className='hint';label.textContent=busyText('当前记录　','Current record　')+(selected.task_id||studioFileName(selected.directory||''));context.append(label);}
    toolbar.append(open,back,context);panel.prepend(toolbar);
    const candidates=history.querySelector(':scope > .candidate-rounds');if(candidates)panel.append(candidates);
    const taskNodes=[...panel.children].filter(node=>node!==toolbar&&node!==history);
    const priorHidden=new Map(taskNodes.map(node=>[node,node.hidden]));
    const setView=records=>{
        const key=identity+':'+(records?'list':'task');
        window.serialArmStudio?.prepareContentChange(panel,key);
        studioTaskViewState.set(identity,records);history.hidden=!records;open.hidden=records;back.hidden=!records;
        for(const node of taskNodes)node.hidden=records||priorHidden.get(node);
        window.serialArmStudio?.finishContentChange(panel,key);
    };
    open.onclick=()=>setView(true);back.onclick=()=>setView(false);
    history.querySelectorAll('[data-tool-select],[data-tool-load]').forEach(button=>button.addEventListener('click',()=>studioTaskViewState.set(identity,false)));
    setView(studioTaskViewState.get(identity)??false);
}
function studioGainMeasurementsHtml(candidate) {
    return `<dl class="studio-measurements">${Object.entries(gainCandidateGroups(candidate)).map(([key,value])=>{
        const status=gainCandidatePurposeAvailable(candidate,key)?busyText('测量完成','Measured'):busyText('测量待完成','Measurement incomplete');
        const samples=value.native_validation?.metrics?.length||value.drag_validation?.samples;
        return `<div><dt>${esc(gainPurposeLabel(key))}</dt><dd>${esc(status)}${samples?`　${samples} ${busyText('项记录','records')}`:''}</dd></div>`;
    }).join('')}</dl>`;
}
function studioGainDraftChanges(candidate = state.calibrationToolSelected.gain?.gain_candidate) {
    const editor=state.profileEditor,purposes=selectedGainPurposes(candidate),names=editor?.core?.model?.joint_names || editor?.joint_names || [];
    if(!editor)throw Error(busyText('请先加载当前机械臂的参数','Load the current robot configuration first'));
    if(!gainCandidateDeployable(candidate,purposes))throw Error(busyText('请选择已完成测量的增益用途','Select measured gain uses'));
    if(purposes.some(key=>!['rigid','compliant','drag'].includes(key)))throw Error(busyText('请选择刚性、柔性或拖拽用途','Select rigid, compliant or drag gains'));
    if(JSON.stringify(candidate.joint_names)!==JSON.stringify(names))throw Error(busyText('候选关节顺序与当前机械臂不一致','Candidate joint order differs from the current robot'));
    const currentFingerprint=state.modelData?.native?.config?.urdf_fingerprint;
    if(currentFingerprint&&candidate.urdf_fingerprint&&currentFingerprint!==candidate.urdf_fingerprint)throw Error(busyText('候选来自不同模型，请使用对应机械臂的标定记录','The candidate belongs to a different model; choose its matching robot'));
    const changes=[],groups=gainCandidateGroups(candidate);
    const add=(path,value)=>{if(typeof value==='number')validateProfileConstraint(path,value);changes.push({path,value});};
    for(const purpose of purposes){
        const value=groups[purpose];
        for(const term of ['kp','kd'])names.forEach((name,index)=>add(['core','control','controller',purpose,term,name],value.gains[term][index]));
        if(purpose==='rigid'){
            const hold=value.hold_compensation || {enabled:false};
            add(['core','control','hold_compensation','enabled'],hold.enabled);
            for(const key of ['integral_gain','max_torque','max_rate','contact_threshold','velocity_threshold','error_threshold']){
                const values=hold[key];if(values==null&&!hold.enabled)continue;
                if(!Array.isArray(values)||values.length!==names.length||values.some(number=>typeof number!=='number'||!Number.isFinite(number)))throw Error(busyText('候选缺少完整保持补偿参数：','Incomplete hold compensation: ')+key);
                names.forEach((name,index)=>add(['core','control','hold_compensation',key,name],values[index]));
            }
        }
    }
    return changes;
}
async function studioAdoptGainDraft({review = true} = {}) {
    const changes=studioGainDraftChanges();profileSavedValues();
    for(const {path,value} of changes){
        profileAssignPath(state.profileEditor,path,value);
        const id=path.join('.');delete state.profileRawInputs?.[id];delete state.profileFieldErrors?.[id];
    }
    state.profileDirty=profileChanges().length>0;state.profileSaveNotice=false;state.savePreview=null;
    const paths=changes.map(item=>item.path.join('.'));
    state.profileReviewSelection=profileChanges().filter(item=>paths.includes(item.id)).map(item=>item.id);
    if(review){await openSetupTarget({page:'profile_setup',group:'motion',field:changes[0]?.path.join('.')});if(state.page==='profile_setup')openProfileReview(paths);}
    return changes;
}
function bindStudioGainDraft(root) {
    const actions=root.querySelector('.gain-export-actions');if(!actions||actions.querySelector('[data-gain-adopt-draft]'))return;
    const button=document.createElement('button');button.type='button';button.className='button primary';button.dataset.gainAdoptDraft='true';button.textContent=busyText('采用所选用途到草稿','Adopt selected uses into draft');actions.prepend(button);
    const hint=document.createElement('p');hint.className='hint gain-draft-scope';hint.textContent=busyText('采用后进入参数改动审阅；保存默认值与临时应用到会话分别操作','Adoption opens parameter review; saving defaults and applying to this session are separate actions');actions.after(hint);
    const refresh=()=>{try{studioGainDraftChanges();button.disabled=false;button.title='';}catch(error){button.disabled=true;button.title=error.message;}};
    button.onclick=()=>operation(()=>studioAdoptGainDraft());
    root.querySelectorAll('[data-gain-candidate-purpose]').forEach(input=>input.addEventListener('change',refresh));refresh();
}
function bindStudioTaskDetails(root = document) {
    bindStudioTaskStages(root);
    bindStudioGainDraft(root);
    bindStudioTeachDetails(root);
    bindStudioCalibrationRecords(root);
}
