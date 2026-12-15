'use strict';

// Workspace directories prioritize the real task entry and use the existing tokens
const studioPages = {
    lifecycle: {label:['接入流程','Commissioning'], icon:'readiness', layout:'overview', section:true},
    profile_setup: {label:['参数配置','Parameters'], icon:'parameters', layout:'editor', section:true},
    models: {label:['模型与标定','Models & calibration'], icon:'model', layout:'directory', section:true},
    observation: {label:['观测与诊断','Observation & diagnostics'], icon:'diagnostics', layout:'directory', section:true},
    hardware: {label:['硬件与执行','Hardware & execution'], icon:'hardware', layout:'directory', section:true},
    motion: {label:['运动与控制','Motion & control'], icon:'workbench', layout:'directory', section:true},
    integration: {label:['上层集成','Integration'], icon:'adapter', layout:'directory', section:true},
    model: {label:['模型查看','Model viewer'], parent:'models', layout:'model'},
    kinematics: {label:['运动学与动力学','Kinematics & dynamics'], parent:'model', layout:'directory'},
    collision: {label:['场景干涉','Scene interference'], parent:'model', layout:'directory'},
    geometry: {label:['几何与定位','Geometry & positioning'], parent:'models', layout:'directory'},
    'geometry:fixed': {label:['固定点几何标定','Fixed-point calibration'], parent:'geometry', layout:'task'},
    'geometry:record': {label:['实验记录','Experiment record'], parent:'geometry:fixed', layout:'task', direct:true},
    'geometry:repeat': {label:['重复到位测试','Repeat positioning'], parent:'geometry', layout:'task'},
    'calibration:teaching': {label:['标定轨迹录制','Calibration path recording'], aliases:['标定数据采集','录制标定轨迹','Calibration data acquisition'], parent:'models', layout:'task'},
    'calibration:gravity': {label:['重力模型校正','Gravity model correction'], parent:'models', layout:'task'},
    'calibration:dynamics': {label:['完整动力学辨识','Full dynamics identification'], parent:'models', layout:'task'},
    'calibration:gravity_consistency': {label:['CSP 重力模型一致性检查','CSP gravity model consistency'], parent:'models', layout:'task'},
    'hardware:driver': {label:['驱动与总线','Drivers & buses'], parent:'hardware', layout:'editor'},
    'hardware:mapping': {label:['执行器与关节映射','Actuator & joint mapping'], parent:'hardware', layout:'editor'},
    diagnostics: {label:['通信与反馈检查','Communication & feedback'], parent:'hardware', layout:'monitor'},
    'workbench:control': {label:['关节运动','Joint motion'], parent:'motion', layout:'task'},
    'workbench:replay': {label:['示教与回放','Teach & replay'], parent:'motion', layout:'task'},
    resources: {label:['轨迹库','Trajectory library'], parent:'workbench:replay', layout:'directory'},
    'workbench:tuning': {label:['响应与交互','Response & interaction'], parent:'motion', layout:'task'},
    'calibration:gain': {label:['MIT 增益整定','MIT gain tuning'], parent:'motion', layout:'task'},
    'calibration:response': {label:['CSP 导纳响应验证','CSP admittance response validation'], parent:'motion', layout:'task'},
    'calibration:gravity_verify': {label:['MIT 重力补偿验证','MIT gravity compensation validation'], parent:'motion', layout:'task'},
    parking: {label:['停放与退出','Parking & exit'], parent:'motion', layout:'directory'},
    'workbench:monitor': {label:['实时状态','Live state'], parent:'observation', layout:'monitor'},
    'calibration:observation': {label:['外力估计','External force'], heading:['外力估计 · 校准与验证','External force · Calibration & validation'], parent:'observation', layout:'task'},
    curves: {label:['轨迹曲线','Trajectory curves'], parent:'observation', layout:'directory'},
    events: {label:['事件与故障','Events & faults'], parent:'observation', layout:'monitor'},
    native: {label:['原生调用','Native interfaces'], parent:'integration', layout:'directory'},
    rl: {label:['RL 适配','Robotics Library (RL)'], parent:'integration', layout:'directory'},
    'run:hardware': {label:['ROS2 接入','ROS2 integration'], parent:'integration', layout:'task'},
    'run:moveit': {label:['MoveIt 联调','MoveIt commissioning'], parent:'integration', layout:'task'},
    delivery: {label:['配置与结果交付','Configuration & results'], parent:'integration', layout:'directory'},
    'run:terminal': {label:['终端','Terminal'], parent:'native', layout:'task'},
    start: {label:['机械臂管理','Robot management']},
    library: {label:['机械臂管理','Robot management']},
    stations: {label:['机械臂组合','Robot groups'],parent:'library'},
    description: {label:['新建机械臂','New robot'],parent:'library'},
    settings: {label:['应用设置','Settings']},
    about: {label:['功能与版本','Features and versions'],parent:'settings',layout:'directory'},
};
function studioSections() {
    return Object.entries(studioPages).filter(([,page])=>page.section)
        .map(([route,page])=>[route,...page.label,page.icon,route]);
}
function studioRouteKey(page = state.page) {
    if(page==='studio_directory')return state.studioDirectory || 'models';
    if(page==='workbench')return 'workbench:'+state.workbenchTab;
    if(page==='geometry')return 'geometry:'+(state.geometryRecordId?'record':state.geometryTab);
    if(page==='hardware')return 'hardware:'+(state.studioHardwareSection||'driver');
    if(page==='run')return 'run:'+state.mode;
    if(page==='robot')return 'diagnostics';
    if(page==='calibration'){
        const gravity=state.calibrationEntry==='gravity_verify';
        return gravity&&studioControlPath()==='CSP'?'calibration:gravity_consistency':'calibration:'+state.calibrationEntry;
    }
    return page;
}
function studioControlPath() {
    return (workbenchConnected()?state.telemetry?.control_path:null) || state.readiness?.commissioning?.selected_path
        || state.capabilityProfile?.core?.control?.runtime?.control_path || state.profileEditor?.core?.control?.runtime?.control_path;
}
function studioPageLabel(route = studioRouteKey()) {
    const page=studioPages[route];
    return page?busyText(...page.label):route;
}
function studioAncestors(route = studioRouteKey()) {
    const parents=[];
    for(let parent=studioPages[route]?.parent;parent;parent=studioPages[parent]?.parent) parents.unshift(parent);
    return parents;
}
function studioSection() {
    const route=studioRouteKey(),section=studioAncestors(route)[0]||route;
    return studioPages[section]?.section?section:'';
}
function studioRouteButton(route, classes='button', label=studioPageLabel(route), accessibleLabel=label) {
    return `<button type="button" class="${classes}" data-studio-route="${route}" ${accessibleLabel===label?'':`aria-label="${esc(accessibleLabel)}"`} ${studioNavigationLocked(route)?'disabled':''}>${esc(label)}</button>`;
}
function studioParentButton(parent) {
    const label=busyText('返回上一级','Back to parent');
    return studioRouteButton(parent,'button studio-parent',label,`${label} · ${studioPageLabel(parent)}`);
}
function studioNavigationLocked(route) {
    if(route===studioRouteKey())return false;
    if(state.page==='calibration'&&route.startsWith('calibration:'))return modelCalibrationActive()||state.telemetry?.gravity_verification?.active;
    return state.page==='geometry'&&route.startsWith('geometry:')&&['recording','playing'].includes((state.telemetry?.teach_replay||state.teachRuntime)?.phase);
}
function studioNavigationHtml() {
    return workbenchNavigation.tree();
}
let studioRouteGeneration = 0;
function studioNavigate(route, options) {
    return withPageProgress(studioPageLabel(route),()=>changeStudioRoute(route,options));
}
async function changeStudioRoute(route, {record=null,prepareView=null}={}) {
    if(route==='run')route='integration';
    if(route==='geometry-fixed')route='geometry:fixed';
    const csp=studioControlPath()==='CSP';
    if(route==='calibration:gravity_verify'&&csp)route='calibration:gravity_consistency';
    if(route==='calibration:gravity_consistency'&&!csp)route='calibration:gravity_verify';
    if(route==='calibration:gain'&&csp||route==='calibration:response'&&!csp){
        toast(csp?busyText('增益整定使用 MIT 执行路径','Gain tuning requires the MIT path'):
            busyText('导纳响应验证使用 CSP 执行路径','Admittance response validation requires the CSP path'),true);
        return false;
    }
    if(!studioPages[route]||studioNavigationLocked(route))return false;
    if(route==='geometry:record'&&!record)return false;
    if(studioRouteKey()===route&&$('page')?.dataset.studioRoute===route&&route!=='geometry:record'){
        if(pendingNavigation){
            studioRouteGeneration++;
            await navigatePage(state.page,prepareView);
        } else if(prepareView){prepareView();render();}
        return true;
    }
    const generation=++studioRouteGeneration;
    if(route==='library'||route==='stations'){
        await refreshLibrary();
        if(generation!==studioRouteGeneration)return false;
    }
    if(route==='calibration:gain'){
        state.gainSources=null;
        state.gainSourceView=null;
    }
    if(route!=='calibration:teaching')state.gainCaptureIntent=null;
    const [prefix,subpage]=route.split(':');
    const target=studioPages[route];
    const page=target.layout==='directory'?'studio_directory':prefix;
    const previous={workbenchTab:state.workbenchTab,calibrationEntry:state.calibrationEntry,geometryTab:state.geometryTab,
        studioDirectory:state.studioDirectory,studioHardwareSection:state.studioHardwareSection,studioHardwareObject:state.studioHardwareObject,geometryRecordId:state.geometryRecordId,mode:state.mode};
    if(page==='studio_directory')state.studioDirectory=route;
    if(page==='workbench')state.workbenchTab=subpage;
    if(page==='calibration')state.calibrationEntry=subpage==='gravity_consistency'?'gravity_verify':subpage;
    if(page==='geometry'){
        const refresh=!!state.geometryRecordId||subpage!=='repeat';
        state.geometryRecordId=record;
        state.geometryTab=subpage==='record'?'fixed':subpage;
        if(refresh&&state.page===page){
            try{await refreshGeometryState();}
            catch(error){
                if(generation!==studioRouteGeneration)return false;
                Object.assign(state,previous);
                throw error;
            }
        }
    }
    if(page==='hardware'){
        state.studioHardwareSection=subpage;
        state.studioHardwareObject=subpage==='mapping'?state.studioMappingObject||'':state.studioDriverObject||'driver';
    }
    if(page==='run')state.mode=subpage;
    if(generation!==studioRouteGeneration)return false;
    if(page!==state.page||pendingNavigation)await navigatePage(page,prepareView);
    else {prepareView?.();render();}
    if(generation!==studioRouteGeneration)return false;
    if(state.page!==page){Object.assign(state,previous);return false;}
    if(route==='workbench:tuning'||route==='calibration:response')queueWorkbenchAdmittanceLoad();
    if(page==='workbench'&&subpage==='replay'){await refreshTeachTrajectories();if(state.page===page&&state.workbenchTab===subpage)render();}
    return true;
}
function studioSyncNavigation() {
    const route=studioRouteKey();
    workbenchNavigation.sync();
    const head=$('page')?.querySelector('.page-head .page-title');
    const title=studioPages[route]?.heading?busyText(...studioPages[route].heading):studioPageLabel();
    if(head && !['start','library','profile_setup'].includes(state.page))head.textContent=title;
    if($('page'))$('page').dataset.studioRoute=route;
    const parent=studioAncestors(route).at(-1),header=$('page')?.querySelector('.page-head');
    let actions=header?.querySelector('.page-head-actions');
    if(parent && header && !actions){actions=document.createElement('div');actions.className='page-head-actions';header.append(actions);}
    if(parent && actions && !actions.querySelector('.studio-parent,#description-home'))actions.insertAdjacentHTML('afterbegin',
        studioParentButton(parent));
    const returnContext=state.studioRouteReturn;
    if(returnContext?.to===route&&returnContext.profile===studioTaskViewKey('route')&&actions&&!actions.querySelector('[data-studio-route-return]')){
        actions.insertAdjacentHTML('afterbegin',`<button type="button" class="button" data-studio-route-return>${busyText('返回','Back to')} ${esc(studioPageLabel(returnContext.from))}</button>`);
    }
    document.title=title+' — SerialArm Studio';
}
function studioDirectoryPage() {
    const route=studioRouteKey();
    if(route==='resources'||route==='curves')return pageHead(studioPageLabel(),'')+studioContextWorkspaceHtml(workbenchTracks.html(route),route);
    if(route==='about')return pageHead(studioPageLabel(),'')+workbenchAbout();
    if(route==='integration')return pageHead(studioPageLabel(),'')+studioContextWorkspaceHtml(studioIntegrationOverview(),'directory');
    if(route==='collision')return pageHead(studioPageLabel(),'')+studioContextWorkspaceHtml(stationInspectionHtml(),route);
    if(route==='kinematics')return pageHead(studioPageLabel(),'')+studioContextWorkspaceHtml('<div class="wb-matrix"></div>',route);
    const children=workbenchNavigation.children(route).map(key=>[key,studioPages[key]]);
    const parent=studioAncestors(route).at(-1);
    const action=parent?studioParentButton(parent):'';
    const workspace=studioModelHardwareDirectoryHtml(route,children)
        || studioRuntimeDirectoryHtml(route,children) || studioIntegrationContent(route);
    if(workspace)return pageHead(studioPageLabel(),'',action)+studioContextWorkspaceHtml(workspace,'directory');
    const entries=children.map(([key])=>`<li>${studioRouteButton(key,'studio-directory-link')}${icon('arrow')}</li>`).join('');
    const list=entries?`<ul class="studio-directory-list">${entries}</ul>`:'';
    const content=studioDirectoryContent(route);
    return pageHead(studioPageLabel(),'',action)+`<section class="studio-directory">${content}${list}</section>`;
}
function studioDirectoryContent(route) {
    if(route==='parking'){
        return `<div class="workspace-actions">${setupActionHtml({page:'profile_setup',group:'shutdown'},busyText('停放配置','Parking parameters'))}<button type="button" class="button" data-studio-commissioning="parking_validation">${busyText('停放检查','Parking check')}</button></div><p class="hint">${busyText('使用机械臂操作区执行停放并失能','Use the robot controls to park and disable the arm')}</p>`;
    }
    return '';
}
function studioGeometryRecordsHtml(records) {
    if(!records?.length)return '';
    const rows=records.map(item=>{
        const date=Number.isFinite(item.created_at)?new Date(item.created_at*1000).toLocaleString(state.language,{dateStyle:'medium',timeStyle:'short'}):'';
        const title=item.purpose==='tcp'?busyText('TCP 位置标定','TCP position calibration'):busyText('固定点一致性检查','Fixed-point consistency');
        return `<li><button type="button" data-studio-geometry-record="${esc(item.id)}"><span><strong>${esc(title)}</strong><small>${esc(item.parent_frame)} ${esc(date)}</small></span>${icon('arrow')}</button></li>`;
    }).join('');
    return `<details id="geometry-saved-experiments" class="geometry-saved-experiments"><summary>${busyText('已保存实验','Saved experiments')} <small>${records.length}</small></summary><ul>${rows}</ul></details>`;
}
function studioContextWorkspaceHtml(content,kind) {
    return workspaceLayoutHtml(content,{context:kind});
}
async function studioReviewScope(scope) {
    await openSetupTarget({page:'profile_setup',field:scope[0]},{reviewScope:scope});
}
function bindStudioWorkspaces(){
    if(state.page!=='profile_setup')document.querySelectorAll('[data-profile-field]').forEach(field=>{field.addEventListener('focus',()=>{let path;try{path=JSON.parse(field.dataset.profileField);}catch{return;}const names=state.profileEditor?.joint_names||[],joint=path.find(part=>names.includes(part));if(joint){state.studioContextJoint=joint;modelView?.select?.(joint);}});});
    const chart=$('workbench-chart');
    if(chart&&state.page==='workbench'&&state.workbenchTab==='monitor'){
        chart.onpointermove=event=>{const data=chart.studioHistory;if(!data?.timed)return;const fraction=Math.max(0,Math.min(1,(event.clientX-chart.getBoundingClientRect().left-data.left)/(data.right-data.left)));state.studioObservedTime=data.times[0]+fraction*data.duration;studioDrawObservationChart();};
        chart.onkeydown=event=>{if(!['ArrowLeft','ArrowRight','End'].includes(event.key))return;const data=chart.studioHistory;if(!data?.timed)return;event.preventDefault();const current=Number.isFinite(state.studioObservedTime)?data.times.reduce((best,time,i)=>Math.abs(time-state.studioObservedTime)<Math.abs(data.times[best]-state.studioObservedTime)?i:best,0):data.times.length-1;state.studioObservedTime=event.key==='End'?null:data.times[Math.max(0,Math.min(data.times.length-1,current+(event.key==='ArrowRight'?1:-1)))];studioDrawObservationChart();};
    }
    document.querySelectorAll('[data-studio-hardware-object]').forEach(button=>button.onclick=()=>{for(const field of document.querySelectorAll('[data-profile-field]'))try{readProfileInput(field);}catch{}state.studioHardwareObject=button.dataset.studioHardwareObject;if(state.studioHardwareSection==='mapping')state.studioMappingObject=state.studioHardwareObject;else state.studioDriverObject=state.studioHardwareObject;render();});
    document.querySelectorAll('[data-studio-review-scope]').forEach(button=>button.onclick=()=>operation(async()=>{const scope=JSON.parse(button.dataset.studioReviewScope);await studioReviewScope(scope);}));
    studioSyncNavigation();
    if($('wb-scene-sample'))bindStationInspection();
    if(['resources','curves'].includes(studioRouteKey()))workbenchTracks.bind(studioRouteKey());
    if($('wb-edit-offline'))$('wb-edit-offline').onclick=()=>operation(async()=>{
        if(profileSelectionLocked())return;
        state.studioRouteReturn={from:studioRouteKey(),to:'model',profile:studioTaskViewKey('route'),view:capturePageView()};
        if(await studioNavigate('model')&&state.page==='model'&&!profileSelectionLocked())workbenchModel.editPose();
    });
    document.querySelectorAll('button[data-studio-route]:not(.tree-label,.crumb)').forEach(node=>node.onclick=()=>operation(async()=>{
        const from=studioRouteKey(),to=node.dataset.studioRoute;
        const crosslink=node.closest('.studio-page-body')&&!studioAncestors(from).includes(to)&&!studioAncestors(to).includes(from)&&from!==to;
        const context=crosslink?{from,to,profile:studioTaskViewKey('route'),view:capturePageView()}:null;
        state.studioRouteReturn=context;
        await studioNavigate(to);
    }));
    document.querySelectorAll('[data-studio-route-return]').forEach(node=>node.onclick=()=>operation(async()=>{
        const context=state.studioRouteReturn;
        if(!context)return;
        state.studioRouteReturn=null;
        if(await studioNavigate(context.from))restorePageView(context.view);
    }));
    document.querySelectorAll('[data-studio-commissioning]').forEach(node=>node.onclick=()=>operation(async()=>{
        if(await studioNavigate('lifecycle'))onboardingOpenTask(node.dataset.studioCommissioning);
    }));
    document.querySelectorAll('[data-studio-event]').forEach(node=>node.onclick=()=>selectStudioEvent(node.dataset.studioEvent));
    if($('studio-event-filter'))$('studio-event-filter').onchange=e=>{state.studioEventFilter=e.target.value;refreshStudioEvents();};
    if($('studio-observed-joint'))$('studio-observed-joint').onchange=e=>{state.studioObservedJoint=e.target.value;studioDrawObservationChart();};
    if($('studio-observed-signal'))$('studio-observed-signal').onchange=e=>{state.studioObservedSignal=e.target.value;studioDrawObservationChart();};
    if(state.page==='workbench'&&state.workbenchTab==='monitor')requestAnimationFrame(studioDrawObservationChart);
}
