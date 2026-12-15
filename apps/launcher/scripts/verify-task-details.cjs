/* Task stages, record details and scoped candidate-to-draft adoption.
 * DISPLAY=:1 node_modules/.bin/electron --no-sandbox scripts/verify-task-details.cjs
 * Uses the real offline URDF data and a deny-by-default API; no motors or files
 * are changed. Three.js rendering is covered by verify-model-lifecycle.cjs. */
const {app,BrowserWindow}=require('electron');
const fs=require('node:fs'),path=require('node:path');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const output='/tmp/serialarm-task-details-verification';
const fixture=buildFixture(path.join(output,'fixture'),{model:true});
app.setPath('userData',path.join(output,'electron-userdata'));
function setScene(scene,theme,language='zh-CN'){
 const data=window.studioUiData;
 if(window.studioFixtureRescue)graphicsState.effectiveMode='rescue';
 Object.assign(state,{page:['lifecycle-path','lifecycle-task','lifecycle-observation'].includes(scene)?'lifecycle':scene.startsWith('parameters-')?'profile_setup':scene.startsWith('calibration-')?'calibration':scene.startsWith('workbench-')?'workbench':scene,theme,language,config:{profile:data.editor.profile,profile_file:'/offline/robot_profiles.yaml',serial_port:'',baudrate:'',bus:'',resource_paths:''},info:structuredClone(data.info),profiles:[{name:data.editor.profile}],library:structuredClone(data.library),profileEditor:structuredClone(data.editor),capabilityProfile:structuredClone(data.editor),profileGroup:scene.split('-')[1]||'model',profileDirty:false,profileParkingPath:null,profileParkingKey:'',profileRawInputs:{},profileFieldErrors:{},readiness:{state:'configuring',checks:{},evidence:{},control_available:true},commissioningDrafts:{},commissioningResults:{},commissioningContext:null,onboarding:null,modelData:data.model?structuredClone(data.model):null,modelPositions:data.model?.native?.state?.positions?.slice()||[],modelSelection:data.model?.model?.links?.[0]?.name||'',telemetry:null,session:{state:'idle'},admittance:null,calibrationEntry:scene==='calibration-teaching'?'teaching':'gain',calibrationToolSelected:{teaching:null,gain:null,gravity:null,dynamics:null},calibrationRuntimeCandidates:{},modelCalibrationRecords:[],gainMode:'all',gainTuningMode:'quick',gainFinePurpose:'rigid',gainRequirements:{},teachTrajectories:[],geometryTrajectories:[],driverInspection:{plugin:'serial_arm_hardware_damiao',available:true,drivers:[{plugin:'serial_arm_hardware_damiao',available:true,label:'达妙 / Damiao'}]}});
 if(scene==='calibration-result')state.calibrationToolSelected.gain={directory:'/offline/calibration-result',gain_candidate:structuredClone(data.candidate)};
 state.modelCalibrationOffline=null;state.idimReport=null;
 if(scene.startsWith('calibration-'))state.telemetry={joint_names:data.editor.joint_names,model_calibration:{workflow_kind:'gain',phase:scene==='calibration-result'?'complete':'idle',task_id:scene==='calibration-result'?data.candidate.task_id:'',gain_budget_source_duration_s:25,gain_target_budget_s:300,gain_time_budget_s:375,gain_elapsed_s:scene==='calibration-result'?239:0,gain_remaining_s:375}};
 if(['calibration-gravity','calibration-dynamics'].includes(scene)){
  state.calibrationEntry=scene.split('-')[1];state.session={state:'running',mode:'workbench'};
  state.telemetry.robot_state='INACTIVE';state.telemetry.valid=false;
  state.telemetry.model_calibration={phase:'idle',workflow_kind:state.calibrationEntry,gravity_result:{first_moments:[{link:'fixture-link',first_moment:[0,0,0]}]}};
  state.idimReport={physical_pass:true};
 }
 if(scene==='start'||scene==='library')state.config.profile='';
 if(['lifecycle','lifecycle-path','lifecycle-task','lifecycle-observation'].includes(scene)){
  state.page='lifecycle';state.config={...state.config,...data.commissioning.config};state.readiness=structuredClone(data.commissioning.MIT);
  state.profileEditor=structuredClone(data.commissioning.editor);state.capabilityProfile=structuredClone(data.commissioning.editor);
  if(scene==='lifecycle-observation'){state.readiness=structuredClone(data.commissioning.CSP);state.profileEditor=structuredClone(data.commissioning.editorCSP);state.capabilityProfile=structuredClone(data.commissioning.editorCSP);}
 }
 if(['calibration-observation','calibration-response'].includes(scene)){state.calibrationEntry=scene.split('-')[1];state.profileEditor.core.control.runtime.control_path='CSP';state.capabilityProfile.core.control.runtime.control_path='CSP';}
 if(scene==='workbench'||scene.startsWith('workbench-')){state.workbenchTab=scene.split('-')[1]||'control';state.controlSettingsOpen=false;}
 if(data.receipt){state.readiness.gain_initialization=structuredClone(data.receipt);state.config.profile=data.receiptLabel;}
 renderedPage='';renderedPageViewKey='';shell();
 if(scene==='lifecycle-observation')onboardingOpenTask('observation_validation','CSP');
 if(scene==='lifecycle-task')onboardingOpenTask('model_connection','MIT');
 if(scene==='lifecycle-path')onboardingOpenTask('observation_validation','CSP');
 if(scene.startsWith('parameters-shutdown-')){const path=scene.endsWith('csp')?'CSP':'MIT';state.profileParkingPath=path;if(scene.endsWith('disabled'))state.profileEditor.core.shutdown.paths[path].enabled=false;render();}
 if(scene==='parameters-csp'){state.profileEditor.core.control.runtime.control_path='CSP';state.profileGroup='motion';render();}
 if(scene==='parameters-motion')document.querySelector('[data-gain-purpose="RIGID"]').open=true;
}
app.whenReady().then(async()=>{
 fs.mkdirSync(output,{recursive:true});
 const win=new BrowserWindow({width:1440,height:900,show:false,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false}});
 const deadline=setTimeout(()=>{console.error('Task-detail fixture timed out');app.exit(1);},45000);
 win.webContents.on('render-process-gone',(_event,details)=>{console.error(details);app.exit(1);});
 await win.loadFile(fixture.index);
 await win.webContents.executeJavaScript(`(async()=>{await document.fonts.ready;await new Promise(resolve=>setTimeout(resolve,200));term?.dispose();term=null;fit=null;window.Terminal=undefined;window.studioFixtureRescue=true;window.studioFixtureSetScene=${setScene};})()`);
 const checks=await win.webContents.executeJavaScript(`(async()=>{
 const checks=[],assert=(condition,message)=>{if(!condition)throw Error(message);checks.push(message);};
 window.studioFixtureSetScene('model','light');
 state.modelSelection=state.modelData.model.links.find(link=>link.inertial)?.name;render();
 assert(document.querySelectorAll('.inspector-inertia-matrix td').length>=9,'Model inertia uses a structured 3×3 matrix');
 assert(document.querySelectorAll('.inspector-vector > div').length>=6,'XYZ and RPY have individual axis rows');
 window.studioFixtureSetScene('geometry','light');
 const geometry=document.querySelector('#geometry-task-panel');
 assert(geometry.querySelectorAll('.task-stage-button').length===5,'Fixed point has five task stages');
 const rms=document.getElementById('geometry-rms');
 geometry.querySelectorAll('.task-stage-button')[3].click();
 assert(rms.getClientRects().length>0,'Independent-validation controls appear in validation stage');
 await new Promise(resolve=>setTimeout(resolve,650));
 const stageNav=geometry.querySelector('.task-stage-navigation'),stageIndicator=stageNav.querySelector(':scope > .studio-segment-indicator'),stageActive=stageNav.querySelector('.task-stage-button.selected');
 assert(stageIndicator&&Math.abs(stageIndicator.getBoundingClientRect().top-stageActive.getBoundingClientRect().top)<2,'Spring indicator reaches the selected task stage, not a false aria-current stage');
 rms.value='4.2';geometry.querySelectorAll('.task-stage-button')[0].click();geometry.querySelectorAll('.task-stage-button')[3].click();
 assert(document.getElementById('geometry-rms')===rms&&rms.value==='4.2','Stage switching preserves the actual input node and draft');
 const geometryIds=[...geometry.querySelectorAll('[id]')].map(node=>node.id);assert(new Set(geometryIds).size===geometryIds.length,'Geometry stages never duplicate command or field IDs');
 state.geometryTab='repeat';render();
 assert(document.querySelectorAll('#geometry-task-panel .task-stage-button').length===3,'Repeatability uses teaching, saved path and validation stages');
 const guide=document.querySelector('.repeat-guide'),start=document.querySelector('[data-stage-next=capture]');
 assert(guide?.getClientRects().length>0&&start,'Repeat setup shows the contact cycle and a direct link to acquisition');
 start.click();
 const cycles=document.getElementById('geometry-cycles');
 assert(!guide.getClientRects().length&&cycles.getClientRects().length>0,'Acquisition uses the full task column');
 cycles.value='7';cycles.dispatchEvent(new Event('change',{bubbles:true}));
 document.querySelector('#geometry-task-panel [data-task-stage=setup]').click();
 assert(document.querySelector('.repeat-guide dd').textContent==='7'&&state.geometryCycles===7,'Cycle summary follows the validated acquisition setting');
 window.studioFixtureSetScene('calibration-teaching','light');
 const capture=document.querySelector('.calibration-capture');
 assert(capture.querySelector('[data-studio-route="calibration:gain"]')&&capture.querySelector('[data-studio-route="calibration:gravity"]')&&!capture.querySelector('[data-studio-route="calibration:dynamics"]')&&!capture.querySelector('dd'),'Idle acquisition links to calibration tools without placeholder samples');
 const loaded=document.createElement('div');
 loaded.innerHTML=studioCalibrationCaptureHtml({trajectory:{valid:true,samples:51,duration_s:1.25,sample_dt_s:.025}});
 assert([...loaded.querySelectorAll('dd')].map(node=>node.textContent).join('|')==='51|1.25 s|25 ms','Acquisition summary uses the selected record and converts sample time to milliseconds');
 window.studioFixtureSetScene('calibration-gravity','light');
 state.telemetry.model_calibration={phase:'cancelled',workflow_kind:'gain',directory:'/unrelated',task_id:'prior-gain'};
 render(); updateModelCalibrationLive();
 assert($('model-calibration-phase').textContent==='未启动'&&!document.querySelector('.model-calibration-card').textContent.includes('prior-gain'),'An unrelated gain outcome never appears on the gravity page');
 assert($('model-calibration-teach-start').closest('[data-task-panel=setup]')&&$('model-cal-pose-budget').closest('[data-task-panel=setup]')&&!document.querySelector('.calibration-results-card'),'Only acquisition owns demonstration and sampling settings');
 const gravityPage=document.querySelector('.model-calibration-card');
 for(const stage of ['fit','validation','result']){
  gravityPage.querySelector('[data-task-stage='+stage+']').click();
  const next=gravityPage.querySelector('[data-task-panel]:not([hidden]) [data-stage-next=setup]');
  assert(next?.getClientRects().length>0,'No gravity result sends the operator back to measurements from '+stage);
  next.click();
 }
 state.telemetry.model_calibration={phase:'complete',workflow_kind:'gravity',directory:'/offline/measurement',task_id:'measurement',gravity_result:{static_pass:true,first_moments:[{link:'fixture-link',first_moment:[0,0,0]}]}};
 render();
 assert($('model-calibration-recompute')?.closest('[data-task-panel=fit]')&&$('model-calibration-preview-save')?.closest('[data-task-panel=result]')&&document.querySelector('[data-task-panel=result] [data-reuse-task=dynamics]'),'Refit, validation and adoption use distinct stages and can pass measured data to IDIM');
 window.studioFixtureSetScene('calibration-dynamics','light');
 assert(document.querySelectorAll('#idim-workflow .task-stage-button').length===4,'Full IDIM uses data, fitting, independent validation and results stages');
 const idimInput=document.getElementById('idim-validation');document.querySelector('#idim-workflow [data-task-stage=validation]').click();
 idimInput.value='/offline/independent';document.querySelector('#idim-workflow [data-task-stage=fit]').click();document.querySelector('#idim-workflow [data-task-stage=validation]').click();
 assert(document.getElementById('idim-validation')===idimInput&&idimInput.value==='/offline/independent','IDIM phase navigation preserves settings');
 assert(document.querySelector('#idim-workflow [data-task-panel=data] [data-studio-route="calibration:gravity"]')&&!document.querySelector('#idim-workflow [data-studio-route="calibration:teaching"]'),'Full dynamics links back to measured data, never just a taught path');
 state.idimAudit={phases:{static_forward:41,static_reverse:20,friction_forward_fast:0},warnings:['缺少双向静态/双向双速度阶段: friction_forward_fast'],acquisition_complete:false};
 const auditNode=document.createElement('div');auditNode.innerHTML=idimAuditHtml();
 assert(auditNode.querySelectorAll('tbody td').length===6&&auditNode.textContent.includes('41')&&auditNode.textContent.includes('不足')&&!auditNode.textContent.includes('friction_forward_fast'),'Audit distinguishes missing and measured frames per direction and names stages in the current language');
 assert(auditNode.textContent.includes('高速正向摩擦采集')&&!auditNode.textContent.includes('双向双速度'),'A missing pass names its speed and direction');
 const reportNode=document.createElement('div');
 reportNode.innerHTML=idimResultHtml({input_checks:{motion_phase_coverage:false},blocking_reasons:['纯重力项未证明改善: insufficient_heldout_poses','缺少另一个独立验证会话']});
 assert(reportNode.textContent.includes('至少需要两组')&&reportNode.textContent.includes('独立验证')&&!/heldout_poses|motion_phase_coverage/.test(reportNode.textContent),'Offline checks explain missing validation data without solver identifiers');
 state.idimAudit=null;
 {
  const task={task_id:'idim-task',directory:'/offline/dynamics',phase:'complete',workflow_kind:'gravity'};
  state.modelCalibrationOffline={...task,result:task};
  state.idimReport={task_id:task.task_id,run_id:'first-fit',physical_pass:true,exportable:true};
  render();
  const selectScope=value=>{
   $('idim-scope').value=value;
   $('idim-scope').dispatchEvent(new Event('change',{bubbles:true}));
  };
  document.querySelector('#idim-workflow [data-task-stage=fit]').click();
  assert($('idim-locks').hidden&&$('idim-locks').disabled&&$('idim-draft-state').hidden,'Global fitting hides unused controls, and a new report needs no stale-result notice');
  selectScope('local');
  assert($('idim-locks').offsetHeight>0&&!$('idim-locks').disabled,'Local fitting reveals the links to keep fixed');
  document.querySelector('#idim-workflow [data-task-stage=result]').click();
  render();
  assert($('idim-draft-state').offsetHeight>0&&$('idim-draft-state').textContent.includes('上次计算结果')&&$('idim-results').offsetHeight>0,'The previous fit stays clearly marked when switching to export and redrawing');
  selectScope('global');
  state.idimReport={...state.idimReport,run_id:'new-fit'};
  render();
  assert($('idim-draft-state').hidden,'Changing reports clears the warning for the previous run');
  state.modelCalibrationOffline=null;state.idimReport=null;render();
 }
 const initialRequest=api.request;
 const lookups=[];
 api.request=async(method,params)=>{
  if(method==='calibration_tool_records_page'){lookups.push(params.kind);return {records:[],total:0,offset:0,has_more:false};}
  return initialRequest(method,params);
 };
 document.querySelector('.task-record-toolbar > button').click();
 await new Promise(resolve=>setTimeout(resolve,65));
 api.request=initialRequest;
 assert(lookups.join(',')==='dynamics','Opening the record browser searches for measured tasks once');
 assert(document.querySelector('.calibration-tool-history').getClientRects().length>0&&!document.getElementById('idim-workflow').getClientRects().length,'Record library is a separate view from current task');
 document.querySelectorAll('.task-record-toolbar > button')[1].click();
 assert(document.getElementById('idim-workflow').getClientRects().length>0,'Returning from records restores current task');
 const originalRequest=api.request,recordRequests=[],sourceRequests=[];
 const reference={name:'装配',id:'drag',content_revision:'r1',samples:748,duration_s:15.171,reason:''};
 const sources={model:{core_fingerprint:'core'},tasks:[],paths:[reference,{name:'组合',id:'pose',reason:'waypoints'}]};
 const task={task_id:'converted',source_name:'装配',directory:'/offline/converted',trajectory:{valid:true,samples:748,duration_s:15.171}};
 const saved={...task,task_id:'recorded',directory:'/offline/recorded'};
 const settle=()=>new Promise(resolve=>setTimeout(resolve,70));
 const operations=[];
 const finished={...saved,phase:'complete',workflow_kind:'teaching'};
 try {
  api.request=async(method,params)=>{
   if(method==='workbench_request'){
    operations.push(params.method);
    if(params.method==='model_calibration_teach_begin')return {...saved,phase:'teaching'};
    if(['model_calibration_teach_stop','model_calibration_status'].includes(params.method))return {...saved,phase:'waiting_replay_confirmation'};
    if(params.method==='model_calibration_finish_teaching'&&params.params.task_id===saved.task_id)return finished;
    if(params.method==='model_calibration_import_trajectory'&&params.params.directory===saved.directory)
     return {task_id:'imported',source_task_id:saved.task_id,workflow_kind:'gravity',phase:'waiting_replay_confirmation',gain_budget_source_duration_s:18};
    throw Error('Unexpected offline operation '+params.method);
   }
   if(method==='gain_source_inventory')return sources;
   if(method==='calibration_trajectory_preview')return {task_id:params.task_id,joint_names:state.profileEditor.joint_names,positions:state.modelPositions,time_s:0};
   if(method==='gain_source_create'){sourceRequests.push(params);return task;}
   if(method==='calibration_tool_load' && params.kind==='gain')return saved;
   if(method!=='calibration_tool_records_page')return originalRequest(method,params);
   recordRequests.push(params);
   return {records:[],total:0,offset:0,has_more:false};
  };
  window.studioFixtureSetScene('calibration-teaching','light');
  state.calibrationToolSelected.teaching=saved;
  state.telemetry.model_calibration=finished;
  render();
  document.querySelector('[data-reuse-task=gain]').click();await settle();
  assert(state.calibrationEntry==='gain'&&state.calibrationToolSelected.gain?.directory===saved.directory&&!operations.length,'Reuse selects the saved capture for tuning without importing or starting motion');
  window.studioFixtureSetScene('calibration-gain','light');
  const callsBeforeSelection=(await api.fixtureCalls()).length;
  await settle();
  assert($('gain-source-view')&&$('gain-library')&&$('gain-capture')&&$('gain-folder')&&!$('gain-tuning-mode'),'First gain visit offers a recording, the library and existing tasks before any tuning fields');
  const gainHistory=()=>document.querySelector('.calibration-tool-history');
  document.querySelector('.task-record-toolbar > button').click();
  await new Promise(resolve=>setTimeout(resolve,60));
  assert(recordRequests.length===1&&recordRequests[0].kind==='gain'&&!recordRequests[0].query,'Opening an empty gain browser looks up saved calibration tasks');
  assert(gainHistory().querySelector('.task-record-empty')?.textContent.includes('暂无可用于增益标定')&&gainHistory().textContent.includes('标定轨迹录制')&&gainHistory().textContent.includes('普通轨迹库'),'An empty gain task list explains the difference from ordinary trajectories and where to record');
  assert(!gainHistory().querySelector('[data-tool-page],[data-tool-export]')&&!document.querySelector('.calibration-panel + .workspace-context-note')?.getClientRects().length,'An empty browser omits pagination, unavailable export and current-task notes');
  const search=gainHistory().querySelector('[data-tool-query]'),label=search.labels[0];
  assert(search.getBoundingClientRect().left-label.getBoundingClientRect().right>=8,'Task search separates label and field');
  search.value='零件';
  search.dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',isComposing:true,bubbles:true}));
  assert(recordRequests.length===1,'Confirming IME composition does not launch a search');
  search.dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',bubbles:true}));
  await new Promise(resolve=>setTimeout(resolve,60));
  assert(recordRequests.length===2&&recordRequests[1].query==='零件'&&gainHistory().querySelector('.task-record-empty')?.textContent.includes('换个关键词或清空搜索内容'),'Enter searches and distinguishes an unmatched query from an empty library');
  const backToGain=gainHistory().querySelector('.workspace-section-head .task-record-toolbar > button:not([hidden])');
  assert(backToGain?.getClientRects().length,'The back action sits inside the record heading');
  backToGain.click();
  assert($('gain-source-view').getClientRects().length&&!gainHistory().getClientRects().length,'Returning restores gain preparation');
  $('gain-library').click();
  const recording=()=>document.querySelector('[data-gain-record="0"]');
  const waypoints=document.querySelector('[data-gain-record="1"]');
  assert(recording().textContent.includes('748')&&!recording().disabled&&waypoints.disabled&&waypoints.textContent.includes('实测时间'),'Measured paths are available, pose combinations explain why a new acquisition is required');
  recording().click();
  assert($('confirm-dialog').open && $('confirm-dialog').textContent.includes('原始采样点') && !sourceRequests.length,'Reusing a path asks permission for a separate raw recording task');
  $('safety-dismiss').click();await settle();
  assert(!sourceRequests.length&&!state.calibrationToolSelected.gain,'Cancelling converts nothing');
  recording().click();$('safety-accept').click();await settle();
  assert(sourceRequests.length===1&&sourceRequests[0].confirmed&&sourceRequests[0].content_revision==='r1'&&sourceRequests[0].model.core_fingerprint==='core','Conversion pins the reviewed source and current model');
  assert(state.calibrationToolSelected.gain===task&&$('calibration-tool-import')?.disabled&&$('gain-source-instruction').textContent.includes('连接工作台'),'Offline conversion selects the new task without importing or moving');
  const background=(await api.fixtureCalls()).slice(callsBeforeSelection);
  assert(background.every(name=>['status','logs','inspect','model','pose_library:load','model_preview'].includes(name)),'Selection and conversion send no device requests '+JSON.stringify(background));
  assert(document.querySelector('.gain-time-summary').textContent.includes('4 分 33 秒'),'Before import the time estimate uses the selected path, not the previous run');
  $('gain-change-source').click();await settle();
  $('gain-capture').click();await settle();
  assert(state.calibrationEntry==='teaching'&&$('gain-capture-instruction')&&gainCaptureActive(),'Acquisition remembers to return to gain calibration');
  assert(!operations.length,'Routing to acquisition never starts teaching automatically');
  state.telemetry.robot_state='ACTIVE';state.session={state:'running',mode:'workbench'};render();
  $('model-calibration-teach-start').click();await settle();
  assert(state.gainCaptureIntent.task===saved.task_id&&$('model-calibration-teach-stop'),'The actual start button binds this capture to the returned task');
  $('model-calibration-teach-stop').click();await settle();
  assert($('calibration-finish-teaching')?.textContent.includes('返回增益标定'),'The operator can see where saving goes');
  assert(!await finishGainCapture({...finished,task_id:'another'},state.workbenchEpoch),'A different task cannot finish the current acquisition');
  $('calibration-finish-teaching').click();await settle();
  assert(state.calibrationEntry==='gain'&&state.calibrationToolSelected.gain===saved&&!state.gainCaptureIntent&&$('calibration-tool-import')&&!$('calibration-tool-import').disabled,'Saving the matching acquisition returns to its selected task without starting calibration');
  assert(operations.join(',')==='model_calibration_teach_begin,model_calibration_teach_stop,model_calibration_status,model_calibration_finish_teaching','Saving starts no automatic import or replay');
  $('calibration-tool-import').click();await settle();
  assert(operations.length===5&&operations[4]==='model_calibration_import_trajectory'&&$('model-calibration-replay-confirm')&&!$('calibration-tool-import'),'Import stops for alignment and explicit confirmation');
  assert(document.querySelector('.gain-time-summary').textContent.includes('5 分 24 秒'),'After import the native duration takes precedence');
  const longId='model-calibration-20261215-211935-855ed15f0e';
  state.telemetry.model_calibration.source_task_id=longId;render();await settle();
  const gainCard=document.querySelector('.gain-calibration-page'),gainHeader=gainCard.querySelector('.gain-page-heading');
  const currentRecord=gainCard.querySelector('.gain-source-name'),startButton=$('model-calibration-replay-confirm');
  assert(gainHeader.getBoundingClientRect().top-gainCard.getBoundingClientRect().top>=16,'After alignment the gain heading clears the top divider');
  assert(currentRecord.textContent.includes(longId)&&!gainHeader.textContent.includes(longId)&&gainHeader.querySelector('.task-record-toolbar'),'The actual imported reference sits next to its actions, leaving the header for title, phase and browsing');
  assert(gainCard.querySelector('.gain-source-bar').getBoundingClientRect().bottom-startButton.getBoundingClientRect().bottom>=12,'Calibration actions have breathing room above the next divider');
  const controls=document.querySelector('.studio-page-context .workspace-operation-panel');
  controls.style.width='646px';
  const guidance=$('control-operation-hint');
  guidance.textContent='尚未读取当前路径的停放配置';
  $('control-operation-configure').hidden=true;
  const hintText=document.createRange();
  hintText.selectNodeContents(guidance);
  assert(hintText.getClientRects().length===1,'A short parking hint stays on one line beside the recovery actions');
  const compactRows=['.robot-operation-main','.robot-operation-recovery'].map(selector=>
   new Set([...controls.querySelectorAll(selector+' button')].filter(n=>n.offsetWidth).map(n=>n.offsetTop)).size);
  assert(compactRows.every(rows=>rows===1),'Power and recovery each stay on one row beside the model dock');
  controls.style.width='480px';
  assert(controls.scrollWidth<=controls.clientWidth+1,'Narrow robot controls keep guidance inside the panel');
  controls.style.removeProperty('width');
  gainCard.style.width='298px';
  assert(currentRecord.scrollWidth<=currentRecord.clientWidth+1&&startButton.getBoundingClientRect().top>currentRecord.getBoundingClientRect().bottom,'Narrow panels wrap the full ID above the actions without overflow');
  state.session={state:'idle'};state.telemetry.model_calibration={phase:'idle'};render();
  sources.tasks=[saved];
  $('gain-change-source').click();await settle();
  assert(recording()?.textContent.includes('recorded')&&$('gain-source-view').textContent.includes('选择标定任务'),'A compatible previous record is offered directly');
  recording().click();await settle();
  assert(document.querySelectorAll('.gain-calibration-page .task-stage-button').length===4,'Tuning splits setup, measured behaviour, trials and adoption');
 } finally {api.request=originalRequest;}
 document.querySelectorAll('.gain-calibration-page .task-stage-button')[1].click();
 const noResults=document.querySelector('.gain-calibration-page [data-task-panel=measurement] [data-stage-next=setup]');
 assert(noResults?.getClientRects().length&&!$('gain-probe')&&!document.querySelector('.gain-calibration-page [data-task-stage=run]'),'An empty measurement view offers setup while the execution modal owns live progress');
 noResults.click();
 const idleActions=document.querySelector('.gain-task-actions');assert(idleActions.children.length>0||!idleActions.getClientRects().length,'An empty task action bar does not consume workspace height');
 window.studioFixtureSetScene('workbench-replay','light');
 state.teachTrajectories=[{id:'fixture-record',name:'Fixture trajectory',samples:100,duration_s:8,directory:'/offline/fixture-record',compatible:true}];state.teachSelectedId='fixture-record';render();
 const files=document.querySelector('#teach-library .teach-files'),timeline=document.querySelector('.teach-record-preview .teach-timeline');
 assert(files&&!files.open&&timeline&&document.getElementById('teach-play'),'Current trajectory owns its timeline and playback controls');
 files.querySelector('summary').click();
 assert(files.open&&files.querySelector('#teach-export')&&files.querySelector('#teach-delete')&&files.querySelector('[data-studio-reveal]'),'File actions and paths live together inside the library');
 files.querySelector('summary').click();
 assert(!files.open&&timeline===document.querySelector('.teach-record-preview .teach-timeline')&&state.teachSelectedId==='fixture-record','Closing file management retains the same preview and selection');
 const ids=[...document.querySelectorAll('#page [id]')].map(node=>node.id);assert(new Set(ids).size===ids.length,'Trajectory details never duplicate command or field IDs');
 window.studioFixtureSetScene('calibration-result','light');
 {
  const review=document.createElement('div');
  const plan={single_pass_duration_s:8,estimated_duration_s:62,pose_targets:[{},{}]};
  const previousMode=state.gainTuningMode,previousTarget=state.gainFinePurpose;
  state.gainTuningMode='quick';
  review.innerHTML=gainCalibrationConfirmHtml(plan,{target_budget_s:180,budget_source_duration_s:10,budget_s:240,warnings:['核对示教路径']},'2.29');
  const requiresRelease=()=>review.querySelector('#model-calibration-confirm-start').disabled&&!review.querySelector('#model-calibration-released').checked;
  assert(requiresRelease()&&review.textContent.includes('三组增益')&&review.textContent.includes('±2.29°')&&review.textContent.includes('4 分 0 秒')&&review.querySelector('.gain-quality-warning')&&!review.querySelector('details .gain-quality-warning'),'Three-group review exposes plan warnings, range and timing before release');
  state.gainTuningMode='fine';state.gainFinePurpose='compliant';
  review.innerHTML=gainCalibrationConfirmHtml(plan,{target_budget_s:120,budget_source_duration_s:10,budget_s:150},'2.29');
  assert(requiresRelease()&&review.textContent.includes('柔性增益')&&review.textContent.includes('2 分 30 秒')&&!review.textContent.includes('三组增益'),'Single-purpose review identifies the selected gains');
  state.gainTuningMode=previousMode;state.gainFinePurpose=previousTarget;
  review.innerHTML=gravityCalibrationConfirmHtml(plan);
  assert(requiresRelease()&&review.textContent.includes('六个单程')&&review.textContent.includes('62.0 s')&&review.textContent.includes('取消任务'),'Gravity review keeps the path, time and release requirement separate from gain tuning');
 }
 const candidate=state.calibrationToolSelected.gain.gain_candidate;
 {
  candidate.experiments=Array.from({length:120},(_,index)=>({kind:'measurement_warning',phase:'native-training',reason:'measurement_pending',continued:true,trial:index}));
  candidate.candidate_comparisons=[{kind:'raw',test:'hidden-large-comparison'}];
  render(); await settle();
  const stages=document.querySelector('.gain-calibration-page');
  const measured=stages.querySelector('[data-task-panel=measurement]');
  const trialPage=stages.querySelector('[data-task-panel=trials]');
  const adoption=stages.querySelector('[data-task-panel=result]');
  assert(!measured.hidden&&measured.querySelector('[data-gain-result]')&&!measured.querySelector('input,[data-gain-trial]'),'Completed gains open on actual metrics without adoption or trial controls');
  assert(adoption.querySelector('[data-gain-candidate-purpose]') && adoption.querySelector('[data-gain-adopt-draft]') && adoption.querySelector('#calibration-gain-temp-apply') && !adoption.querySelector('[data-gain-trial]'),'Parameter selection, draft and temporary application have a dedicated panel');
  assert(!document.querySelector('#calibration-gain-load-live')&&stages.querySelector('[data-task-panel=setup] #gain-tuning-mode'),'A loaded result never asks to load itself again');
  measured.querySelector('[data-stage-next=trials]').click();
  const selectedTrial=()=>trialPage.querySelector('[data-gain-trial]');
  assert(document.querySelectorAll('[data-gain-trial]').length===8 && !document.querySelector('[data-gain-trial] .calibration-step') && !document.querySelector('[data-gain-comparisons] pre'),'Large experiment tables and raw comparisons stay unmounted');
  const hiddenProbe=$('gain-task-probe-diagnostic');
  const mutations=new MutationObserver(()=>{});
  mutations.observe(hiddenProbe,{childList:true,subtree:true});
  updateModelCalibrationLive();updateModelCalibrationTaskOverlay();
  updateModelCalibrationLive();updateModelCalibrationTaskOverlay();
  assert(!mutations.takeRecords().length,'Telemetry does not rewrite hidden task diagnostics after completion');
  mutations.disconnect();
  document.querySelector('[data-trial-page="1"]').click();
  assert(selectedTrial().dataset.gainTrial==='8'&&document.querySelectorAll('[data-gain-trial]').length===8,'Changing pages replaces the old experiment list');
  selectedTrial().querySelector('summary').click();
  assert(selectedTrial().querySelector('[data-gain-measurement-warning]') && !selectedTrial().nextElementSibling.querySelector('section'),'Only the requested trial loads its measurements');
  const comparison=document.querySelector('[data-gain-comparisons]');
  comparison.querySelector('summary').click();
  assert(comparison.querySelector('pre')?.textContent.includes('hidden-large-comparison'),'Original comparison data is readable on demand');
  document.querySelector('[data-trial-page="0"]').click();
  const spacing=(a,b)=>b.getBoundingClientRect().top-a.getBoundingClientRect().bottom;
  const summaries=[...trialPage.querySelectorAll('.gain-diagnostics > .gain-purpose-checks + *')];
  assert(!trialPage.hidden&&summaries.length>0&&summaries.every(item=>spacing(item.previousElementSibling,item)>=12),'Diagnostic measurements and disclosure borders stay separate');
  const results=measured.querySelector('.gain-results');
  stages.querySelector('[data-task-stage=measurement]').click();
  results.querySelectorAll('details').forEach(item=>{item.open=true;});
  await settle();
  const measurements=[...results.querySelectorAll('.gain-purpose-details > .table-scroll + [data-gain-direct-disturbance]')];
  assert(measurements.length>0&&measurements.every(item=>spacing(item.previousElementSibling,item)>=12),'Per-axis gain tables leave room before direct measurements');
  const steps=[...results.querySelectorAll('.calibration-step')].filter(item=>item.offsetHeight);
  const interiors=steps.flatMap(item=>{
   const children=[...item.children].filter(child=>child.offsetHeight);
   return children.slice(1).map((child,i)=>spacing(children[i],child));
  });
  assert(interiors.length>0&&interiors.every(gap=>gap>=8&&gap<=20),'Nested measurement content uses one consistent gap without stacking margins');
  assert(results.scrollWidth<=results.clientWidth+1,'Expanded measurement tables scroll locally without widening the results');
  measured.querySelector('[data-stage-next=result]').click();
  const comparisonTable=adoption.querySelector('.gain-difference');
  comparisonTable.open=true;await settle();
  assert(!adoption.hidden&&comparisonTable.querySelectorAll('thead th').length===5&&comparisonTable.querySelectorAll('tbody tr').length===candidate.joint_names.length,'Each measured joint can be compared with both draft gains');
  assert(adoption.scrollWidth<=adoption.clientWidth+1,'Draft comparisons scroll inside the table on narrow docks');
 }
 state.session={state:'running',mode:'workbench'};
 state.telemetry.robot_state='INACTIVE';
 candidate.urdf_fingerprint=state.modelData.native.config.urdf_fingerprint;
 refreshGainApplyControls();
 assert(!$('calibration-gain-temp-apply').disabled,'An available measured use can be temporarily applied to the matching inactive model');
 candidate.urdf_fingerprint='mismatched-robot';
 refreshGainApplyControls();
 assert($('calibration-gain-temp-apply').disabled&&$('calibration-gain-temp-apply').title.includes('模型不匹配'),'Model mismatch is explained before a temporary gain request');
 candidate.urdf_fingerprint=state.modelData.native.config.urdf_fingerprint;
 const purposes=Object.keys(gainCandidateGroups(candidate)).filter(key=>['rigid','compliant','drag'].includes(key)&&gainCandidatePurposeAvailable(candidate,key));
 assert(purposes.length>0,'The real fixture has measured gain uses for draft adoption');
 state.gainPurposeSelections={[gainSelectionKey(candidate)]:[purposes[0]]};
 // Drive the real review and application handlers with a simulated controller
 const applied=[];
 try {
  const selected=state.calibrationToolSelected.gain;
  const task={task_id:candidate.task_id,directory:selected.directory,workflow_kind:'gain',gain_protocol:'taught_trajectory'};
  selected.task_id=task.task_id;
  state.telemetry.model_calibration={...task,phase:'gain_adaptation'};
  updateModelCalibrationTaskOverlay();
  state.telemetry.model_calibration={...task,phase:'complete',termination:candidate.termination};
  updateModelCalibrationTaskOverlay();
  assert(!$('model-calibration-overlay').hidden&&!$('model-calibration-task-candidate').hidden,'Completing an observed task opens its one-time review');
  $('model-calibration-task-candidate').click();await settle();
  const currentTab=()=>document.querySelector('.gain-calibration-page [data-task-panel]:not([hidden])')?.dataset.taskPanel;
  assert($('model-calibration-overlay').hidden&&currentTab()==='measurement','Review opens measurements even if the operator previously visited application');
  document.querySelector('.gain-calibration-page [data-task-stage=result]').click();
  api.request=async(method,params)=>{
   if(method==='workbench_request'&&params.method==='get_admittance')return null;
   if(['calibration_candidate_apply','calibration_candidate_restore'].includes(method)&&params.kind==='gain'){
    applied.push({method,...params});
    return {gain_applied:method==='calibration_candidate_apply'};
   }
   return originalRequest(method,params);
  };
  $('calibration-gain-temp-apply').click();await settle();
  assert(applied.length===1&&applied[0].method==='calibration_candidate_apply'&&applied[0].directory===task.directory&&applied[0].gain_purposes.join(',')===purposes[0],'Temporary application sends only the selected gain group from the reviewed record');
  assert(currentTab()==='result'&&!$('calibration-gain-temp-restore').disabled,'Temporary application stays on the same tab with Restore enabled');
  $('calibration-gain-temp-restore').click();await settle();
  assert(applied.length===2&&applied[1].method==='calibration_candidate_restore'&&!state.calibrationRuntimeCandidates.gain_applied,'Restore clears the temporary selection');
  for(let i=0;i<3;i++)updateModelCalibrationTaskOverlay();
  assert($('model-calibration-overlay').hidden,'Feedback does not reopen the completed review');
 } finally {api.request=originalRequest;}
 const savedBefore=JSON.stringify(profileSavedValues()),runtimeBefore=JSON.stringify(state.telemetry),bus=Object.keys(state.profileEditor.hardware.buses)[0];
 state.profileEditor.hardware.buses[bus].device='/dev/unsaved-review';state.profileDirty=true;
 const callsBefore=(await api.fixtureCalls()).length;
 const changed=await studioAdoptGainDraft({review:false});
 assert(changed.length>0&&state.profileReviewSelection.every(path=>path.startsWith('core.control.')),'Gain adoption scopes the parameter review to selected gain fields');
 assert(state.profileEditor.hardware.buses[bus].device==='/dev/unsaved-review','Gain adoption preserves unrelated parameter drafts');
 assert(JSON.stringify(profileSavedValues())===savedBefore&&JSON.stringify(state.telemetry)===runtimeBefore,'Gain adoption changes neither saved defaults nor running values');
 assert((await api.fixtureCalls()).length===callsBefore,'Gain adoption sends no device command or disk-save request');
 candidate.joint_names=[...candidate.joint_names].reverse();let rejected=false;try{studioGainDraftChanges(candidate);}catch{rejected=true;}assert(rejected,'Candidate adoption rejects a mismatched joint order');
 return checks;
 })()`);

 await win.webContents.executeJavaScript(`(async()=>{await new Promise(resolve=>setTimeout(resolve,250));if(document.querySelector('#priority-error-overlay')?.open)throw Error(document.querySelector('#priority-error-raw')?.textContent||'Unexpected error dialog');})()`);
 fs.writeFileSync(path.join(output,'checks.json'),JSON.stringify(checks,null,2));
 console.log('TASK_DETAILS_PASS '+JSON.stringify({checks:checks.length,report:path.join(output,'checks.json')}));
 clearTimeout(deadline);win.destroy();app.quit();
}).catch(error=>{console.error(error.stack);app.exit(1);});
