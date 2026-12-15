/* Production renderer with an isolated in-memory API; no hardware or Profile writes */
const {app,BrowserWindow}=require('electron');
const fs=require('node:fs'),path=require('node:path');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const outputIndex=process.argv.indexOf('--out');
const output=path.resolve(outputIndex<0?'/tmp/serialarm-interaction-flow':process.argv[outputIndex+1]);
const fixture=buildFixture(path.join(output,'fixture'));
app.setPath('userData',path.join(output,'user-data'));
app.commandLine.appendSwitch('force-device-scale-factor','1');
async function verify(){
 const checks=[],assert=(ok,label)=>{if(!ok)throw Error(label);checks.push(label);};
 const editor=structuredClone(studioUiData.editor),names=editor.joint_names,named=value=>Object.fromEntries(names.map(name=>[name,value]));
 editor.core.control.runtime.control_path='CSP';editor.core.model.gravity_model_validated=false;
 editor.core.safety_policy.max_tracking_error=named(.1);editor.urdf_joint_limits[names[1]].type='prismatic';
 const a=editor.core.capability.admittance;
 a.joint_enabled=named(true);a.controller={mass:named(.1),damping:named(1.26),stiffness:named(4),max_delta_q:named(.01),max_delta_q_dot:named(.02)};
 Object.assign(state,{page:'profile_setup',profileGroup:'motion',language:'zh-CN',theme:'light',config:{profile:'fixture-flow',profile_file:'/offline/robot_profiles.yaml'},profileEditor:editor,capabilityProfile:structuredClone(editor),profileDirty:false,profileFieldErrors:{},profileRawInputs:{},profileError:'',modelData:null,session:{state:'idle'},telemetry:null,readiness:{control_available:true,checks:{},modes_by_path:{CSP:{RIGID:'configured',COMPLIANT:'configured',DRAG:'configured',SERVO_TRACKING:'configured'}},operation_readiness:{basic_control:{ready:true},gravity_verification:{ready:true},observation:{ready:true},drag:{ready:false,reason:'先完成重力验证'},admittance:{ready:true}},connection_readiness:{structurally_valid:true,read_only_connectable:true,write_enabled:true,basic_calibration_ready:true,basic_calibration_prerequisites:[]}},admittance:null,admittanceSaveSource:'draft',admittanceSaveScope:'response',admittanceSaveFields:['controller.mass'],savePreview:null});
 // Rigid parking uses the saved per-path configuration in the production readiness contract.
 state.readiness.configuration_summary={parking_by_path:{CSP:{enabled:true,configured:true,strategy:'RIGID'},MIT:{enabled:true,configured:true,strategy:'RIGID'}}};
 state.readiness.operation_readiness.parking={allowed:true,reason:'',strategy:'RIGID',control_path:'CSP'};
 renderedPage='';shell();
 assert(document.querySelectorAll('#admittance-editor').length===1,'exactly one admittance editor in Configuration');
 assert(!document.querySelector('[data-goal-context="runtime"]'),'no separate runtime response draft');
 assert(document.querySelector('#profile-apply-admittance').disabled,'offline draft cannot apply to a session');
 const params=admittanceSaveParams();assert(params.source==='draft'&&params.fields.join()==='controller.mass'&&params.draft.mass[0]===.1,'offline narrow save contains the selected field and canonical draft');
 assert(!('gravity_scale' in params.draft)&&!('execution_gains' in params.draft),'admittance save excludes unrelated trial parameters');
 const unitFor=name=>[...document.querySelectorAll('[data-profile-field]')].find(node=>node.dataset.profileField===JSON.stringify(['core','capability','admittance','controller','mass',name]))?.closest('label').querySelector('[data-parameter-unit]')?.textContent;
 assert(unitFor(names[0])==='N·m·s²/rad'&&unitFor(names[1])==='kg','mixed joints keep native SI M units');
 const guide=document.querySelector('.setup-inspector > #profile-guide-container > section.profile-setup-guide'),notes=document.querySelector('.setup-reference-notes');
 assert(guide?.querySelector('#profile-guide-title')&&!guide.querySelector(':scope > summary'),'configuration check remains visible without a collapse control');
 assert(!!(guide.compareDocumentPosition(notes)&Node.DOCUMENT_POSITION_FOLLOWING),'configuration references follow the permanent check');
 const units=notes.querySelector('#profile-unit-policy'),source=notes.querySelector('#profile-configuration-source');
 assert(units instanceof HTMLDetailsElement&&source instanceof HTMLDetailsElement&&!units.open&&!source.open,'SI information and configuration source start collapsed');
 const goal=SerialArmMotionGoals.fromMdk(.1,2*Math.sqrt(.1*4),4),round=SerialArmMotionGoals.convert(goal);
 assert(Math.abs(round.mass-.1)<1e-9&&Math.abs(round.damping-2*Math.sqrt(.4))<1e-9&&round.stiffness===4,'response helper round trip preserves canonical MDK');
 assert(!Number.isFinite(SerialArmMotionGoals.fromMdk(1,0,4).time),'unsupported zero damping is not disguised as a critically damped measured response');
 assert(!Number.isFinite(SerialArmMotionGoals.fromMdk(1,0,0).time),'undamped free motion is not assigned a fabricated decay time');
 const runtime=profileAdmittanceRuntime();runtime.enabled=true;runtime.observer_enabled=true;
 Object.assign(state,{session:{state:'running',mode:'workbench',session_id:'isolated-fixture'},telemetry:{valid:true,sequence:1,feedback_age_ms:0,robot_state:'INACTIVE',control_path:'CSP',impedance_mode:'RIGID',joint_names:names,gravity_model_validated:false,joint:{pos:names.map(()=>0),vel:names.map(()=>0),tor:names.map(()=>0),residual_raw:names.map(()=>.4),tau_ext_estimate:names.map(()=>.3),tau_ext_hat:names.map(()=>.1)},observer_valid:true,actuator_info:[{name:'fixture-motor',servo_parameters:{ACC:12},velocity_resolution:.004}],model_calibration:{phase:'idle'},safety_limits:{max_cmd_vel:names.map(()=>5.4),max_acc:names.map(()=>10.8)}},telemetryReceivedAt:Date.now(),admittance:runtime});
 assert(admittanceMayTune(),'CSP inactive session can apply the same configuration draft');
 {
  const previous={profileEditor:state.profileEditor,capabilityProfile:state.capabilityProfile,admittance:state.admittance,modes:state.readiness.modes_by_path.CSP};
  const noCapability=structuredClone(editor);delete noCapability.core.capability;
  Object.assign(state,{profileEditor:noCapability,capabilityProfile:structuredClone(noCapability),admittance:null});state.telemetry.control_path='MIT';
  state.readiness.modes_by_path.CSP={RIGID:'configured',COMPLIANT:'unconfigured',DRAG:'unconfigured',SERVO_TRACKING:'configured'};
  const picker=document.createElement('div');picker.innerHTML=referenceBehaviorHtml();document.body.append(picker);const cspButton=picker.querySelector('[data-reference-behavior="CSP"]');
  assert(!cspButton.disabled,'new robot without capability can initially select CSP rigid');
  refreshCapabilityDiagnostics();assert(!cspButton.disabled,'diagnostic refresh preserves CSP rigid selection without observer or MDK');
  state.readiness.modes_by_path.CSP.RIGID='unconfigured';refreshCapabilityDiagnostics();assert(cspButton.disabled,'diagnostic refresh rejects CSP when rigid readiness is missing');
  picker.remove();Object.assign(state,{profileEditor:previous.profileEditor,capabilityProfile:previous.capabilityProfile,admittance:previous.admittance});state.readiness.modes_by_path.CSP=previous.modes;state.telemetry.control_path='CSP';
 }

 state.profileEditor.core.capability.admittance.controller.mass[names[0]]=.2;
 assert(state.admittance.mass[0]===.1&&state.capabilityProfile.core.capability.admittance.controller.mass[names[0]]===.1,'editing the draft changes neither runtime nor saved defaults');
 state.page='workbench';state.workbenchTab='tuning';state.responseWorkspaceView='parameters';renderedPage='';shell();
 assert(document.querySelectorAll('#admittance-editor').length===1&&!document.querySelector('[data-tune-key]')&&!document.querySelector('[data-goal-context=runtime]'),'response workspace reuses the unique Profile draft without a separate runtime editor');
 document.querySelector('[data-response-view="experiment"]').click();
 assert(!!document.querySelector('#capability-response-chart'),'response recording shares the parameter workspace');
 assert(state.profileEditor.core.capability.admittance.controller.mass[names[0]]===.2,'the response editor retains the existing Profile draft');
 window.localStorage.removeItem(motionSpeedStorageKey());state.motionSpeedKey=null;restoreWorkbenchSpeed();assert(state.speedScale===.2,'new Profile starts at twenty percent');
 updateWorkbenchSpeed('35');assert(state.speedScale===.35,'percentage input converts once to internal scale');
 state.motionSpeedKey=null;restoreWorkbenchSpeed();assert(state.speedScale===.35,'same Profile restores its remembered speed');
 const oldProfile=state.config.profile;state.config.profile='another-profile';state.motionSpeedKey=null;restoreWorkbenchSpeed();assert(state.speedScale===.2,'another Profile has the common twenty-percent default');state.config.profile=oldProfile;
 updateWorkbenchSpeed('35');assert(motionLimitsHtml().includes('1.89')&&motionLimitsHtml().includes('10.8'),'effective velocity scales while acceleration remains the real configured limit');
 const register=driverServoParametersHtml();assert(register.includes('12')&&register.includes('未读取')&&!register.includes('undefined'),'read-only driver parameters distinguish missing readings from zero');
 state.telemetryReceivedAt=Date.now();
 const table=document.createElement('div');table.innerHTML=observerEffortTableHtml();
 assert(table.querySelector('[data-observer-signal="residual_raw"]').textContent.includes('.4')&&table.querySelector('[data-observer-signal="tau_ext_estimate"]').textContent.includes('.3')&&table.querySelector('[data-observer-signal="tau_ext_hat"]').textContent.includes('.1'),'raw, continuous estimate and controller input use distinct telemetry fields');
 state.telemetry.joint.tau_ext_estimate[0]=.7;table.innerHTML=observerEffortTableHtml();assert(table.querySelector('[data-observer-signal="tau_ext_estimate"]').textContent.includes('.7'),'observer formatter updates the continuous estimate without reusing controller input');
 state.telemetry.gravity_verification={active:true,phase:'sampling',sample_count:1,pose_stable:true,pose_distinct:true};state.telemetry.robot_state='ACTIVE';
 state.telemetryReceivedAt=Date.now();
 const proof=document.createElement('div');proof.innerHTML=gravityVerificationPanelHtml();
 assert(!proof.querySelector('[data-verify-scale-index]')&&!proof.querySelector('[data-verify-scale-slider]'),'CSP model sampling has no output-compensation ramp inputs');
 assert(!proof.querySelector('#gravity-verify-sample').disabled&&proof.textContent.includes('刚性多姿态采样'),'CSP rigid sampling can record stable poses');
 assert(cspCalibrationPositioning(),'CSP gravity sampling exposes the restricted positioning window');
 assert(gravityVerificationPhaseText('sampling')==='刚性多姿态采样','live CSP phase keeps the localized rigid sampling label');
 state.telemetryReceivedAt=Date.now()-500;
 proof.innerHTML=gravityVerificationPanelHtml();
 assert(proof.querySelector('#gravity-verify-sample').disabled && proof.textContent.includes('反馈已中断'),'stale telemetry cannot reuse a settled pose');
 state.telemetryReceivedAt=Date.now();
 const originalGravityTelemetry=state.telemetry;
 state.telemetry={...state.telemetry,control_path:'MIT',impedance_mode:'DRAG',gravity_verification:{
    active:true,phase:'dragging',sample_count:2,ramp_settled:true,pose_stable:false,pose_distinct:false,
    review:{issue:'sample_scales_mismatch',pose:2,joint:names[1]}}};
 proof.innerHTML=gravityVerificationPanelHtml();
 const hint=proof.querySelector('#gravity-verify-review').textContent;
 assert(hint.includes('本轮无法验收')&&hint.includes('第 2 个姿态')&&hint.includes(names[1]),'MIT evidence names the first mismatched pose and joint immediately');
 assert(proof.querySelector('#gravity-verify-sample').disabled&&!proof.querySelector('#gravity-verify-apply').disabled,'unstable samples are blocked while scale trials remain available');
 Object.assign(state.telemetry.gravity_verification,{pose_stable:true,pose_distinct:true});
 proof.innerHTML=gravityVerificationPanelHtml();
 assert(!proof.querySelector('#gravity-verify-sample').disabled,'a mismatched trial does not block later stable samples');
 Object.assign(state.telemetry.gravity_verification,{phase:'completed',active:false,sample_count:3});
 proof.innerHTML=gravityVerificationPanelHtml();
 assert(proof.querySelector('#gravity-verify-evidence').textContent==='仅保存检查记录','invalid evidence is offered as a note only');
 state.telemetry=originalGravityTelemetry;
 state.telemetry.gravity_verification={active:false,phase:'idle'};state.telemetry.calibration={kind:'static',phase:'waiting_user'};assert(cspCalibrationPositioning(),'initial CSP static observation calibration uses rigid positioning');
 assert(singleCalibrationToolsHtml().includes('workbench-speed'),'initial CSP static sampling exposes the bounded target controls in its actual tools panel');
 state.capabilityProfile.core.model.gravity_model_validated=true;state.telemetry.gravity_model_validated=false;
 assert(readinessGravityStatusHtml().includes('待确认'),'optional gravity information keeps live trust separate from saved trust');
 const keep=structuredClone(state.profileEditor.core.capability.admittance);delete state.profileEditor.core.capability.admittance.controller;delete state.profileEditor.core.capability.admittance.joint_enabled;
 const missing=document.createElement('div');missing.innerHTML=profileAdmittanceHtml(state.profileEditor);assert(!!missing.querySelector('#profile-add-admittance'),'observation-only Profile offers explicit MDK configuration');
 assert(profileObservationHtml(state.profileEditor).includes('广义动量观测器'),'observation-only Profile remains editable independently of MDK');state.profileEditor.core.capability.admittance=keep;
 state.telemetry.robot_state='ACTIVE';state.telemetry.control_path='CSP';state.telemetry.calibration={kind:'none',phase:'idle'};state.telemetry.gravity_verification={active:false,phase:'idle'};
 state.readiness.modes_by_path.CSP.COMPLIANT='unconfigured';assert(controlOperationProblem('park')==='','CSP rigid-only setup can park without MDK');
 state.readiness.modes_by_path.MIT={RIGID:'configured',COMPLIANT:'unconfigured'};state.telemetry.control_path='MIT';assert(controlOperationProblem('park')==='','MIT parking uses rigid tracking and does not require compliant gains');state.telemetry.control_path='CSP';
 // Cover the connected ACTIVE entry, including stale confirmations and the
 // real renderer command path. The fixture accepts only these two commands.
 {
  const prior={telemetry:state.telemetry,page:state.page,entry:state.calibrationEntry,request:api.request};
  const commands=[],settle=()=>new Promise(resolve=>setTimeout(resolve,20));
  try {
   state.page='calibration';state.calibrationEntry='gravity_verify';
   state.telemetry={...prior.telemetry,control_path:'MIT',write_enabled:true};
   api.request=async(method,p)=>{
    if(method!=='workbench_request')return prior.request(method,p);
    commands.push(p.method);
    if(p.method==='park')return {...state.telemetry,robot_state:'INACTIVE'};
    if(p.method==='gravity_verify_begin')return {...state.telemetry,gravity_verification:{active:true,phase:'prepared'}};
    throw Error('Unexpected command: '+p.method);
   };
   renderedPage='';shell();
   const park=()=>$('gravity-verify-prepare-park'),begin=()=>$('gravity-verify-begin'),hint=()=>$('gravity-verify-prompt').textContent;
   assert(!park().hidden&&!park().disabled&&begin().hidden&&begin().disabled&&hint().includes('停放并失能'),'ACTIVE shows an actionable parking step with its reason');
   park().click();
   assert($('confirm-dialog').open&&$('confirm-dialog').textContent.includes('停放位')&&!commands.length,'Parking needs a separate motion confirmation');
   $('safety-dismiss').click();await settle();
   assert(!commands.length,'Dismissal sends no commands');
   park().click();state.telemetry.robot_state='INACTIVE';updateWorkbenchLive();
   $('safety-accept').click();await settle();
   assert(!commands.length&&!begin().hidden&&!begin().disabled&&hint().includes('已失能'),'No command switches under an open parking dialog');
   begin().click();state.telemetry.robot_state='ACTIVE';updateWorkbenchLive();
   $('safety-accept').click();await settle();
   assert(!commands.length&&!park().hidden&&begin().hidden,'A changed robot state cancels preparation');
   const policy=state.readiness.configuration_summary.parking_by_path.MIT;
   policy.enabled=false;updateWorkbenchLive();
   assert(park().disabled&&hint().includes('未配置或未允许停放'),'Unavailable parking explains the prerequisite without forcing disable');
   policy.enabled=true;state.telemetry.robot_state='FAULT';updateWorkbenchLive();
   assert(park().hidden&&begin().disabled&&hint().includes('故障'),'Fault state explains the blocked entry');
   state.telemetry.robot_state='ACTIVE';updateWorkbenchLive();
   park().click();$('safety-accept').click();await settle();
   assert(commands.join()==='park'&&park().hidden&&!begin().hidden&&!begin().disabled&&hint().includes('已失能'),'Parking waits for INACTIVE without chaining a verification or activation');
   begin().click();$('safety-accept').click();await settle();
   assert(commands.join()==='park,gravity_verify_begin'&&!$('gravity-verify-activate').hidden&&begin().hidden,'Explicit preparation leads to the separate activation step');
  }finally{
   api.request=prior.request;state.telemetry=prior.telemetry;state.page=prior.page;state.calibrationEntry=prior.entry;
   renderedPage='';shell();
  }
 }
 state.telemetry.robot_state='FAULT';state.telemetry.fault={code:'SAFETY_VIOLATION',safety_code:'POSITION_LIMIT',joint_name:names[0]};acceptTelemetrySnapshot(state.telemetry);state.session={state:'exited'};state.lastSessionExit={error:'native session closed'};
 assert(retainedFaultHtml().includes('POSITION_LIMIT')&&retainedFaultHtml().includes('会话退出原因'),'robot fault reason is retained separately from process exit');
 // Three-phase evidence, persisted disclosures, scoped review reopening and
 // layout are covered by render-studio-ui.cjs testCommissioning.
 assert(newArmStagesHtml().includes('commissioning-empty')&&lifecyclePage().includes('ready-refresh'),'missing commissioning schema offers refresh instead of fabricated progress');
 state.session={state:'running',mode:'workbench'};state.telemetry.robot_state='ACTIVE';state.telemetry.control_path='CSP';state.telemetry.gravity_model_validated=false;state.telemetry.fault=null;
 state.readiness.operation_readiness.drag={ready:true};state.readiness.operation_readiness.admittance={ready:true};state.readiness.modes_by_path.CSP.DRAG='configured';
 state.admittance.validation={observation_validated:true,response_validated:true};
 assert(controlGainPurposeMayChange('DRAG'),'validated CSP dragging does not depend on the MIT gravity-output flag');
 state.admittance.validation.response_validated=false;
 assert(!controlGainPurposeMayChange('DRAG'),'CSP dragging still requires measured response acceptance');
 const failed=measurementFeedbackHtml({response_validated:false,requires_reconnect:true,receipt:{summary:{reason:'释放后持续漂移'},artifact_path:'/offline/response.json'}},'response');
 assert(failed.includes('实测验收未通过')&&failed.includes('释放后持续漂移')&&failed.includes('重新连接'),'failed receipts expose the actual reason and reconnect requirement');
 const passed=measurementFeedbackHtml({response_validated:true,receipt:{summary:{},artifact_path:'/offline/passed.json'}},'response');
 assert(passed.includes('实测验收通过')&&!passed.includes('实测验收未通过'),'only a qualified receipt presents acceptance as passed');
 const original=api.request, graphics=graphicsAvailabilityProblem;
 const records=['A','B'].map(id=>({id,name:'Path '+id,content_revision:'v'+id,kind:'contact_first',compatible:true,
   samples:3,duration_s:2,start:names.map(()=>0),end:names.map(()=>0),scope:{joints:names}}));
 const phase=(id,kind='contact_first')=>({phase:'ready',has_trajectory:true,loaded_id:id,content_revision:'v'+id,source_kind:kind,
   start:names.map(()=>0),end:names.map(()=>0),samples:3,duration_s:2});
 const sent=[];
 let finishLoad,finishFrame,finishPlay,finishPrepare;
 const tick=()=>new Promise(resolve=>setTimeout(resolve,20));
 api.request=async (method,p)=>{
    if(method==='geometry_repeat_load')return new Promise(resolve=>{finishLoad=()=>resolve(phase(p.id));});
    if(method==='trajectory_waypoints_save')return {id:'poses'};
    if(method==='trajectory_list'&&teachComposition?.editing)return {items:[{...records[0],id:'poses',kind:'general',content_revision:'vposes',
        name:'取放',visits:structuredClone(teachComposition.visits),input_type:'waypoints',algorithm:'stop',samples:2,duration_s:null}]};
    if(method==='trajectory_load')return phase(p.id,'general');
    if(method==='trajectory_preview'){
      const frame={joint_names:names,positions:names.map(()=>p.id==='A'?.1:.2),model_preview_available:true,time_s:1,duration_s:2};
      if(p.id==='B' && !finishFrame)return new Promise(resolve=>{finishFrame=()=>resolve(frame);});
      return frame;
    }
    if(method==='trajectory_plan_prepare'){
      if(p.execution==='contact_first')await new Promise(resolve=>{finishPrepare=resolve;});
      return {id:p.id,execution:p.execution,plan_id:'plan-'+p.id,content_revision:'v'+p.id,duration_s:2,joint_names:names,diagnostics:{tool_frame:'test_tcp',peak_velocity:[1,2,3]}};
    }
    if(method==='trajectory_plan_sample')return {plan_id:p.plan_id,time_s:p.time_s,positions:names.map(()=>p.time_s)};
    if(method==='trajectory_plan_cancel')return {cancelled:true};
    if(method==='geometry_repeat_play'){
      sent.push(p);await new Promise(resolve=>{finishPlay=resolve;});
      return {...phase(p.id),phase:'playing',plan_id:p.plan_id};
    }
    if(method==='workbench_request'&&p.method==='teach_replay_play'){
      sent.push(p.params);return {...phase(p.params.id,'general'),phase:'playing',plan_id:p.params.plan_id};
    }
    if(method==='geometry_repeat_stop')return phase('B');
    return original(method,p);
 };
 // No GPU dependency in the transport fixture. The production view tests cover rendering.
 graphicsAvailabilityProblem=()=>'';
 try {
  for(const reduced of [false,true]){
    document.documentElement.dataset.reduceMotion=String(reduced);
    Object.assign(state,{page:'geometry',geometryTab:'repeat',geometryTrajectories:records,geometrySelectedId:'A',
      geometryRepeatSupported:true,geometryContactReady:false,geometryLoadedId:'',replaySource:null});
    state.telemetry.teach_replay={phase:'idle'};
    renderedPage='';shell();await tick();
    const select=id=>{const field=$('geometry-traj');field.value=id;field.dispatchEvent(new Event('change',{bubbles:true}));};
    const loading=$('geometry-load-traj').onclick();
    finishFrame=null;
    select('B'); finishLoad(); await loading; await tick();
    const locked=()=>['geometry-save-traj','geometry-repeat-return','geometry-repeat-play'].every(id=>$(id).disabled);
    assert(state.geometryLoadedId==='A'&&activeTrajectoryRecord()?.id==='B'&&locked(),'A receipt cannot authorize preview B');
    assert(['Path A','Path B','仅预览'].every(s=>$('geometry-source-status').textContent.includes(s)),'Loaded and preview-only names are visible');
    select('A');finishFrame();await tick();
    assert(currentTrajectoryFrame()?.id==='A'&&currentTrajectoryFrame()?.positions[0]===.1,'Delayed B sample cannot overwrite A');
    select('B');const loadB=$('geometry-load-traj').onclick();finishLoad();await loadB;await tick();
    assert(geometryReplayControls().play&&geometryReplayControls().save&&state.geometryLoadedId==='B','Matching B enables save and playback');
    const frozen=()=>['geometry-traj','geometry-repeat-drag','geometry-repeat-record','geometry-repeat-mark'].every(id=>$(id).disabled);
    const preparing=geometrySafetyConfirm('withdraw');
    select('A');
    assert(frozen()&&state.geometrySelectedId==='B'&&$('geometry-traj').value==='B'&&!$('geometry-repeat-stop').disabled,'Preparing B locks conflicting edits while allowing stop');
    finishPrepare();await preparing;
    assert($('confirm-dialog').open&&currentTrajectoryFrame()?.plan?.options.kind==='withdraw','Withdrawal confirmation samples the prepared forward plan');
    $('geometry-confirm-released').click();$('geometry-confirm-start').click();await tick();
    select('A');
    assert(frozen()&&state.geometrySelectedId==='B'&&$('geometry-traj').value==='B'&&!$('geometry-repeat-stop').disabled,'Starting B rejects an attempted change before acknowledgement');
    if (reduced) {
      const owner=state;
      try {
        state={...owner,workbenchEpoch:owner.workbenchEpoch+1,replayStarting:'other',telemetry:structuredClone(owner.telemetry)};
        finishPlay();await tick();
        assert(owner.replayStarting===null&&state.replayStarting==='other'&&state.telemetry.teach_replay.phase==='ready','Receipt clears only its original group after a workspace switch');
      } finally {state=owner;}
    } else {
      finishPlay();await tick();
      assert(state.telemetry.teach_replay.phase==='playing'&&!state.replayStarting,'Acknowledged playback no longer waits for admission');
    }
    assert(sent.at(-1)?.id==='B'&&sent.at(-1)?.plan_id==='plan-B'&&sent.at(-1)?.kind==='withdraw','Only the confirmed B plan reaches the simulated transport');
    await stopReplay(true);
    assert(geometryReplayControls().play,'Manual stop restores access');
    state.session.replay_unknown=true;refreshReplayActions();select('A');
    assert(frozen()&&state.geometrySelectedId==='B'&&!$('geometry-repeat-stop').disabled,'Unknown geometry admission blocks conflicting edits');
    delete state.session.replay_unknown;refreshReplayActions();
    state.geometrySelectedId='';state.telemetry.teach_replay=phase('');bindReplaySource(state.telemetry.teach_replay,'contact_first');
    assert(geometryReplayControls().play&&geometryReplayControls().save,'Unsaved contact teaching retains independent actions');
    state.page='workbench';state.workbenchTab='replay';state.teachTrajectories=[{...records[0],input_type:'timed',kind:'general'}];state.teachSelectedId='A';
    const status=phase('A','general');state.telemetry.teach_replay=status;bindReplaySource(status,'general');
    assert(!teachControls(status).canSave,'Timed paths cannot be saved as teaching recordings');
    delete state.teachTrajectories[0].input_type;
    assert(teachControls(status).canSave,'Legacy teaching recordings retain save support');
    state.teachTrajectories[0].input_type='timed';
    const arrivalError='replay_arrival_timeout pass=0 event= source=747 axis=0 position_error=0.030899 position_limit=0.001 speed=0.00244236 speed_limit=0.01 wait_s=3.001 endpoint=1 position_failures=6 speed_failures=0';
    const arrivalDialog=normalizeDialogError(replayArrivalFailure(arrivalError),'replay');
    assert(arrivalDialog.title.includes('终点')&&arrivalDialog.summary.includes('1.7704 °')&&arrivalDialog.summary.includes('°/s')&&arrivalDialog.summary.includes('6 个关节')&&arrivalDialog.raw.includes('source=747'),'Endpoint failures distinguish position error, speed, units and technical evidence');
    assert(!localizedError('timeout speed=0.00244236 speed_limit=0.01').includes('0.00244236 s'),'Speed does not borrow its unit from speed_limit');
    assert(replayPhaseLabel({phase:'playing',substate:'waiting_for_arrival',review:{reference_end_s:2}}).includes('等待终点'),'Settling after reference end has its own status');
    assert(replayAccuracyHtml({phase:'failed',review:{passes:[{pass:0,motion_peak:[.05],endpoint_error:[.02],endpoint_speed:[.001]}],endpoint_position:[.001]}}).includes('out-of-range'),'Review compares motion peaks with final hold error');
    assert(teachArrivalOptions(records[0]).arrival_preset==='teaching'&&teachArrivalHint().includes('0.0573°'),'CSP and strict timestamps keep precision arrival');
    status.phase='playing';renderedPage='';shell();await tick();
    status.wall_s=1.25;status.completed=1;status.plan={total_passes:2};refreshReplayActions();
    assert(!$('teach-stop').hidden&&$('teach-play').hidden&&$('teach-live-playback').textContent.includes('1 / 2'),'Live playback shows stop and actual pass count');
    assert($('teach-preview-toggle').disabled&&$('teach-preview-time').disabled&&$('teach-view-source').disabled,'Real playback cannot be confused with scrubbing the model');
    const controls=[...document.querySelectorAll('[data-teach-select],#teach-import,#teach-delete,#teach-event-edit,#teach-timing-mode,[data-teach-arrival]')];
    const camera=$('workbench-viewport'),refresh=$('teach-refresh');refresh.focus({preventScroll:true});
    assert(controls.length===9&&controls.every(node=>node.disabled),'Playback locks all trajectory editors');
    for(const end of ['ready','failed']){
      status.phase=end;updateWorkbenchLive();
      assert($('teach-live-playback').hidden&&!$('teach-preview-time').disabled,'Normal preview returns after playback');
      assert(controls.every(node=>node.isConnected&&!node.disabled)&&$('teach-rate').disabled,'Local recovery after '+end+' preserves strict timing');
      assert(refresh===document.activeElement&&camera===$('workbench-viewport'),'Local recovery keeps focus and viewport');
      status.phase='recording';updateWorkbenchLive();assert(controls.every(node=>node.disabled),'Recording locks all trajectory editors');
    }
    status.phase='ready';state.teachLoadedId='';state.replaySource=null;
    state.telemetry.write_enabled=true;state.telemetryReceivedAt=Date.now();refreshReplayActions();
    assert(!$('teach-play').closest('details')&&!$('teach-play').disabled&&$('teach-play').textContent==='真机回放','Robot playback is a primary action outside settings');
    const presetButton=choice=>document.querySelector('[data-arrival-preset="'+choice+'"]');
    presetButton('precision').click();await tick();
    assert(teachArrivalOptions(records[0]).arrival_preset==='precision'&&$('arrival-custom').hidden,'Precision selects a new immutable plan without manual fields');
    presetButton('custom').click();await tick();
    assert(!$('arrival-custom').hidden&&Object.keys(teachArrivalOptions(records[0])).length===0,'Manual overrides start from strict defaults');
    presetButton('teaching').click();await tick();
    assert(teachArrivalOptions(records[0]).arrival_preset==='teaching','Returning to the ordinary teaching preset does not retain overrides');
    const beforeLoad=sent.length;
    // Keep the production ghost check and drawing queue. The load clears the
    // previous frame and drawing the device's plan can finish after the IPC.
    const priorView=modelView,request=api.request,mode=graphicsState.effectiveMode;
    const card=$('teach-play').closest('.teach-record-preview'),launch=$('teach-play');
    let releaseDraw,loads=0,prepared=0;
    try{
      modelView={getRenderState:()=>({status:'ready',modelLoaded:true}),renderOnce:()=>true,setGhostPose(){},updatePose(){},resize(){}};
      graphicsState.effectiveMode='normal';
      graphicsAvailabilityProblem=graphics;
      api.request=async(method,p)=>{
        if(method==='model_preview')return new Promise(resolve=>{releaseDraw=()=>resolve({});});
        if(method==='trajectory_load')loads++;
        if(method==='trajectory_plan_prepare'&&p.execution)prepared++;
        if(method==='trajectory_plan_trace')return {plan_id:p.plan_id,points:[[0,0,0]]};
        return request(method,p);
      };
      graphicsState.ghostKey=state.ghostRequestKey='preview';
      state.telemetryReceivedAt=Date.now();refreshReplayActions();
      assert(!launch.disabled,'The saved preview has been drawn before review');
      launch.click();await tick();
      assert(!!releaseDraw&&!$('confirm-dialog').open&&sent.length===beforeLoad,'Review waits for the newly drawn execution pose');
      assert(card.isConnected&&launch.disabled&&$('operation-overlay').hidden,'Pending review stays on the current card without an import overlay');
      launch.click();
      state.telemetryReceivedAt=Date.now();releaseDraw();await tick();
      assert(loads===1&&prepared===1&&$('confirm-dialog').open&&state.teachLoadedId==='A'&&sent.length===beforeLoad&&$('teach-confirm-start').disabled,'One click loads, draws and reviews the saved trajectory without motion');
      $('teach-confirm-cancel').click();await tick();
      releaseDraw?.();await tick();
      modelView.renderOnce=()=>false;
      graphicsState.ghostKey=state.ghostRequestKey='preview';
      state.telemetryReceivedAt=Date.now();refreshReplayActions();
      releaseDraw=null;launch.click();await tick();
      releaseDraw?.();await tick();
      assert(releaseDraw&&!$('confirm-dialog').open&&launch.disabled&&sent.length===beforeLoad,'An undrawn pose cannot open confirmation or send a start');
    }finally{
      modelView=priorView;graphicsState.effectiveMode=mode;graphicsAvailabilityProblem=()=>'';api.request=request;
      releaseDraw?.();await tick();
    }
    assert(sent.length===beforeLoad,'Cancelling review cannot send motion');
    state.telemetry.write_enabled=false;refreshReplayActions();
    assert($('teach-play').textContent==='模拟回放','Write-disabled sessions explicitly label simulation');
    state.teachSelectedId='';state.telemetry.teach_replay=phase('','general');bindReplaySource(state.telemetry.teach_replay,'general');
    render();await tick();
    state.telemetryReceivedAt=Date.now();refreshReplayActions();
    assert(!$('teach-play').hidden&&!$('teach-play').disabled&&$('teach-preview-toggle').textContent==='模型预览','Unsaved recording has distinct model and execution buttons');
    assert(teachViewContext().execution==='general'&&teachControls(state.telemetry.teach_replay).canSave,'Unsaved ordinary teaching can prepare and save');
    assert(!$('teach-view-play')&&$('teach-view-repeat').closest('label').textContent.includes('循环预览'),'Only the timeline plays a model preview');
    assert($('teach-preview-values').closest('.teach-view-tools')&&!document.querySelector('.teach-record-preview #teach-preview-values'),'Preview readings stay with the model');
    let savedName='';
    teachNameDialog('保存示教轨迹','',async name=>{savedName=name;});
    const input=$('teach-name-input'),save=$('teach-name-okay');
    assert(save.disabled&&input===document.activeElement&&input.getBoundingClientRect().top>input.labels[0].getBoundingClientRect().bottom,'Save name has a separate label and focused field');
    input.value='   ';input.dispatchEvent(new Event('input'));assert(save.disabled,'Empty names stay disabled');
    input.value='  测试  ';input.dispatchEvent(new Event('input'));
    input.dispatchEvent(new CompositionEvent('compositionstart'));input.form.requestSubmit();
    assert(!savedName&&$('confirm-dialog').open,'IME candidate selection cannot submit a name');
    input.dispatchEvent(new CompositionEvent('compositionend'));input.form.requestSubmit();await tick();
    assert(savedName==='测试'&&!$('confirm-dialog').open,'Name saves trimmed once ready');
    const starts=sent.length;
    document.querySelector('[data-teach-rate="1"]').click();await tick();
    teachViewError('source 0..3 joint4 acceleration peak=10.136512 limit=5.400000 [verified_rate=0.61]');
    const alert=$('teach-plan-alert');
    assert(!alert.hidden&&alert.textContent.includes('第 4 关节加速度超限')&&alert.title.includes('joint4')&&alert.textContent.includes('10.137 rad/s²')&&alert.textContent.includes('5.400 rad/s²'),'Plan limit shows joint, measured peak and configured limit');
    assert($('teach-play').disabled&&$('teach-preview-toggle').disabled&&!$('teach-view-error').textContent.includes('peak='),'Rejected plan blocks replay and preview without duplicate diagnostics');
    $('teach-retry-rate').click();await tick();
    assert(alert.hidden&&$('teach-rate').value==='0.61' && sent.length===starts,'Verified rate regenerates without starting playback');
    const motion=state.telemetry.motion;
    state.telemetry.motion={state:'running'};refreshTeachEndpointState();
    assert($('teach-play').disabled && $('teach-start-reason').textContent.includes('等待机械臂稳定到位'),'A pending point move cannot start replay');
    state.telemetry.motion=motion;
    const reason=normalizeDialogError(new Error('replay requires a settled point motion or explicit hold'),'replay');
    assert(reason.summary.includes('尚未确认到位') && reason.raw.includes('point motion'),'Specific localized admission error retains original diagnostics');
    const current=teachViewContext();
    await loadTeachPosePreview(0);
    const diagnostics=$('teach-view-diagnostics'),trigger=$('teach-view-details');
    const scroll=trigger.closest('.workspace-preview-tools');
    scroll.scrollTop=scroll.scrollHeight;
    const layout=()=>[trigger.offsetLeft,trigger.offsetTop,scroll.scrollTop,scroll.scrollHeight].join('/');
    const closed=layout();
    trigger.click();
    assert(diagnostics.matches(':popover-open')&&diagnostics.textContent.includes('test_tcp')&&diagnostics.querySelectorAll('dd').length===2,'Plan checks show full diagnostic values in a separate scroll area');
    assert(layout()===closed,'Opening plan checks preserves the trigger location and tool scroll range');
    trigger.click();
    assert(!diagnostics.matches(':popover-open')&&layout()===closed,'Closing plan checks keeps the same anchors');
    trigger.click();
    clearTeachPlanPreview();
    assert(!diagnostics.matches(':popover-open')&&trigger.hidden,'Invalidating a plan dismisses its diagnostics');
    await loadTeachPosePreview(0);
    const plan=await prepareTeachPlan(current);
    state.telemetryReceivedAt=Date.now();
    assert(replayMayStart(), 'Fresh unsaved playback available '+replayStartProblem());
    document.querySelector('[data-workspace-preview]').open=true;
    refreshReplayActions();
    assert(!$('teach-play').disabled,'Execution button unlocks on fresh telemetry');
    state.telemetryReceivedAt=Date.now();
    $('teach-play').click();await tick();
    assert($('confirm-dialog').open&&$('confirm-dialog').textContent.includes('速度 '+plan.options.rate+'×'),'Ordinary confirmation displays the reviewed speed '+JSON.stringify([$('confirm-dialog').open,plan.options.rate,replayStartProblem(),$('confirm-dialog').innerText.slice(0,160)]));
    state.telemetryReceivedAt=Date.now();
    // HTMLDialogElement queues close events. A previous use of this shared
    // dialog can finish dispatching after this review is already on screen.
    $('confirm-dialog').dispatchEvent(new Event('close'));
    assert(reviewCurrent(current,plan)&&state.teachPreviewDirection===current.direction,'An earlier queued dialog close cannot revoke the current review');
    const table=$('confirm-dialog').querySelector('.table-scroll');
    assert(table.scrollWidth<=table.clientWidth+1,'Review shows all endpoint columns at desktop width');
    state.telemetryReceivedAt=Date.now()-500;refreshTeachEndpointState();
    assert($('teach-confirm-state').textContent.includes('反馈') && $('teach-confirm-start').disabled,'Stale feedback in the review visibly blocks execution');
    state.telemetryReceivedAt=Date.now();
    $('teach-released').click();
    assert(!$('teach-confirm-start').disabled,'Current review and fresh telemetry enable confirmed execution '+replayStartProblem());
    state.telemetryReceivedAt=Date.now();
    $('teach-confirm-start').click();await tick();
    assert(sent.at(-1)?.id===''&&sent.at(-1)?.plan_id===plan.plan_id,'Unsaved recording submits its own verified plan '+JSON.stringify(sent.at(-1)));
    state.telemetry.teach_replay=phase('','general');
    state.session.replay_unknown=true;refreshReplayActions();
    assert($('teach-play').disabled&&$('teach-start-reason').textContent.includes('未知'),'Unknown admission blocks duplicate starts');
    delete state.session.replay_unknown;
    const originalModel=state.modelData, priorStarts=sent.length;
    state.modelData={native:{config:{joint_names:names,urdf_fingerprint:'mock'}},model:{joints:[]}};
    const draft=teachCompositionState();
    draft.editing=true;draft.visits=[0,.02].map((q,i)=>({name:['取','放'][i],q:names.map(()=>q),id:'v'+i,stop:false,dwell_s:0}));
    assert(!loadAfterCompositionSave(),'Saving a sequence preserves any unsaved teaching record');
    state.telemetry.teach_replay={phase:'idle'};state.replaySource=null;
    refreshTeachReplayPanel();await tick();
    assert($('teach-composition-save').textContent==='保存并载入','Sequence names its connected save action');
    $('teach-composition-save').click();
    $('teach-name-input').value='取放';$('teach-name-input').dispatchEvent(new Event('input'));$('teach-name-okay').click();await tick();
    assert(state.teachSelectedId==='poses'&&state.teachLoadedId==='poses'&&sent.length===priorStarts,'Saving loads the sequence without starting it');
    assert(!document.querySelector('.teach-path-details').open&&document.querySelector('.teach-saved-visits').textContent.includes('取 → 放'),'Sequence review prioritizes the ordered poses');
    state.modelData=originalModel;
  }
 } finally {
    delete document.documentElement.dataset.reduceMotion;
    graphicsAvailabilityProblem=graphics;api.request=original;
 }
 return {checks};
}
const timeout=setTimeout(()=>{console.error('Interaction-flow fixture timed out');app.exit(1);},60000);
app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1300,height:900,show:false,webPreferences:{preload:fixture.preload,contextIsolation:true,sandbox:false}});
 const errors=[];
 win.webContents.on('console-message',(_e,_level,message)=>{if(message.includes('Uncaught'))errors.push(message);});
 await win.loadFile(fixture.index);await new Promise(r=>setTimeout(r,250));
 await win.webContents.executeJavaScript('term?.dispose();term=null;fit=null;window.Terminal=undefined;void 0;');
 const result=await win.webContents.executeJavaScript(`(${verify})()`);
 if(errors.length)throw Error(errors.join(' / '));
 fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(result,null,2));
 console.log('INTERACTION_FLOW_PASS '+JSON.stringify({checks:result.checks.length,report:path.join(output,'report.json')}));
 clearTimeout(timeout);win.destroy();app.quit();
}).catch(error=>{console.error(error.stack);app.exit(1);});
