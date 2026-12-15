/* Production workspace navigation with real read-only Profile/URDF fixtures.
 * node_modules/.bin/electron --no-sandbox scripts/verify-workspace-navigation.cjs
 * No hardware connection or robot command is available to this fixture.
 */
const {app,BrowserWindow}=require('electron');
const fs=require('node:fs'),path=require('node:path');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const arg=process.argv.indexOf('--out'),output=path.resolve(arg<0?'/tmp/serialarm-workspace-navigation':process.argv[arg+1]);
if(!output.startsWith('/tmp/'))throw Error('Fixture output must be inside /tmp');
const fixture=buildFixture(path.join(output,'fixture'),{commissioning:true,model:true,fixedPointRecord:true});
app.setPath('userData',path.join(output,'electron-userdata'));
function seedWorkspace(page='lifecycle',tab='control') {
 const data=window.studioUiData;state.studioHardwareSection='driver';state.studioHardwareObject='driver';
 Object.assign(state,{page,workbenchTab:tab,language:'zh-CN',theme:'light',config:{...data.commissioning.config},info:structuredClone(data.info),profileEditor:structuredClone(data.commissioning.editor),capabilityProfile:structuredClone(data.commissioning.editor),profileGroup:'hardware',profileDirty:false,profileCenterView:'edit',profileReviewSelection:null,profileRawInputs:{},profileFieldErrors:{},modelData:structuredClone(data.model),modelSelection:data.model.model.links[0].name,modelPositions:data.model.native.state.positions.slice(),readiness:structuredClone(data.commissioning.MIT),session:{state:'idle'},telemetry:null,telemetryHistory:[],admittance:null,calibrationEntry:'gain',calibrationToolSelected:{teaching:null,gain:null,gravity:null,dynamics:null},gainPurposeSelections:{},onboarding:null,commissioningDrafts:{},commissioningResults:{},commissioningContext:null,studioHardwareObject:'driver',studioEvents:[],studioEventId:'',studioEventFilter:'all',studioObservedJoint:'',studioObservedSignal:'pos',studioObservedTime:null,teachTrajectories:[],teachSelectedId:'',driverInspection:{plugin:'serial_arm_hardware_damiao',available:true,drivers:[{plugin:'serial_arm_hardware_damiao',available:true,label:'Damiao'}]}});
 graphicsState.effectiveMode='rescue';renderedPage='';renderedPageViewKey='';shell();
}
async function verifyWorkspaces(){
 const checks=[],assert=(ok,name,evidence)=>{if(!ok)throw Error(name+' '+JSON.stringify(evidence));checks.push({name,...(evidence?{evidence}:{})});};
 const tick=()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
 const sharedReference=()=>{
  const preview=document.querySelector('#studio-model-reference[data-layout-preview-managed]');
  const toggle=document.querySelector('[data-ref-toggle-slot] [data-layout-action="preview-toggle"]');
  return !!preview&&toggle?.getAttribute('aria-controls')===preview.id&&toggle.getAttribute('aria-expanded')===String(preview.open);
 };
 window.seedWorkspace('start');await tick();state.config.profile='';shell();await tick();
 assert(!$('railbody')&&!$('tabs')&&document.querySelector('.start-hero h1')?.textContent==='SerialArm Studio','The initial robot list has a branded entrance without disabled navigation');
 const search=$('library-search');
 search.focus();
 assert(getComputedStyle(search).outlineStyle==='none'&&getComputedStyle(search.parentElement).boxShadow!=='none','Robot search has one focus outline around the complete field');
 search.value='absent-profile-fixture';search.dispatchEvent(new Event('input'));
 assert(!document.querySelector('[data-library-empty]').hidden&&![...document.querySelectorAll('[data-library-row]')].some(row=>row.getClientRects().length),
  'Empty results never leave a clickable robot row');
 search.value='';search.dispatchEvent(new Event('input'));
 assert(document.querySelector('[data-library-empty]').hidden&&document.querySelector('[data-library-setup]')&&document.querySelector('[data-library-export]'),
  'Clearing search restores robot actions');
 window.seedWorkspace('description');await tick();
 assert($('description-home')&&!document.querySelector('.page-head .studio-parent'),'The creation wizard has one way back to the start page');
 const source=$('description-source');
 source.value='  '; source.dispatchEvent(new Event('input'));
 assert($('description-analyze').disabled&&$('description-browse').classList.contains('primary'),'An empty description prompts for a file');
 source.value='fixture.urdf';source.dispatchEvent(new Event('input'));
 assert(!$('description-analyze').disabled&&$('description-analyze').classList.contains('primary'),'A path enables analysis');
 for(const entry of studioUiData.library){
  window.seedWorkspace('start');state.config.profile='';state.profileEditor=null;render();await tick();
  document.querySelector(`[data-library-open="${CSS.escape(entry.id)}"]`).click();
  for(let frame=0;frame<90&&state.blockingBusy;frame++)await tick();
  await tick();
  assert(studioRouteKey()==='lifecycle'&&$('page').dataset.studioRoute==='lifecycle'&&state.config.profile===entry.profile&&!priorityErrorOpen,
   'A Profile row click opens commissioning without bubbling back to the startup route',{profile:entry.profile,route:studioRouteKey()});
 }
 window.seedWorkspace();await tick();
 assert(!!$('railbody')&&!!$('tabs'),'Profile selection restores the workspace');
 {
 const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
 await withPageProgress('fast',()=>Promise.resolve());await delay(170);
 assert(!$('page-wait'),'Fast navigation does not display progress');
 let releaseFirst,releaseLast;
 const first=withPageProgress('first',()=>new Promise(resolve=>releaseFirst=resolve));
 await delay(190);
 const wait=$('page-wait'),box=wait.getBoundingClientRect();
 assert(wait.matches(':modal')&&getComputedStyle(wait,'::backdrop').backdropFilter.includes('blur')&&
  Math.abs(box.x+box.width/2-innerWidth/2)<2&&Math.abs(box.y+box.height/2-innerHeight/2)<2,'A slow page uses a centered frosted progress dialog');
 const last=withPageProgress('last',()=>new Promise(resolve=>releaseLast=resolve));
 await delay(190);releaseFirst();await first;
 assert($('page-wait')?.open&&$('page-wait-label').textContent==='last','Stale completion cannot dismiss newer navigation');
 releaseLast();await last;
 try {await withPageProgress('failure',async()=>{await delay(180);throw Error('fixture');});}catch(error){if(error.message!=='fixture')throw error;}
 assert(!$('page-wait')&&!state.blockingBusy,'Navigation failure cleans up its dialog');
 await showProfilePicker();await tick();
 const input=$('picker-search'),wrapper=input.closest('.robot-manager-search');
 assert(document.activeElement===input&&getComputedStyle(input).outlineStyle==='none'&&getComputedStyle(wrapper).boxShadow!=='none','The picker encloses the magnifier and input with a single focus ring');
 $('profile-picker').close();
 }
 const routes=studioSections().map(item=>item[4]);
 assert(JSON.stringify(routes)===JSON.stringify(['lifecycle','profile_setup','models','observation','hardware','motion','integration'])&&document.querySelectorAll('[data-studio-section]').length===7,'Two workflow entries and five workspaces are rendered in their navigation order');
 for(const route of routes){
  const marker=route==='profile_setup'?document.querySelector('#railbody > .studio-segment-indicator'):null;
  const start=marker?.getBoundingClientRect().top;
  const navigating=studioNavigate(route);
  if(marker){
   let travelled=false;
   for(let frame=0;frame<60&&!travelled;frame++){
    await tick();
    const row=document.querySelector('[data-studio-section="profile_setup"].active');
    if(!row)continue;
    const y=marker.getBoundingClientRect().top,target=row.getBoundingClientRect().top;
    travelled=y>Math.min(start,target)+1&&y<Math.max(start,target)-1;
   }
   assert(travelled&&document.querySelector('#railbody > .studio-segment-indicator')===marker,'A single sidebar highlight travels between routes');
  }
  await navigating;await tick();
  const active=[...document.querySelectorAll('[data-studio-section].active')];
  assert(studioRouteKey()===route&&active.length===1&&active[0].dataset.studioSection===studioSection(),'Workspace route and selected navigation agree: '+route,{actual:studioRouteKey()});
 }
 const waitForPage=async route=>{
  for(let frame=0;frame<120&&(pendingNavigation||state.blockingBusy||$('page').dataset.studioRoute!==route);frame++)await tick();
  await tick();
  assert(studioRouteKey()===route&&$('page').dataset.studioRoute===route,'Workbench navigates to '+route,{actual:studioRouteKey(),rendered:$('page').dataset.studioRoute});
 };
 const key=(key,modifiers)=>document.dispatchEvent(new KeyboardEvent('keydown',{key,bubbles:true,...modifiers}));
 await studioNavigate('stations');
 assert(document.querySelector('#breadcrumb [data-studio-route="library"]')&&document.querySelector('.tree-label[data-studio-route="library"][aria-current="location"]'),
  'Robot groups have the same parent in the breadcrumb and sidebar');
 document.querySelector('#breadcrumb .current-crumb').click();
 assert([...document.querySelectorAll('#wb-siblings [data-jump]')].map(node=>node.dataset.jump).join(',')==='stations,description',
  'The robot group menu offers the same siblings as the robot manager');
 $('wb-siblings').hidePopover();
 key('ArrowUp',{altKey:true});await waitForPage('library');
 await studioNavigate('profile_setup');
 await studioNavigate('models');
 {
  const pending=holdSetupInspection();
  try{
   key('ArrowLeft',{altKey:true});
   await pending.started;
   render(); // A session refresh can redraw the source before inspection finishes
  } finally {pending.restore();}
  await waitForPage('profile_setup');
  assert(!document.querySelector('[data-history="1"]').disabled,'A redraw during Back keeps the Forward destination');
  key('ArrowRight',{altKey:true});await waitForPage('models');
 }
 key('k',{ctrlKey:true});
 assert($('wb-search').hasAttribute('data-studio-spring-dialog'),'Keyboard search uses the common dialog spring');
 assert($('wb-search').open&&document.activeElement===$('wb-query'),'Search shortcut opens and focuses the command dialog');
 await tick();
 {
  const results=$('wb-results'),plate=results.querySelector(':scope > .studio-segment-indicator');
  const start=plate.getBoundingClientRect().top;
  $('wb-query').dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowDown',bubbles:true,cancelable:true}));
  await tick();
  const mid=plate.getBoundingClientRect().top;
  assert(mid>start&&mid<results.querySelector('button.selected').getBoundingClientRect().top,'Keyboard search moves its highlight to the next result');
 }
 for(const term of ['标定数据采集','标定轨迹录制','Calibration data acquisition']){
  $('wb-query').value=term;
  $('wb-query').dispatchEvent(new Event('input'));
  assert($('wb-results').querySelector('[data-jump="calibration:teaching"]')?.textContent.includes('标定轨迹录制'),'Current and previous names find the path recorder '+term);
 }
 $('wb-query').value='kinematics';
 $('wb-query').dispatchEvent(new Event('input'));
 $('wb-query').dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',bubbles:true}));
 await waitForPage('kinematics');
 const tables=[...document.querySelectorAll('.wb-matrix table')];
 const native=state.modelData.native, n=native.config.joint_names.length;
 const expected=[native.state.tool_jacobian,native.state.mass_matrix,[native.state.gravity]];
 assert(tables.length===3&&tables.every((table,i)=>{
  const rows=[...table.tBodies[0].rows];
  return rows.length===[6,n,1][i]&&rows.every((row,r)=>row.cells.length===n+1&&
   [...row.cells].slice(1).every((cell,c)=>Number(cell.title)===expected[i][r][c]));
 }),'Jacobian, mass and gravity tables preserve every value from the native probe');
 {
  const matrixPlates=tables.map(table=>table.parentElement.querySelector(':scope > .studio-segment-indicator'));
  const starts=matrixPlates.map(marker=>marker.getBoundingClientRect().left);
  tables[0].querySelector('button[data-matrix-axis="1"]').click();
  await tick();
  assert(matrixPlates.every((marker,i)=>{
   const box=marker.getBoundingClientRect(),end=tables[i].querySelector('th[data-matrix-axis="1"]').getBoundingClientRect();
   return box.left>starts[i]&&box.left<end.left&&Math.abs(box.height-tables[i].getBoundingClientRect().height)<1;
  }),'Each matrix moves one full-height column highlight');
 }
 assert(tables.every(table=>table.querySelector('button[data-matrix-axis="1"]').getAttribute('aria-pressed')==='true'),'Matrix joint selection stays aligned across tables');
 key('ArrowLeft',{altKey:true});await waitForPage('models');
 key('ArrowRight',{altKey:true});await waitForPage('kinematics');
 document.querySelector('#breadcrumb [data-studio-route="models"]').click();
 await waitForPage('models');
 assert(document.querySelector('.wb-resume')?.dataset.studioRoute==='kinematics','The section resumes the last visited task');
 // A path change can leave unavailable tasks in both directions of history
 await studioNavigate('calibration:gain');
 await studioNavigate('motion');
 state.readiness=structuredClone(studioUiData.commissioning.CSP);render();await tick();
 assert(!document.querySelector('[data-studio-route="calibration:gain"]')&&document.querySelector('[data-studio-route="calibration:response"]'),
  'CSP hides MIT tuning in the directory and navigation');
 key('k',{ctrlKey:true});
 assert($('wb-results').querySelector('[data-jump="calibration:gravity_consistency"]')&&!$('wb-results').querySelector('[data-jump="calibration:gravity_verify"]'),
  'Search exposes the CSP consistency check without offering MIT gravity verification');
 $('wb-search').close();
 document.querySelector('[data-history="-1"]').click();await waitForPage('models');
 key('ArrowRight',{altKey:true});await waitForPage('motion');
 state.readiness=structuredClone(studioUiData.commissioning.MIT);render();await tick();
 key('ArrowLeft',{altKey:true});await waitForPage('calibration:gain');
 await studioNavigate('models');
 await openSettings();await waitForPage('settings');
 {
  const mode=graphicsState.requestedMode;
  const cardRect=selector=>document.querySelector('#graphics-settings-body .graphics-mode-options > '+selector).getBoundingClientRect();
  const first=cardRect('.graphics-mode-option.active');
  graphicsState.requestedMode=mode==='normal'?'rescue':'normal';
  refreshGraphicsPanels();await tick();
  const last=cardRect('.graphics-mode-option.active'),between=cardRect('.studio-segment-indicator');
  const axis=first.left===last.left?'top':'left';
  assert(between[axis]>Math.min(first[axis],last[axis])&&between[axis]<Math.max(first[axis],last[axis]),'Graphics selection slides across rebuilt settings cards');
  graphicsState.requestedMode=mode;refreshGraphicsPanels();
 }
 const lines=[...document.querySelectorAll('.wb-display-options .font-ligature-setting')];
 assert(lines.length===5&&lines.every((line,i)=>(parseFloat(getComputedStyle(line).borderTopWidth)>0)===(i>0)&&parseFloat(getComputedStyle(line).borderBottomWidth)===0),
  'Display options share a single divider without doubled row borders',lines.map(line=>[getComputedStyle(line).borderTopWidth,getComputedStyle(line).borderBottomWidth]));
 for(const key of ['reduceMotion','showGrid','showTcp','tcpGimbal']){
  const toggle=$('wb-'+key),before=toggle.checked;toggle.click();
  assert(document.documentElement.dataset[key]===String(!before)&&localStorage.getItem('studio-'+key)===String(!before),'Display option updates immediately and persists: '+key);
  toggle.click();
 }
 await studioNavigate('about');await waitForPage('about');
 await openSettings();await openSettings();await waitForPage('models');
 await studioNavigate('integration');
 {
  const original=api.request, originalInfo=state.info;
  const requests=[];
  try {
   const info=structuredClone(state.info);
   info.available.rl=true;info.adapter_status.rl={installed:true,configured:true};
   info.model_identity={base_frame:'base_link',tool_frame:'tool0',joint_names:state.modelData.native.config.joint_names};
   info.fingerprint='rl-fixture';state.info=info;render();
   api.request=async(name,payload)=>{
    if(name!=='rl_compare')return original(name,payload);
    requests.push(payload);
    return {rl_version:'0.7.0',base_frame:'base_link',tool_frame:'tool0',within_tolerance:true,position_error_m:0,rotation_error_rad:0,jacobian_error:1e-15};
   };
   assert(!!document.querySelector('.studio-integration [data-studio-route="rl"]'),'Integration directory includes Robotics Library');
   await document.querySelector('.studio-integration [data-studio-route="rl"]').onclick();await waitForPage('rl');
   assert(!!document.querySelector('#breadcrumb [data-studio-route="integration"]')&&!!document.querySelector('#railbody [data-studio-route="rl"]')&&!$('launch-session'),'RL is a navigable offline tool and has no process launcher');
   await $('model-rl-check').onclick();
   assert(requests.length===1&&requests[0].fingerprint===info.fingerprint&&JSON.stringify(requests[0].positions)===JSON.stringify(state.modelPositions)&&
     $('model-rl-result').querySelector('.passed')&&$('model-rl-result').querySelectorAll('b').length===3,'RL uses current preview and reports three metrics',{requests,model:!!state.modelData,positions:state.modelPositions,html:$('model-rl-result').innerHTML});
   state.session.state='running';statusUI();
   assert($('model-rl-check').disabled,'Active session blocks RL');
   state.session.state='idle';statusUI();
   assert(!$('model-rl-check').disabled,'End of session restores offline RL without reloading the page');
   state.session.state='idle';state.info.available.rl=false;state.info.adapter_status.rl.installed=false;render();
   assert($('model-rl-check').disabled&&document.querySelector('.rl-comparison').textContent.includes('--with-rl'),'Missing RL has an installation hint');
   await studioNavigate('integration');
   key('k',{ctrlKey:true});$('wb-query').value='robotics library';$('wb-query').dispatchEvent(new Event('input'));
   assert($('wb-results').querySelector('[data-jump="rl"]'),'English search locates RL in Chinese UI');
   $('wb-query').dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',bubbles:true}));await waitForPage('rl');
   assert(requests.length===1,'Navigation never executes RL automatically');
  } finally {api.request=original;state.session.state='idle';state.info=originalInfo;}
  await studioNavigate('integration');
 }
 await document.querySelector('.studio-integration [data-studio-route="run:hardware"]').onclick();
 assert(studioRouteKey()==='run:hardware'&&document.getElementById('launch-session').disabled,'Missing optional ROS2 is shown on its integration page and cannot be launched');
 document.querySelector('#page [data-studio-route="delivery"]').click();await waitForPage('delivery');
 document.querySelector('.integration-record-links [data-studio-route="calibration:dynamics"]').click();await waitForPage('calibration:dynamics');
 assert(document.querySelector('[data-studio-route-return]')?.textContent.includes(studioPageLabel('delivery')),
  'Dynamics reached from delivery distinguishes the source page from the parent directory');
 document.querySelector('[data-studio-route-return]').click();await waitForPage('delivery');
 await studioNavigate('geometry');
 const waitForGeometryRoute=async route=>{
  for(let frame=0;frame<90&&$('page').dataset.studioRoute!==route;frame++)await tick();
  await tick();
 };
 document.querySelector('.studio-directory-link[data-studio-route="geometry:fixed"]').click();
 await waitForGeometryRoute('geometry:fixed');
 assert(studioRouteKey()==='geometry:fixed'&&document.querySelector('#geometry-frame').options.length>0&&document.querySelector('[data-task-stage=training]'),'The model directory reaches the real fixed-point setup and stages');
 assert(document.querySelector('#breadcrumb [data-studio-route="geometry"]')&&document.querySelector('.studio-parent[data-studio-route="geometry"]')&&!document.querySelector('#breadcrumb [data-studio-route="geometry-fixed"]'),'Fixed-point calibration returns directly to Geometry & positioning');
 const archived=$('geometry-saved-experiments');
 assert(archived&&!archived.open,'Saved experiments are accessible from a closed disclosure in the fixed-point workspace');
 archived.querySelector('summary').click();
 await tick();
 refreshGeometryPanel();
 document.querySelector('[data-studio-geometry-record]').click();
 await waitForGeometryRoute('geometry:record');
 assert(state.geometryState?.read_only&&document.querySelector('.studio-geometry-record [data-studio-reveal]')&&!$('geometry-begin'),'Saved geometry opens its read-only result after a panel refresh');
 const archiveId=state.geometryRecordId;
 await studioNavigate('models');await studioNavigate('geometry:fixed');
 key('ArrowLeft',{altKey:true});await waitForPage('models');
 key('ArrowLeft',{altKey:true});await waitForPage('geometry:record');
 assert(state.geometryRecordId===archiveId&&state.geometryState.read_only,'Back restores the exact archived experiment');
 key('ArrowRight',{altKey:true});await waitForPage('models');
 key('ArrowRight',{altKey:true});await waitForPage('geometry:fixed');
 assert(!state.geometryRecordId,'Forward preserves the live workspace after leaving an archive');
 key('ArrowLeft',{altKey:true});await waitForPage('models');
 key('ArrowLeft',{altKey:true});await waitForPage('geometry:record');
 document.querySelector('.studio-parent[data-studio-route="geometry:fixed"]').click();
 await waitForGeometryRoute('geometry:fixed');
 assert(!state.geometryRecordId&&$('geometry-frame')&&$('geometry-saved-experiments'),'Returning from an archived result restores the current fixed-point workspace');
 document.querySelector('.studio-parent[data-studio-route="geometry"]').click();
 await waitForGeometryRoute('geometry');
 assert(document.querySelector('.wb-resume')?.dataset.studioRoute==='geometry:fixed','Nested geometry directory resumes its last available task');
 assert(studioRouteKey()==='geometry'&&await studioNavigate('geometry-fixed')&&$('page').dataset.studioRoute==='geometry:fixed','The former fixed-point route resolves directly to the experiment');
 assert(sharedReference(),'Fixed-point geometry uses the shared model comparison and heading control');
 // Model rescue must not recurse through dependent-action/layout refresh.
 for(const page of ['profile_setup','hardware','lifecycle']){
  window.seedWorkspace(page);if(page==='lifecycle')onboardingOpenTask('model_connection');await tick();
  assert(sharedReference(),'Context workspace uses the shared model comparison and heading control: '+page);
  const disclosure=document.querySelector('[data-workspace-preview]');disclosure.open=true;syncWorkspaceLayout();
  const host=document.querySelector('#workbench-viewport');assert(!!host,'Context workspace owns a real preview host: '+page);
  await mountWorkbenchView();const panel=host.querySelector('[data-graphics-panel]');
  assert(!!panel,'Rescue mode reports its state in the real model host: '+page);
  for(let i=0;i<4;i++){syncWorkspacePreviewVisibility();refreshGraphicsDependentActions();await mountWorkbenchView();}
  assert(host.querySelector('[data-graphics-panel]')===panel,'Repeated rescue refresh keeps one panel and terminates: '+page);
  const realUpdate=updateWorkbenchModel;let updates=0;
  try{updateWorkbenchModel=()=>{updates++;};updateWorkbenchLive();}finally{updateWorkbenchModel=realUpdate;}
  assert(updates===1,'Live updates reach context model: '+page,{updates});
 }
 window.seedWorkspace('profile_setup');await tick();
 const previewToggle=document.querySelector('[data-profile-toggle-model]'),profilePreview=document.querySelector('[data-workspace-preview]');
 assert(previewToggle&&profilePreview,'Parameter heading exposes the reference model control');
 if(!profilePreview.open){previewToggle.click();await tick();}
 previewToggle.click();await tick();assert(!profilePreview.open&&previewToggle.getAttribute('aria-expanded')==='false'&&previewToggle.textContent.includes('模型对照'),'Parameter heading collapses the model and updates its label');
 previewToggle.click();await tick();assert(profilePreview.open&&previewToggle.getAttribute('aria-expanded')==='true'&&previewToggle.textContent.includes('模型对照'),'Parameter heading opens the reference model');
 const summary=profilePreview.querySelector(':scope > summary');
 summary.focus();summary.click();await tick();
 assert(!profilePreview.open&&document.activeElement===previewToggle,'Collapsing the parameter preview restores focus to its visible heading control');
 const previewDeadline=performance.now()+1500;
 while(profilePreview.hasAttribute('data-layout-preview-moving')&&performance.now()<previewDeadline)await new Promise(requestAnimationFrame);
 assert(getComputedStyle(profilePreview).visibility==='hidden','Collapsed parameter preview stays out of the way');
 window.seedWorkspace('calibration');await tick();
 assert(sharedReference(),'Calibration uses the shared model comparison and heading control');
 window.seedWorkspace('workbench','monitor');await tick();
 assert(sharedReference(),'Workbenches use the shared model comparison and heading control');
 {
  const page=$('page'),dock=$('studio-model-reference'),task=page.querySelector('.workbench-task');
  const alpha=()=>Number(getComputedStyle(page).opacity);
  state.workbenchTab='control';render();
  const start=alpha();
  assert(page.hasAttribute('data-studio-content-enter')&&!page.querySelector('[data-studio-content-enter]')&&
   dock.isConnected&&task.isConnected&&page.contains(dock)&&page.contains(task),'Changing workbench routes fades the retained dock, controls and task together');
  await new Promise(requestAnimationFrame);
  const before=alpha();
  state.workbenchTab='monitor';render();
  const after=alpha();
  assert(start<1&&before>=start&&(before>=.9||Math.abs(before-after)<.001),'Rapid route reversal keeps the visible opacity',{start,before,after});
  for(let n=0;page.hasAttribute('data-studio-content-enter')&&n<80;n++)await new Promise(requestAnimationFrame);
  render();
  assert(alpha()===1&&!page.hasAttribute('data-studio-content-enter'),'An ordinary workbench refresh does not replay the fade');
 }
 const name=state.profileEditor.joint_names[0];
 state.session={state:'running',mode:'workbench'};
 state.telemetry={valid:true,robot_state:'INACTIVE',joint_names:[name,state.profileEditor.joint_names[1]],joint:{pos:[.1,.2],vel:[.2,.3],tor:[.3,.4],ref_pos:[.4,.5],residual_raw:[.5,.6]},monotonic_ns:3e9,feedback_age_ms:0,observer_valid:true};
 state.telemetryReceivedAt=Date.now();state.telemetryHistory=[1,2,3].map(time=>({...structuredClone(state.telemetry),monotonic_ns:time*1e9}));
 state.studioObservedJoint=name;render();await tick();
 {
  const body=$('monitor-joint-body'),observed=body.closest('.table-scroll').querySelector(':scope > .studio-segment-indicator');
  const top=node=>node.getBoundingClientRect().top-body.getBoundingClientRect().top;
  const from=top(observed),samples=[];
  body.rows[1].click();
  for(let frame=0;frame<60;frame++){
   await new Promise(requestAnimationFrame);
   samples.push(top(observed));
   if(frame===1)updateWorkbenchLive();
   if(frame>1&&Math.abs(top(observed)-top(body.rows[1]))<.2)break;
  }
  const end=top(body.rows[1]);
  assert(observed.isConnected&&samples.some(y=>y>from+.1&&y<end-.1)&&Math.abs(samples.at(-1)-end)<.2,
   'Observed joint slides between rows while telemetry refreshes',{from,end,samples,joint:state.studioObservedJoint});
  body.rows[0].click();await tick();
 }
 const draw=studioDrawObservationChart;let redraws=0;
 try{studioDrawObservationChart=()=>{redraws++;};updateWorkbenchLive();}finally{studioDrawObservationChart=draw;}
 assert(redraws===1,'Monitor telemetry triggers a chart repaint',{redraws});
 const signal=document.querySelector('#studio-observed-signal'),canvas=document.querySelector('#workbench-chart'),value=()=>document.querySelector('#studio-observation-value').textContent;
 signal.value='tor';signal.dispatchEvent(new Event('change',{bubbles:true}));
 assert(value().includes('0.30000'),'Torque chart reads joint.tor',{value:value()});
 signal.value='pos';signal.dispatchEvent(new Event('change',{bubbles:true}));
 assert(value().includes('0.10000')&&value().includes('0.40000'),'Position chart compares joint.pos with joint.ref_pos',{value:value()});
 canvas.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowLeft',bubbles:true,cancelable:true}));
 assert(state.studioObservedTime===2&&value().includes('1.000 s'),'Keyboard moves the shared time cursor by one recorded sample',{time:state.studioObservedTime,value:value()});
 signal.value='tor';signal.dispatchEvent(new Event('change',{bubbles:true}));
 assert(state.studioObservedTime===2&&value().includes('1.000 s')&&value().includes('0.30000'),'Changing signal preserves the selected timestamp');
 canvas.dispatchEvent(new KeyboardEvent('keydown',{key:'ArrowRight',bubbles:true,cancelable:true}));
 assert(state.studioObservedTime===3,'Right arrow advances the time cursor');
 canvas.dispatchEvent(new KeyboardEvent('keydown',{key:'End',bubbles:true,cancelable:true}));
 assert(state.studioObservedTime===null&&value().includes('2.000 s'),'End restores the newest-sample cursor');
 const box=canvas.getBoundingClientRect(),plot=canvas.studioHistory;
 canvas.dispatchEvent(new PointerEvent('pointermove',{clientX:box.left+plot.left,clientY:box.top+80,bubbles:true}));
 assert(state.studioObservedTime===1&&value().includes('0.000 s'),'Pointer movement reads the same time cursor as keyboard control');
 const config={...state.config};state.config={...config,profile_file:'/fixture/shared_profiles.yaml',profile:'armA'};const keyA=studioTaskViewKey('gravity');state.config.profile='armB';const keyB=studioTaskViewKey('gravity');state.config=config;
 assert(keyA!==keyB,'Task-view preferences distinguish profiles in the same YAML file',{keyA,keyB});
 // Follow the real hardware object and shared-draft review controls.
 window.seedWorkspace('hardware');await tick();
 const editor=state.profileEditor,bus=Object.keys(editor.hardware.buses)[0],devicePath=['hardware','buses',bus,'device'],deviceId=devicePath.join('.');
 const savedBefore=JSON.stringify(profileSavedValues()),otherPath=['core','model','gravity_scale',editor.joint_names[0]];
 profileAssignPath(editor,otherPath,1.234567);state.profileDirty=true;
 const busButton=[...document.querySelectorAll('[data-studio-hardware-object]')].find(node=>node.dataset.studioHardwareObject==='bus:'+bus);busButton.click();
 const deviceField=[...document.querySelectorAll('[data-profile-field]')].find(node=>node.dataset.profileField===JSON.stringify(devicePath));
 assert(!!deviceField&&state.studioHardwareObject==='bus:'+bus,'Selecting a hardware object opens its actual shared parameter field');
 deviceField.value='/dev/unsaved-workspace';deviceField.dispatchEvent(new Event('input',{bubbles:true}));
 assert(state.profileEditor===editor&&profileGet(editor,devicePath)==='/dev/unsaved-workspace'&&profileChanges().some(item=>item.id===deviceId),'Hardware field input updates the authoritative unsaved draft');
 const renderedReview=[],prepareContentChange=window.serialArmStudio.prepareContentChange;
 window.serialArmStudio.prepareContentChange=(host,...args)=>{
  if(host.id==='page'&&state.page==='profile_setup')renderedReview.push(state.profileCenterView);
  prepareContentChange(host,...args);
 };
 try{await document.querySelector('[data-studio-review-scope]').onclick();}finally{window.serialArmStudio.prepareContentChange=prepareContentChange;}
 await tick();
 assert(renderedReview.length===1&&renderedReview[0]==='review','A deep link renders the final review once without flashing the parameter editor',renderedReview);
 assert(state.page==='profile_setup'&&state.profileCenterView==='review'&&JSON.stringify(state.profileReviewSelection)===JSON.stringify([deviceId]),'Hardware review opens parameter center with only the selected object change checked',{selection:state.profileReviewSelection});
 assert(profileGet(state.profileEditor,otherPath)===1.234567&&JSON.stringify(profileSavedValues())===savedBefore,'Object-scoped review preserves unrelated draft values and saved defaults');
 const unrelatedReview=[...document.querySelectorAll('[data-profile-review-field]')].find(node=>node.dataset.profileReviewField===otherPath.join('.'));
 assert(!!unrelatedReview&&!unrelatedReview.checked,'Unrelated changes remain visible and unchecked in the actual review controls');
 await document.querySelector('#profile-return-ready').onclick();await tick();
 assert(state.page==='hardware'&&state.studioHardwareObject==='bus:'+bus,'Returning from object review restores the originating hardware object');
 document.querySelector('[data-studio-hardware-object="driver"]').click();
 const frequencyId='core.control.runtime.ctrl_frequency_hz',frequencyField=[...document.querySelectorAll('[data-profile-field]')].find(node=>JSON.parse(node.dataset.profileField).join('.')===frequencyId);
 frequencyField.value=String(Number(frequencyField.value)+1);frequencyField.dispatchEvent(new Event('input',{bubbles:true}));
 await tick();
 document.querySelectorAll('.studio-workspace-task details').forEach(node=>node.open=true);
 await tick();
 const hardwareScroller=document.querySelector('.studio-page-body')?.scrollHeight>document.querySelector('.studio-page-body')?.clientHeight+1
  ? document.querySelector('.studio-page-body'):document.querySelector('.content');
 hardwareScroller.scrollTop=Math.min(120,hardwareScroller.scrollHeight-hardwareScroller.clientHeight);
 const hardwareScroll=hardwareScroller.scrollTop;
 assert(hardwareScroll>0,'Hardware review originates from a genuinely scrolled internal task pane',{scroll:hardwareScroll,height:hardwareScroller.clientHeight,contentHeight:hardwareScroller.scrollHeight});
 await document.querySelector('[data-studio-review-scope]').onclick();await tick();
 assert(JSON.stringify(state.profileReviewSelection)===JSON.stringify([frequencyId]),'Driver-object review excludes existing bus and model drafts',{selection:state.profileReviewSelection});
 await document.querySelector('#profile-return-ready').onclick();await tick();
 assert(state.page==='hardware'&&state.studioHardwareObject==='driver','Returning from driver review restores the driver task');
 assert(Math.abs(document.querySelector(hardwareScroller.matches('.content')?'.content':'.studio-page-body').scrollTop-hardwareScroll)<2,'Returning from parameter review restores the hardware task internal scroll position',{before:hardwareScroll,after:document.querySelector('.content').scrollTop});
 window.seedWorkspace('workbench','tuning');await tick();
 await studioReviewScope(['core.control.controller']);await tick();
 await document.querySelector('#profile-return-ready').onclick();await tick();
 assert(studioRouteKey()==='workbench:tuning','Shared response review returns to the tuning subpage');
 async function commissionSetupActions(){
  window.seedWorkspace('lifecycle');
  state.session={state:'running',mode:'workbench',session_id:'fixture-setup-session'};
  state.workbenchIdentity=state.session.session_id;
  onboardingOpenTask('mapping_safety','MIT');await tick();
  return [...document.querySelectorAll('[data-commissioning-task="mapping_safety"] [data-setup-target]')];
 }
 function holdSetupInspection(){
  const original=inspect;
  let entered,release,count=0;
  const started=new Promise(resolve=>{entered=resolve;});
  const gate=new Promise(resolve=>{release=resolve;});
  inspect=async(...args)=>{
   if(pendingNavigation?.page==='profile_setup'){count++;entered();await gate;}
   return original(...args);
  };
  return {started,release,get count(){return count;},restore(){release();inspect=original;}};
 }
 const safetySetupAction=actions=>actions.find(button=>JSON.parse(button.dataset.setupTarget).group==='safety');
 const taskActions=await commissionSetupActions();
 const mappingAction=taskActions.find(button=>JSON.parse(button.dataset.setupTarget).section==='mapping');
 const safetyAction=safetySetupAction(taskActions);
 assert(mappingAction&&safetyAction,'The real commissioning task exposes both parameter links');
 const landing=holdSetupInspection(),landingGroups=[];
 window.serialArmStudio.prepareContentChange=(host,...args)=>{
  if(host.id==='page'&&state.page==='profile_setup')landingGroups.push(state.profileGroup);
  prepareContentChange(host,...args);
 };
 try{
  const first=mappingAction.onclick();
  await landing.started;
  assert(safetyAction.isConnected&&document.querySelector('#page').dataset.studioRoute==='lifecycle','The second action is sent while the first request is still loading');
  const second=safetyAction.onclick();
  onEvent({event:'session',state:'stopping',mode:'workbench',session_id:'fixture-setup-session'});
  await tick();
  assert($('page').dataset.studioRoute==='lifecycle'&&state.session.state==='stopping'&&
   document.querySelector('[data-commissioning-task="mapping_safety"]')&&landingGroups.length===0,
   'A same-session event updates the visible commissioning page while parameters load',
   {route:$('page').dataset.studioRoute,session:state.session.state,landingGroups});
  landing.release();
  await Promise.all([first,second]);
  const content=document.querySelector('#page[data-studio-content-enter]');
  assert(content?.querySelector('.setup-main')&&!content.querySelector('[data-studio-content-enter]'),'The parameter heading and body share one page transition');
  let animated=false;
  for(let frame=0;content?.hasAttribute('data-studio-content-enter')&&frame<90;frame++){
   await new Promise(requestAnimationFrame);
   const style=getComputedStyle(content),progress=Number(style.opacity);
   if(style.translate!=='none'||style.transform!=='none')throw Error('Page entrance moved the workspace');
   animated ||= progress>0&&progress<1;
  }
  assert(animated&&!content.hasAttribute('data-studio-content-enter'),'The whole page fades through intermediate opacity and settles');
 }finally{
  landing.restore();window.serialArmStudio.prepareContentChange=prepareContentChange;
 }
 assert(landing.count===1&&JSON.stringify(landingGroups)===JSON.stringify(['safety'])&&state.profileGroup==='safety',
  'Rapid setup links share the pending load and paint the latest requested group exactly once',{inspects:landing.count,landingGroups});
 assert(state.setupReturn?.page==='lifecycle','The later action retains the original visible route as its way back');
 await document.querySelector('[data-commissioning-return]').onclick();await tick();
 assert(studioRouteKey()==='lifecycle'&&state.onboarding.task==='mapping_safety'&&document.activeElement===document.querySelector('.onboarding-task-heading'),
  'Returning from the latest setup link focuses the original commissioning task');
 for(const cancel of ['session replaced','visible route reselected']){
  const action=safetySetupAction(await commissionSetupActions()),pending=holdSetupInspection();
  try{
   const navigating=action.onclick();
   await pending.started;
   if(cancel==='session replaced'){
    onEvent({event:'session',state:'stopping',mode:'workbench',session_id:'fixture-replacement'});
   } else await document.querySelector('[data-studio-section="lifecycle"]').onclick();
   await tick();
   assert($('page').dataset.studioRoute==='lifecycle'&&state.page==='lifecycle',
    'The source stays visible while the destination is superseded',{cancel,route:$('page').dataset.studioRoute});
   pending.release();await navigating;await tick();
   assert($('page').dataset.studioRoute==='lifecycle'&&state.page==='lifecycle'&&state.profileGroup==='hardware'&&
    state.onboarding.task==='mapping_safety',
    'Late inspection does not paint a canceled parameter destination',{cancel,route:$('page').dataset.studioRoute,group:state.profileGroup});
  }finally{pending.restore();}
 }
 // Event explanation consumes the same typed/string fault descriptions as alerts.
 window.seedWorkspace('workbench','monitor');await tick();
 state.session={state:'running',mode:'workbench',session_id:'fixture-events'};state.telemetry={robot_state:'INACTIVE'};
 studioRecordEvent({event:'telemetry',session_id:'fixture-events',data:{robot_state:'FAULT',joint_names:[name],fault:{code:'SAFETY_FAULT',safety_code:'JOINT_POS_LIMIT',joint_name:name,value:3.2,limit:2.8}}});
 const fault=state.studioEvents[0];assert(fault?.kind==='fault'&&typeof fault.detail.description==='string','Fault events retain the real runtime fault description');
 await studioNavigate('events');await tick();
 const facts=document.querySelector('.studio-event-facts'),explanation=localizedError(fault.detail.description);
 assert(facts?.textContent.includes(explanation)&&facts.textContent.includes(name),'Event detail displays the concrete limit cause outside raw diagnostics',{text:facts?.textContent});
 const observationLink=document.querySelector('.studio-record-detail [data-studio-route="workbench:monitor"]');
 assert(!!observationLink&&!!document.querySelector('.studio-record-detail [data-studio-route="diagnostics"]'),'Event detail offers real observation and diagnostic navigation controls');
 await observationLink.onclick();await tick();assert(studioRouteKey()==='workbench:monitor','Event observation control navigates to the real monitor');
 document.querySelector('[data-studio-route-return]').click();await waitForPage('events');
 document.querySelector('.studio-record-detail [data-studio-route="diagnostics"]').click();await waitForPage('diagnostics');
 assert($('check-now')&&document.querySelector('#breadcrumb [data-studio-route="hardware"]'),
  'The diagnostic link opens communication checks in hardware');
 document.querySelector('[data-studio-route-return]').click();await waitForPage('events');
 assert(document.querySelector('[data-studio-event-detail]')?.dataset.studioEventDetail===fault.id,'Returning from diagnostics restores the fault detail');
 await studioNavigate('workbench:monitor');
 state.workbenchIdentity='fixture-events';state.lastSessionExit={error:'previous accepted exit',exit_code:0};
 const eventsBefore=state.studioEvents.length,lastExitBefore=JSON.stringify(state.lastSessionExit);
 onEvent({event:'session',state:'exited',mode:'workbench',session_id:'expired-session',reason:'stale exit',exit_code:1});
 assert(state.studioEvents.length===eventsBefore&&state.session.session_id==='fixture-events'&&state.session.state==='running'&&JSON.stringify(state.lastSessionExit)===lastExitBefore,'Expired session exits cannot add an event or overwrite the active session exit context');
 onEvent({event:'session',state:'exited',mode:'workbench',session_id:'fixture-events',reason:'accepted exit',exit_code:0});
 assert(state.studioEvents.length===eventsBefore+1&&state.studioEvents[0].detail.session_id==='fixture-events'&&state.session.state==='exited'&&state.lastSessionExit.error==='accepted exit','Accepted session exits update both the event list and exit context');
 // Adopting a measured gain candidate changes the shared draft, never the session.
 window.seedWorkspace();await tick();
 state.profileEditor=structuredClone(window.studioUiData.editor);state.telemetry={robot_state:'INACTIVE'};
 const candidate=structuredClone(window.studioUiData.candidate);candidate.urdf_fingerprint=state.modelData.native.config.urdf_fingerprint;
 state.calibrationToolSelected.gain={directory:'/offline/candidate',gain_candidate:candidate};
 const purposes=Object.keys(gainCandidateGroups(candidate)).filter(key=>['rigid','compliant','drag'].includes(key)&&gainCandidatePurposeAvailable(candidate,key));
 assert(purposes.length>0,'Fixture contains measured gain uses for adoption');
 state.gainPurposeSelections={[gainSelectionKey(candidate)]:[purposes[0]]};
 const gainSavedBefore=JSON.stringify(profileSavedValues()),runtimeBefore=JSON.stringify(state.telemetry),gainBus=Object.keys(state.profileEditor.hardware.buses)[0];
 state.profileEditor.hardware.buses[gainBus].device='/dev/unrelated-gain-draft';state.profileDirty=true;
 const callsBefore=(await api.fixtureCalls()).length,changed=await studioAdoptGainDraft({review:false});
 assert(changed.length>0&&state.profileReviewSelection.length>0&&state.profileReviewSelection.every(path=>path.startsWith('core.control.')),'Measured gain adoption scopes review to its selected control fields');
 assert(state.profileEditor.hardware.buses[gainBus].device==='/dev/unrelated-gain-draft'&&JSON.stringify(profileSavedValues())===gainSavedBefore&&JSON.stringify(state.telemetry)===runtimeBefore,'Gain adoption preserves unrelated drafts, saved defaults and runtime values');
 assert((await api.fixtureCalls()).length===callsBefore,'Gain adoption issues no device or disk-save request');
 // The shared spring engine animates pointer feedback while navigation remains responsive.
 window.seedWorkspace('workbench','tuning');await tick();
 const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
 const waitFrames=async predicate=>{for(let frame=0;frame<60&&!predicate();frame++)await new Promise(requestAnimationFrame);};
 const side=document.querySelector('.sidebar'),tabGroup=document.querySelector('.response-workspace-tabs');
 await sleep(80);
 const navToggle=document.querySelector('[data-layout-action="focus"]');
 assert(navToggle?.closest('.titlebar')?.firstElementChild===navToggle&&side.id===navToggle.getAttribute('aria-controls'),'Main navigation is controlled from the left edge of the title bar');
 assert(side.querySelectorAll('#railbody > .studio-segment-indicator').length===1&&!!tabGroup.querySelector(':scope > .studio-segment-indicator'),'Main navigation and response tabs each use a single spring indicator');
 const pressButton=document.querySelector('[data-response-view="parameters"]');
 pressButton.dispatchEvent(new PointerEvent('pointerdown',{button:0,bubbles:true}));
 await waitFrames(()=>(Number.parseFloat(getComputedStyle(pressButton).scale)||1)<.999);
 const down=Number.parseFloat(getComputedStyle(pressButton).scale)||1;
 const pressDetails={down,attached:pressButton.isConnected,disabled:pressButton.disabled,visible:!document.hidden,focused:document.hasFocus(),reduced:matchMedia('(prefers-reduced-motion: reduce)').matches,inline:pressButton.style.scale};
 pressButton.dispatchEvent(new PointerEvent('pointerup',{button:0,bubbles:true}));
 await waitFrames(()=>(Number.parseFloat(getComputedStyle(pressButton).scale)||1)>.999);
 assert(down<.999&&(Number.parseFloat(getComputedStyle(pressButton).scale)||1)>.999,'Secondary tab press springs and returns on pointer release',pressDetails);
 document.documentElement.dataset.reduceMotion='true';
 pressButton.dispatchEvent(new KeyboardEvent('keydown',{key:' ',bubbles:true}));await sleep(50);
 assert((Number.parseFloat(getComputedStyle(pressButton).scale)||1)>.999,'Reduced motion skips press movement while controls remain available');
 delete document.documentElement.dataset.reduceMotion;
 const surface=document.createElement('div');document.body.append(surface);window.serialArmStudio.enterSurface(surface);const start=Number(surface.style.opacity);await waitFrames(()=>!surface.hasAttribute('data-studio-spring-surface'));
 assert(start>=.85&&start<1&&!surface.hasAttribute('data-studio-spring-surface'),'Dialog and toast surface spring stays visible and settles',{start});surface.remove();
 while(priorityErrorOpen) acknowledgePriorityError();
 showPriorityError('Fixture diagnostic','operation');
 const priority=document.querySelector('#priority-error-overlay'),priorityCard=priority.querySelector('.priority-error-card');
 assert(priority.open&&priorityCard.hasAttribute('data-studio-spring-surface')&&Number(priorityCard.style.opacity)>=.85,'Priority error uses the same visible surface spring',{open:priority.open,present:priorityCard.hasAttribute('data-studio-spring-surface'),opacity:priorityCard.style.opacity,active:activePriorityError?.title,queued:priorityErrorQueue.length});
 acknowledgePriorityError();
 window.seedWorkspace('model');await tick();
 const activeSidebar=document.querySelector('#railbody .tree-label[aria-current="page"]');
 const sidebarMarker=document.querySelector('#railbody > .studio-segment-indicator');
 const sidebarAligned=()=>{const mark=sidebarMarker?.getBoundingClientRect(),row=activeSidebar?.closest('.tree-line').getBoundingClientRect();
  return mark&&row&&['left','top','width','height'].every(axis=>Math.abs(mark[axis]-row[axis])<2);};
 await waitFrames(sidebarAligned);
 assert(activeSidebar?.dataset.studioRoute===studioRouteKey()&&sidebarAligned(),'The sidebar spring settles on the current route row');
 const sectionToggle=document.querySelector('[data-tree-key="models"] > .tree-line .tree-expander');
 const sectionRow=sectionToggle.closest('.tree-line');
 const parentAligned=()=>sectionToggle.getAttribute('aria-expanded')==='false'&&Math.abs(sectionRow.getBoundingClientRect().top-sidebarMarker.getBoundingClientRect().top)<2;
 sectionToggle.click();await waitFrames(parentAligned);
 assert(parentAligned(),
  'Folding the selected branch keeps the marker behind the parent');
 sectionToggle.click();await waitFrames(sidebarAligned);
 assert(sidebarAligned(),'Reopening the branch restores selection to the visible leaf');
 const layer=document.querySelector('.model-toolbar label:has(input[type=checkbox])'),layerInput=layer?.querySelector('input');
 assert(!!layerInput,'Model layer control is available for keyboard motion');
 layerInput.dispatchEvent(new KeyboardEvent('keydown',{key:' ',bubbles:true}));await sleep(70);
 const layerDown=Number.parseFloat(getComputedStyle(layer).scale)||1;
 layerInput.dispatchEvent(new KeyboardEvent('keyup',{key:' ',bubbles:true}));await sleep(300);
 assert(layerDown>=.999,'Layer checkbox responds to keyboard without decorative scale motion',{layerDown});
 await studioNavigate('hardware:mapping');await tick();await sleep(40);
 assert(!document.querySelector('.studio-family-nav')&&!!document.querySelector('.studio-device-directory > .studio-segment-indicator'),'The device directory owns selection without a parallel family row');
 // Make room for the vertical object list before measuring motion along Y
 if(document.querySelector('#studio-model-reference')?.open) {
  document.querySelector('[data-ref-toggle-slot] button').click();
  await waitFrames(()=>!document.querySelector('[data-layout-preview-moving]'));
 }
 // Selection survives the full hardware directory rebuild and moves from
 // its previous screen position to the new object.
 await new Promise(resolve=>setTimeout(resolve,450));
 let directory=document.querySelector('.studio-device-directory');
 let marker=directory.querySelector(':scope > .studio-segment-indicator');
 const before=marker.getBoundingClientRect().top;
 const next=directory.querySelectorAll('[data-studio-hardware-object]')[4];
 assert(!!next,'Hardware fixture contains distant objects for spring continuity');
 next.click();
 await tick();
 directory=document.querySelector('.studio-device-directory');marker=directory.querySelector(':scope > .studio-segment-indicator');
 const immediate=marker.getBoundingClientRect().top;
 const destination=directory.querySelector('.selected').getBoundingClientRect().top;
 await waitFrames(()=>marker.getBoundingClientRect().top>immediate+1);
 const middle=marker.getBoundingClientRect().top;
 await waitFrames(()=>Math.abs(marker.getBoundingClientRect().top-destination)<2);
 const end=marker.getBoundingClientRect().top;
 assert(immediate<destination-1&&middle>immediate+1&&middle<destination-1&&Math.abs(end-destination)<2,
  'Rebuilt hardware directory retains the spring position and animates to the selected object',{before,immediate,middle,end,destination});
 // Retarget a moving selection after a full rerender and ensure reversal
 // starts from its current presentation rather than either endpoint.
 directory.querySelectorAll('[data-studio-hardware-object]')[0].click();
 await tick();await new Promise(resolve=>setTimeout(resolve,55));
 directory=document.querySelector('.studio-device-directory');
 marker=directory.querySelector(':scope > .studio-segment-indicator');
 const reversalStart=marker.getBoundingClientRect().top;
 const reverseTarget=directory.querySelectorAll('[data-studio-hardware-object]')[4];
 const reverseDestination=reverseTarget.getBoundingClientRect().top;
 reverseTarget.click();await tick();
 directory=document.querySelector('.studio-device-directory');
 marker=directory.querySelector(':scope > .studio-segment-indicator');
 const reversalImmediate=marker.getBoundingClientRect().top;
 await waitFrames(()=>marker.getBoundingClientRect().top>reversalImmediate+1);
 const reversalMiddle=marker.getBoundingClientRect().top;
 await waitFrames(()=>Math.abs(marker.getBoundingClientRect().top-reverseDestination)<2);
 const reversalEnd=marker.getBoundingClientRect().top;
 assert(reversalStart<reverseDestination-1&&reversalImmediate>=reversalStart-2&&reversalImmediate<reverseDestination-1&&reversalMiddle>reversalImmediate&&Math.abs(reversalEnd-reverseDestination)<2,
  'Rapid reversal keeps current spring presentation and reaches the new object',{reversalStart,reversalImmediate,reversalMiddle,reversalEnd,reverseDestination});
 // A stalled renderer must not catch up the entire pause in a single frame.
 directory.querySelectorAll('[data-studio-hardware-object]')[0].click();await tick();
 directory=document.querySelector('.studio-device-directory');marker=directory.querySelector(':scope > .studio-segment-indicator');
 const stallStart=marker.getBoundingClientRect().top,stallTarget=directory.querySelector('.selected').getBoundingClientRect().top;
 const deadline=performance.now()+220;while(performance.now()<deadline){};
 await new Promise(resolve=>requestAnimationFrame(resolve));
 const stallAfter=marker.getBoundingClientRect().top;
 assert(Math.abs(stallAfter-stallTarget)>2&&Math.abs(stallAfter-stallTarget)<Math.abs(stallStart-stallTarget),
  'A main-thread stall does not snap an active spring to its target',{stallStart,stallAfter,stallTarget});
 const calls=await api.fixtureCalls(),readOnly=new Set(['status','logs','gain_source_inventory','pose_library:load','profile_library','profiles','inspect','readiness','profile_editor_load','model','hardware_inspect','model_preview','trajectory_list','geometry_fixed_state','geometry_repeat_status']);
 assert(calls.every(name=>readOnly.has(name)),'All fixture requests are reads; no connection, motion or configuration write was issued',{calls});
 return checks;
}
app.whenReady().then(async()=>{
 fs.mkdirSync(output,{recursive:true});
 const win=new BrowserWindow({width:1440,height:900,show:false,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false}});
 const errors=[];win.webContents.on('console-message',(_event,level,message)=>{if(level>=3){errors.push(message);console.error('RENDERER',message);}});
 win.webContents.on('render-process-gone',(_event,details)=>{console.error('Renderer exited',details);app.exit(1);});
 const deadline=setTimeout(()=>{console.error('Workspace fixture timed out');app.exit(1);},90000);
 await win.loadFile(fixture.index);win.show();win.focus();win.webContents.focus();
 win.webContents.debugger.attach('1.3');
 await win.webContents.debugger.sendCommand('Emulation.setEmulatedMedia',{features:[{name:'prefers-reduced-motion',value:'no-preference'}]});
 await win.webContents.executeJavaScript(`(async()=>{await document.fonts.ready;await new Promise(resolve=>setTimeout(resolve,300));window.seedWorkspace=${seedWorkspace};return true;})()`);
 const checks=await win.webContents.executeJavaScript(`(${verifyWorkspaces})()`);
 win.setContentSize(900,720);
 const narrow=await win.webContents.executeJavaScript(`(async()=>{window.seedWorkspace('hardware');await studioNavigate('hardware:mapping');const group=document.querySelector('.studio-device-directory'),selected=group.querySelector('.selected');
 let distances={};
 for(let frame=0;frame<60;frame++){
   await new Promise(requestAnimationFrame);
   const a=group.querySelector(':scope > .studio-segment-indicator')?.getBoundingClientRect(),b=selected.getBoundingClientRect();
   if(!a)continue;
   distances={dx:Math.abs(a.left-b.left),dy:Math.abs(a.top-b.top),dw:Math.abs(a.width-b.width),dh:Math.abs(a.height-b.height)};
   if(Math.max(...Object.values(distances))<2)break;
 }
 const page=document.querySelector('.studio-page-body'),spacer=document.createElement('div');
 spacer.style.height='1400px';document.querySelector('.studio-device-editor').append(spacer);
 page.scrollTop=320;
 await new Promise(requestAnimationFrame);
 const bounds=selected.getBoundingClientRect();
 const exposed=selected.contains(document.elementFromPoint(bounds.left+bounds.width/2,bounds.top+bounds.height/2));
 return {position:getComputedStyle(group).position,scroll:page.scrollTop,exposed,...distances};})()`);
 if(narrow.position!=='sticky'||narrow.scroll<200||!narrow.exposed||Math.max(narrow.dx,narrow.dy,narrow.dw,narrow.dh)>2)throw Error('Narrow hardware directory marker must align with the selected item: '+JSON.stringify(narrow));
 checks.push({name:'Narrow hardware directory retains its selection indicator positioning',evidence:narrow});
 if(errors.length)throw Error('Renderer errors: '+errors.join('\n'));
 const report={checks,source:'Production renderer and isolated read-only fixture; actual URDF loaded in rescue mode'};
 fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(report,null,2));clearTimeout(deadline);
 console.log('WORKSPACE_NAVIGATION_PASS '+JSON.stringify({checks:checks.length,report:path.join(output,'report.json')}));app.exit(0);
}).catch(error=>{console.error(error);app.exit(1);});
