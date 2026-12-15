/* Actual production renderer/Three.js lifecycle with isolated read-only data.
 * DISPLAY=:1 node_modules/.bin/electron --no-sandbox --use-gl=angle \
 * --use-angle=swiftshader --enable-unsafe-swiftshader scripts/verify-model-lifecycle.cjs
 * --workbench-model selects the offline zero-pose editor and model tool checks only
 * --soft tests the built-in Seeed single-chain entry via the same station scope as the library
 * For headless runs add --ozone-platform=headless --ozone-override-screen-size=1600,980 before the script
 * --collision-geometry uses the same URDF's actual collision STL for visual rendering.
 */
const {app,BrowserWindow,ipcMain}=require('electron');
const fs=require('node:fs'),path=require('node:path'),{spawnSync}=require('node:child_process');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const launcher=path.resolve(__dirname,'..'),repo=path.resolve(launcher,'../..');
const soft=process.argv.includes('--soft'),workbenchModelOnly=soft||process.argv.includes('--workbench-model');
const defaultOutput=workbenchModelOnly?'/tmp/serialarm-workbench-model-zero':'/tmp/serialarm-model-lifecycle';
const arg=process.argv.indexOf('--out'),output=path.resolve(arg<0?defaultOutput:process.argv[arg+1]);
if(!output.startsWith('/tmp/'))throw Error('Fixture output must be inside /tmp');
const fixture=buildFixture(path.join(output,'fixture'),{model:!soft});
const dataPath=path.join(fixture.directory,'data.json'),data=JSON.parse(fs.readFileSync(dataPath,'utf8'));
const {developmentBackend}=require('../desktop/native-runtime.cjs'),backend=developmentBackend(repo);
if(soft){
 const sample=spawnSync(backend.python,['-B','-c',`
import json, sys
from pathlib import Path
root = Path(sys.argv[1])
sys.path.insert(0, str(root/'apps/launcher/backend'))
from profiles import Inspector
from model_runtime import ModelRuntime
from profile_library import ProfileLibrary
inspector = Inspector(root)
config = {'profile':'Seeed-B601-DM-Soft'}
runtime = ModelRuntime()
try:
    print(json.dumps(dict(info=inspector.inspect(config),model=runtime.model(inspector,config),
                          editor=ProfileLibrary(Path(sys.argv[2]),inspector).profile_editor_load(config))))
finally:
    runtime.close()
`,repo,output],{env:backend.env,encoding:'utf8',timeout:20000,maxBuffer:4*1024*1024});
 if(sample.status!==0)throw Error(sample.stderr);
 Object.assign(data,JSON.parse(sample.stdout));
}
data.library=[{id:'first',profile:data.editor.profile,source:'builtin',
 ...(soft?{chains:data.info.chains,legacy_profile:data.info.legacy_profile}:{})},{id:'copy',profile:'fixture_model_copy',source:'builtin'},
 {id:'scoped',profile:'fixture_scoped',source:'builtin',chains:[{id:'main',name:'Main'}]}];
const manifest=JSON.parse(fs.readFileSync(path.join(repo,'.install/manifest.json'),'utf8'));
const positions=data.editor.joint_names.map(()=>.1);
const native=spawnSync(path.join(manifest.install_prefix,'bin/serial_arm_model_probe'),['--config',data.editor.core_path,'--positions',positions.join(',')],{env:backend.env,encoding:'utf8',timeout:10000});
if(native.status!==0)throw Error(native.stderr);
data.actualNative=JSON.parse(native.stdout);
data.collisionFixture=process.argv.includes('--collision-geometry');
if(data.collisionFixture)for(const link of data.model.model.links)link.visuals=structuredClone(link.collisions||[]);
fs.writeFileSync(dataPath,JSON.stringify(data));
function fixtureApi(){
 const {contextBridge,ipcRenderer}=require('electron'),fs=require('node:fs'),path=require('node:path');
 const data=require('__DATA_PATH__'),calls=[],reads={};let mode='normal',flags={},scene;
 const fail=name=>{throw Error('Read-only lifecycle fixture rejects '+name);};
 contextBridge.exposeInMainWorld('studioUiData',data);
 contextBridge.exposeInMainWorld('serialArm',{
  prefs:async()=>({theme:'light',language:'en'}),savePrefs:async()=>({}),
  request:async(name,arg={})=>{calls.push({name,profile:arg.config?.profile,target:!!arg.target,action:arg.action});
   if(name==='status')return {installed:true,session:{state:'idle'}};
   if(name==='logs')return '';if(name==='profile_library')return {profiles:data.library};
   if(name==='profiles')return {profiles:data.library.map(p=>({name:p.profile}))};
   if(name==='inspect')return {...data.info,profile:arg.profile,available:{...data.info.available,model:!flags.unavailable},model_identity:{urdf:data.editor.urdf_path,profile:arg.profile,revision:flags.revision||0}};
   if(name==='readiness')return {state:'configuring',checks:{},evidence:{},control_available:true};
   if(name==='profile_editor_load')return {...structuredClone(data.editor),profile:arg.config.profile};
   if(name==='geometry_fixed_state')return {active:false,suggested_frame:''};
   if(name==='trajectory_list')return {items:[]};
   if(name==='gain_source_inventory')return {tasks:[],paths:[]};
   if(name==='geometry_repeat_status')return {supported:false,reason:'Read-only fixture'};
   if(name==='model'){if(flags.modelError)throw Error('Fixture native model load failure');return {...structuredClone(data.model),profile:arg.config.profile};}
   if(name==='model_preview')return ipcRenderer.invoke('fixture-model-preview',arg.positions);
   if(name==='pose_library')return ipcRenderer.invoke('fixture-pose-library',arg);
   if(name==='scene_configure'){
    while(flags.holdScene)await new Promise(resolve=>setTimeout(resolve,10));
    if(flags.sceneError)throw Error('Fixture scene configuration failure');
    scene={revision:1,models:arg.models.map(({id})=>({id,model:data.model.model})),
     groups:arg.groups.map(({id,model})=>({id,model,write_enabled:!!data.library[0].chains,
      affected_links:data.model.model.joints.map(joint=>joint.child),joints:data.model.model.joints.filter(joint=>joint.controlled)}))};
    return scene;
   }
   if(name==='scene_sample'){
    while(flags.holdSample)await new Promise(resolve=>setTimeout(resolve,10));
    const live=arg.groups[scene.groups[0].id];
    const neutral=data.library[0].chains&&live?.live&&live.known;
    const sample=async q=>{
     const pose=data.library[0].chains&&q?await ipcRenderer.invoke('fixture-model-preview',q):data.model.native;
     return {frames:scene.models.flatMap(({id})=>pose.state.frames.map(frame=>({...frame,name:id+':'+frame.name}))),
      contacts:[],unavailable:[],missing:[],checked:neutral?22:37,neutral_gripper:neutral?{checked:15,contacts:[]}:null};
    };
    return {current:await sample(live?.positions),
     target:arg.target?await sample(arg.target.positions):null};
   }
   if(name==='hardware_inspect')return {plugin:'serial_arm_hardware_damiao',drivers:[]};
   return fail(name);
  },
  modelResource:async(file)=>{const p=path.resolve(file);if(!data.model.mesh_files.includes(p))return fail('modelResource outside fixture');reads[p]=(reads[p]||0)+1;await new Promise(r=>setTimeout(r,12));if(flags.resourceError)throw Error('Fixture mesh read failure');return {path:p,extension:path.extname(p).toLowerCase(),data:Uint8Array.from(fs.readFileSync(p)).buffer};},
  graphics:{status:async()=>({effectiveMode:mode,requestedMode:mode,requiresRestart:false,status:'ready'}),report:async()=>({}),setMode:async(value)=>{mode=value;return {};}},
  fixtureStats:async()=>({calls,reads}),fixtureFlags:async(value)=>{flags={...flags,...value};},
  fixtureDrag:(x,y)=>ipcRenderer.invoke('fixture-model-drag',x,y),
  fixturePointer:(type,x,y)=>ipcRenderer.invoke('fixture-model-pointer',type,x,y),
  fixtureViewport:async(size)=>ipcRenderer.invoke('lifecycle-fixture-viewport',size),
  onEvent:()=>{},onCloseRequest:()=>{},window:()=>{},selectProfile:async()=>null,selectProfilePackage:async()=>null,
  revealFile:async()=>{},clipboard:{write:async()=>{},read:async()=>''}
 });
}
fs.writeFileSync(fixture.preload,'('+fixtureApi.toString().replace("'__DATA_PATH__'",JSON.stringify(dataPath))+')()');
app.setPath('userData',path.join(output,'electron-userdata'));
async function verifyLifecycle(workbenchModelOnly=false){
 window.lifecycleChecks=[];
 const check=(ok,name,evidence)=>{if(!ok)throw Error(name+' '+JSON.stringify(evidence));lifecycleChecks.push({name,...(evidence?{evidence}:{})});};
 const settle=()=>new Promise(r=>setTimeout(()=>requestAnimationFrame(()=>requestAnimationFrame(r)),100));
 const settlePreview=async()=>{
  const started=performance.now();
  while(document.querySelector('[data-workspace-preview][data-studio-disclosure-animating],[data-layout-preview-moving]')){
   if(performance.now()-started>12000)throw Error('Timed out waiting for model panel animation to settle');
   await new Promise(requestAnimationFrame);
  }
  await mountCurrentPreview();await settle();
 };
 const open=async id=>{await blockingOperation('Opening Profile...',()=>openLibraryEntry(id));await settle();};
 const goto=async page=>{await navigate(page);await mountCurrentPreview();await settle();};
 const clickStudioRoute=async route=>{await studioNavigate(route);await settlePreview();};
 const total=s=>Object.values(s.reads).reduce((a,b)=>a+b,0);
 const cfg=studioUiData.model.native.config;
 const oldKey='serialarm-preview-poses:'+JSON.stringify([['',studioUiData.editor.profile],cfg.urdf_fingerprint,cfg.joint_names,cfg.tool_frame]);
 const zeroName='Offline zero pose';
 if(workbenchModelOnly)localStorage.setItem(oldKey,JSON.stringify([{name:zeroName,q:cfg.joint_names.map(()=>0)}]));
 const promise=blockingOperation('Opening Profile...',()=>openLibraryEntry('first'));
 await new Promise(r=>setTimeout(r,45));
 let value={visible:!document.querySelector('#operation-overlay').hidden,text:document.querySelector('#operation-message').textContent};
 check(value.visible&&/Preloading/.test(value.text),'Opening blocks while real model/resources prepare',value);
 await promise;await settle();
 const firstView=modelView,firstCanvas=modelView.canvas,firstRenderer=modelView.renderer;
 value={page:state.page,loaded:modelView.modelLoaded,paused:modelView.paused,controls:modelView.controls.enabled,hidden:!!modelView.container.closest('[hidden]'),ghost:!!modelView.ghostRoot?.visible,blocking:state.blockingBusy};
 check(value.page==='lifecycle'&&value.loaded&&value.paused&&!value.controls&&value.hidden&&!value.ghost&&!value.blocking,'Preloaded hidden renderer is paused with no invented target',value);
 const initial=await serialArm.fixtureStats(),initialReads=total(initial);
 check(initialReads>0&&Object.values(initial.reads).every(n=>n===1),'Each actual mesh read once during preload',{initialReads,paths:Object.keys(initial.reads).length});
 const hiddenDrawCount=modelView.drawCount;modelView.requestRender();await settle();
 check(modelView.drawCount===hiddenDrawCount&&modelView.animationFrame===null&&modelView.frameTimer===null,'Hidden preview schedules no RAF/timer/draw');
 await goto('model');
 check(modelView===firstView&&modelView.canvas===firstCanvas&&modelView.renderer===firstRenderer&&!modelView.paused&&modelView.controls.enabled&&modelView.drawCount>hiddenDrawCount,'Model attaches and resumes exact prepared renderer/canvas',{sameView:modelView===firstView,sameCanvas:modelView.canvas===firstCanvas,sameRenderer:modelView.renderer===firstRenderer,paused:modelView.paused,controls:modelView.controls.enabled,draws:modelView.drawCount,hiddenDrawCount,viewport:{width:innerWidth,height:innerHeight},host:{id:modelView.container.id,width:modelView.container.clientWidth,height:modelView.container.clientHeight},offscreen:modelView.offscreen});
 if(workbenchModelOnly)return verifyWorkbenchModelZeroPose();
 const originalPose=structuredClone(state.modelData.native);modelView.updatePose(originalPose);await settle();
 const idleDraw=modelView.drawCount;
 check(Array.from({length:12},()=>modelView.updatePose(structuredClone(originalPose))).every(changed=>changed===false),'Identical frame values skip redundant pose/COM updates');
 await settle();check(modelView.drawCount===idleDraw,'Identical feedback does not force redraw');
 const themeViewState=JSON.stringify(modelView.captureViewState()),themeGeneration=modelView.modelGeneration;
 const sceneResources=()=>{const geometries=[],textures=[];modelView.scene.traverse(node=>{if(node.geometry)geometries.push(node.geometry);if(node.userData.texture)textures.push(node.userData.texture);});return {geometries,textures};};
 const resourcesBeforeTheme=sceneResources(),gridColorsBeforeTheme=modelView.grid.geometry.getAttribute('color');
 const clearColor=()=>modelView.renderer.getClearColor(modelView.grid.material.color.clone()).getHexString();
 const tokenColor=name=>{
  const probe=document.createElement('span');probe.style.color=`var(${name})`;document.body.append(probe);
  const channels=getComputedStyle(probe).color.match(/[\d.]+/g).slice(0,3);probe.remove();
  return channels.map(value=>Math.round(Number(value)).toString(16).padStart(2,'0')).join('');
 };
 const sameViewState=(a,b)=>typeof a==='number'&&typeof b==='number'?Math.abs(a-b)<1e-9:a&&b&&typeof a==='object'&&typeof b==='object'?Object.keys(a).length===Object.keys(b).length&&Object.keys(a).every(key=>sameViewState(a[key],b[key])):a===b;
 const drawBeforeTheme=modelView.drawCount;
 await switchTheme('dark');await settle();
 const resourcesAfterTheme=sceneResources();
 value={background:clearColor(),reference:modelView.ghostMaterials.fill.color.getHexString(),draws:modelView.drawCount-drawBeforeTheme};
 check(value.background===tokenColor('--viz-canvas')&&value.reference===tokenColor('--viz-reference')&&value.draws>0,'Visible theme change updates actual canvas and reference material from CSS tokens then redraws',value);
 value={view:modelView===firstView,renderer:modelView.renderer===firstRenderer,canvas:modelView.canvas===firstCanvas,generation:modelView.modelGeneration===themeGeneration,viewState:sameViewState(modelView.captureViewState(),JSON.parse(themeViewState)),gridBuffer:modelView.grid.geometry.getAttribute('color')===gridColorsBeforeTheme,geometries:resourcesBeforeTheme.geometries.length===resourcesAfterTheme.geometries.length&&resourcesBeforeTheme.geometries.every((resource,index)=>resource===resourcesAfterTheme.geometries[index]),textures:resourcesBeforeTheme.textures.length===resourcesAfterTheme.textures.length&&resourcesBeforeTheme.textures.every((resource,index)=>resource===resourcesAfterTheme.textures[index])};
 check(Object.values(value).every(Boolean),'Theme change preserves renderer, canvas, geometry, textures, camera, layers and model generation',value);
 await switchTheme('light');await settle();
 check(clearColor()===tokenColor('--viz-canvas')&&modelView.ghostMaterials.fill.color.getHexString()===tokenColor('--viz-reference'),'Light theme restores canvas and independent reference colors from CSS tokens');
 const comObjects=[...modelView.comGroup.children],changedCom=structuredClone(originalPose);changedCom.state.center_of_mass[0]+=.001;modelView.updatePose(changedCom);
 check(comObjects.every((object,index)=>modelView.comGroup.children[index]===object)&&Math.abs(modelView.totalComVisual.point.position.x-changedCom.state.center_of_mass[0])<1e-12,'Moving COM reuses its geometry and label while updating position');
 const inPlace=structuredClone(changedCom),frame=inPlace.state.frames.find(frame=>modelView.linkGroups.has(frame.name));modelView.updatePose(inPlace);frame.position[0]+=.001;modelView.updatePose(inPlace);
 check(Math.abs(modelView.linkGroups.get(frame.name).matrix.elements[12]-frame.position[0])<1e-12,'In-place frame mutation still updates the measured pose');
 const missingCom=structuredClone(originalPose);delete missingCom.state.center_of_mass;modelView.updatePose(missingCom);
 check(modelView.comGroup.children.length===0,'Missing COM clears the old COM marker');modelView.updatePose(originalPose);
 check(modelView.comGroup.children.length===3,'Restored COM recreates its marker once');
 state.modelLayers.collision=true;modelView.setLayers(state.modelLayers);window.hiddenLink=state.modelData.model.links[0].name;state.modelVisibility.links[hiddenLink]=false;modelView.setObjectVisible('links',hiddenLink,false);modelView.camera.position.multiplyScalar(1.2);
 const savedCamera=modelView.camera.position.toArray();
 await goto('settings');
 check(modelView===firstView&&modelView.paused&&!modelView.controls.enabled,'Non-model page retains paused model');
 const hiddenThemeDrawCount=modelView.drawCount,hiddenThemeState=JSON.stringify(modelView.captureViewState());
 await switchTheme('dark');await settle();
 check(clearColor()===tokenColor('--viz-canvas')&&modelView.ghostMaterials.fill.color.getHexString()===tokenColor('--viz-reference')&&modelView.drawCount===hiddenThemeDrawCount&&modelView.animationFrame===null&&modelView.frameTimer===null&&modelView.paused&&!modelView.controls.enabled&&JSON.stringify(modelView.captureViewState())===hiddenThemeState,'Hidden theme change updates retained colors without resuming, scheduling or drawing');
 await switchTheme('light');await settle();
 check(modelView.drawCount===hiddenThemeDrawCount&&modelView.animationFrame===null&&modelView.frameTimer===null,'Returning hidden theme to light keeps the renderer paused');
 await goto('model');
 check(modelView===firstView&&modelView.layers.collision&&modelView.camera.position.toArray().every((v,i)=>Math.abs(v-savedCamera[i])<1e-9),'Model camera and layers restored per preview slot',{camera:modelView.camera.position.toArray(),expected:savedCamera,layers:modelView.layers});
 state.session={state:'running',mode:'workbench'};
 state.telemetry={valid:true,feedback_age_ms:1,sequence:1,robot_state:'INACTIVE',joint_names:studioUiData.editor.joint_names,joint:{pos:studioUiData.actualNative.state.positions,vel:positionsZero(),tor:positionsZero()},frames:studioUiData.actualNative.state.frames};
 state.telemetryReceivedAt=Date.now();window.fixtureFreshness=setInterval(()=>{state.telemetryReceivedAt=Date.now()},50);
 await goto('workbench');
 const pose=native=>{const moved=studioUiData.actualNative.state.frames.find(f=>modelView.linkGroups.has(f.name)&&JSON.stringify(f.position)!==JSON.stringify(studioUiData.model.native.state.frames.find(g=>g.name===f.name)?.position));const f=native.state.frames.find(f=>f.name===moved.name);return {actual:modelView.linkGroups.get(f.name).matrix.elements.slice(12,15),expected:f.position};};
 value=pose(studioUiData.actualNative);
 check(modelView.linkGroups.get(hiddenLink).visible,'Model-only hidden link is visible in workspace');
 check(modelView===firstView&&!modelView.layers.collision&&value.actual.every((v,i)=>Math.abs(v-value.expected[i])<1e-9),'Workspace uses own layers and latest real forward-kinematic pose',value);
 const preview=()=>document.querySelector('details.workspace-preview-disclosure[data-workspace-preview]');
 check(preview()?.open&&document.querySelector('#breadcrumb [data-studio-route=motion]'),'Wide control keeps the model and the motion breadcrumb accessible');
 await clickStudioRoute('workbench:monitor');
 const togglePreview=async()=>{
  document.querySelector('[data-layout-action="preview-toggle"]').click();
  await settlePreview();
 };
 check(preview().open&&modelView===firstView&&!modelView.paused,'The monitor opens with the retained model ready on wide screens');
 await togglePreview();
 const taskBox=document.querySelector('.workbench-task').getBoundingClientRect(),layoutBox=document.querySelector('.studio-workspace-layout').getBoundingClientRect();
 value={sameView:modelView===firstView,sameCanvas:modelView.canvas===firstCanvas,sameRenderer:modelView.renderer===firstRenderer,paused:modelView.paused,open:preview().open,taskWidth:taskBox.width,layoutWidth:layoutBox.width};
 check(value.sameView&&value.sameCanvas&&value.sameRenderer&&value.paused&&!value.open&&value.taskWidth>=value.layoutWidth-32,'Monitor prioritizes live data and keeps its model retained and paused',value);
 const monitorDraws=modelView.drawCount,monitorCalls=(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length;
 await updateStartGhost(true);modelView.requestRender();await settle();
 check(modelView.drawCount===monitorDraws&&modelView.animationFrame===null&&modelView.frameTimer===null&&(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length===monitorCalls,'Collapsed monitor preview schedules no draw, timer or ghost request');
 await togglePreview();
 check(preview().open&&modelView===firstView&&modelView.canvas===firstCanvas&&!modelView.paused,'Monitor preview opens by attaching and resuming the retained canvas');
 await togglePreview();
 await clickStudioRoute('workbench:control');
 check(preview().open&&modelView===firstView&&!modelView.paused,'Returning to wide control restores the mounted preview without rebuilding');
 await serialArm.fixtureViewport({width:1000,height:720});await settlePreview();
 const dock=document.querySelector('[data-layout-ready]').dataset.layoutDock;
 check(innerWidth===1000&&preview().open&&modelView===firstView&&!modelView.paused&&modelView.container.clientHeight>=180,
  'The minimum desktop width keeps the retained model usable',{dock});
 await serialArm.fixtureViewport({width:940,height:720});await settlePreview();
 value={width:innerWidth,height:innerHeight,dock:document.querySelector('.studio-workspace-layout').dataset.layoutDock,open:preview().open,paused:modelView.paused,modelHeight:modelView.container.clientHeight,afterPrimary:preview().getBoundingClientRect().top>=document.querySelector('.workbench-task').getBoundingClientRect().bottom};
 check(value.width===940&&value.dock==='bottom'&&value.open&&!value.paused&&value.afterPrimary&&value.modelHeight>=180,'Narrow control keeps a usable model below its primary task',value);
 await togglePreview();
 check(!preview().open&&modelView.paused,'Explicitly collapsing the narrow model pauses its preview');
 const narrowInput=document.querySelector('#workbench-speed'),inputValue=narrowInput?.value;
 const hiddenNarrowDraws=modelView.drawCount,narrowStats=await serialArm.fixtureStats();
 await updateStartGhost(true);modelView.requestRender();await settle();
 check(modelView.drawCount===hiddenNarrowDraws&&modelView.animationFrame===null&&modelView.frameTimer===null&&(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length===narrowStats.calls.filter(c=>c.name==='model_preview').length,'Narrow collapsed preview performs no hidden ghost request or draw');
 await togglePreview();
 check(preview().open&&modelView===firstView&&modelView.canvas===firstCanvas&&modelView.renderer===firstRenderer&&!modelView.paused&&(!narrowInput||narrowInput.isConnected&&narrowInput.value===inputValue),'Narrow preview expansion preserves renderer, canvas and current task inputs');
 modelView.camera.position.multiplyScalar(1.1);const narrowCamera=modelView.camera.position.toArray();
 await togglePreview();
 check(modelView.paused&&!modelView.controls.enabled,'Narrow preview collapse pauses camera controls');
 await togglePreview();
 check(modelView.camera.position.toArray().every((v,i)=>Math.abs(v-narrowCamera[i])<1e-9),'Narrow preview reopening preserves its camera');
 check(JSON.stringify((await serialArm.fixtureStats()).reads)===JSON.stringify(narrowStats.reads),'Monitor and narrow preview disclosure reuse all loaded model resources');
 await serialArm.fixtureViewport({width:1200,height:900});await settlePreview();
 await goto('geometry');
 check(preview().open&&modelView===firstView&&!modelView.paused,'Geometry reuses the retained renderer in its default open dock');
 await togglePreview();
 check(!preview().open&&modelView===firstView&&modelView.paused,'Geometry closes without disposing its model');
 await togglePreview();
 check(preview().open&&modelView===firstView&&modelView.canvas===firstCanvas&&!modelView.paused,'Geometry reopens the same canvas');
 state.calibrationEntry='gain';await goto('calibration');check(modelView===firstView,'Calibration reuses instance');
 {
  if(!preview().open)await togglePreview();
  const overlay=document.getElementById('model-calibration-overlay'),slot=document.getElementById('model-calibration-task-preview');
  const openTask=async()=>{overlay.hidden=false;setCalibrationTaskModalState(true,true);await settle();};
  const closeTask=async()=>{overlay.hidden=true;setCalibrationTaskModalState(false);await settle();};
  const matchesCamera=frame=>modelView.camera.position.toArray().every((v,i)=>Math.abs(v-frame.camera.position[i])<1e-7)&&
   modelView.controls.target.toArray().every((v,i)=>Math.abs(v-frame.target[i])<1e-7);
  modelView.restoreViewState(modelView.defaultViewState);
  const dockView=modelView.captureViewState();
  await openTask();
  const automatic=modelView.captureViewState();
  modelView.resetView({immediate:true});
  check(matchesCamera(automatic),'The initial task frame fits the model to its current viewport');
  await closeTask();
  check(matchesCamera(dockView),'An untouched task camera returns to its original dock framing');
  modelView.setCameraView('right',null,{immediate:true});
  const adjusted=modelView.captureViewState();
  await openTask();
  check(matchesCamera(adjusted),'Opening the task preserves a manually adjusted dock camera');
  await closeTask();
  modelView.restoreViewState(dockView);
  await openTask();
  modelView.setCameraView('top',null,{immediate:true});
  const taskCamera=modelView.captureViewState();
  setCalibrationTaskModalState(true,true);
  await closeTask();
  check(matchesCamera(taskCamera),'Live updates and task closure respect manual camera changes');
  await openTask();
  const camera=slot.querySelector('#refCamera'),view=camera?.querySelector('[data-ref=view]');
  check(slot.contains(firstCanvas)&&view&&getComputedStyle(view).display==='flex'&&view.offsetHeight>=30&&view.querySelector('svg').getBoundingClientRect().width===16,'Running task retains the styled camera controls with its canvas',
   {canvas:slot.contains(firstCanvas),view:!!view,style:view&&getComputedStyle(view).display,height:view?.offsetHeight,task:state.calibrationEntry});
  const axis=slot.querySelector('.ref-gizmo').getBoundingClientRect();
  check(!slot.querySelector('.model-camera-tools')?.offsetWidth&&axis.left>camera.getBoundingClientRect().right,'Camera controls are not duplicated or obscured by the axis legend');
  view.click();await settle();
  const menu=camera.querySelector('[data-menu=view]'),rect=menu.getBoundingClientRect();
  check(menu.matches(':popover-open')&&Math.abs(rect.left-view.getBoundingClientRect().left)<2,'Camera options open at the relocated trigger');
  camera.querySelector('[data-ref=cam-front]').click();
  const front=view.textContent;
  camera.querySelector('[data-ref=fit]').click();
  check(!menu.matches(':popover-open')&&view.textContent!==front,'View selection and fit work during a task');
  camera.querySelector('[data-ref=layers]').click();await settle();
  const layers=camera.querySelector('[data-menu=layers]');
  check(layers.matches(':popover-open')&&layers.querySelector('[data-ref-layer]').offsetWidth>0,'Layer controls remain available inside the task');
  layers.hidePopover();await closeTask();
  check(preview().contains(camera)&&preview().contains(firstCanvas)&&!camera.closest('[inert]'),'Closing a task restores the interactive camera and its canvas');
 }
 state.session={state:'idle'};state.telemetry=null;await goto('model');check(!modelView.linkGroups.get(hiddenLink).visible,'Returning to model restores its hidden link');value=pose(state.modelData.native);
 check(value.actual.every((v,i)=>Math.abs(v-value.expected[i])<1e-9),'Model return restores draft pose rather than previous measured pose',value);
 state.config.serial_port='/dev/fixture-only';await inspect({captureInputs:false});
 check(modelView===firstView&&!!state.modelData,'Serial override leaves geometry cached');
 const reused=await serialArm.fixtureStats();
 check(JSON.stringify(reused.reads)===JSON.stringify(initial.reads)&&reused.calls.filter(c=>c.name==='model').length===1,'Main/subpage transitions reuse model data, mesh resources and parsed geometries');
 // A cached canvas must be in the new host before its first paint, not a later task.
 let beforePaint=false;state.page='geometry';render();await new Promise(r=>requestAnimationFrame(()=>{beforePaint=document.querySelector('#workbench-viewport canvas')===firstCanvas;r();}));
 check(beforePaint,'Cached canvas attached before first new-page paint');await settle();
 state.page='model';render();await mountCurrentPreview();await settle();
 await loadModelData();render();await mountCurrentPreview();await settle();
 check(firstView.disposed&&modelView!==firstView&&modelView.modelLoaded,'Explicit reload invalidates renderer and rereads resources');
 const beforeSwitch=modelView;await open('copy');
 check(beforeSwitch.disposed&&modelView!==beforeSwitch&&state.config.profile==='fixture_model_copy'&&modelView.payload.profile===state.config.profile&&modelView.paused,'Profile switch invalidates instance even with shared mesh paths');
 const beforeIdentity=modelView;adoptInspectionInfo({...state.info,model_identity:{...state.modelIdentity,revision:1}});
 check(beforeIdentity.disposed&&modelView===null&&state.modelData===null,'Model identity change invalidates data and renderer');
 await serialArm.fixtureFlags({resourceError:true});await open('first');
 value={page:state.page,profile:state.config.profile,blocking:state.blockingBusy,overlay:document.querySelector('#operation-overlay').hidden,view:modelView===null,fault:[...graphicsState.records.values()].some(r=>r.fault?.category==='model')};
 check(value.page==='lifecycle'&&value.profile===studioUiData.editor.profile&&!value.blocking&&value.overlay&&value.view&&value.fault,'Mesh failure closes blocking UI and keeps current Profile diagnosable',value);
 acknowledgePriorityError();await serialArm.fixtureFlags({resourceError:false,unavailable:true});
 const beforeUnavailable=await serialArm.fixtureStats();await open('copy');
 check(state.page==='lifecycle'&&state.modelData===null&&modelView===null&&!state.blockingBusy,'Incomplete Profile opens without a renderable model');
 const unavailable=await serialArm.fixtureStats();
 check(unavailable.calls.filter(c=>c.name==='model').length===beforeUnavailable.calls.filter(c=>c.name==='model').length,'Unavailable model is not loaded');
 await goto('profile_setup');check(!!state.profileEditor&&!state.modelData,'Incomplete Profile remains editable');
 await serialArm.fixtureFlags({unavailable:false});await changeGraphicsMode('rescue');
 const beforeRescue=await serialArm.fixtureStats();await open('first');
 check(state.modelData!==null&&modelView===null&&graphicsState.effectiveMode==='rescue'&&!state.blockingBusy,'Rescue mode preloads model data without WebGL');
 check(JSON.stringify((await serialArm.fixtureStats()).reads)===JSON.stringify(beforeRescue.reads),'Rescue mode reads no mesh resources');
 await goto('model');await changeGraphicsMode('normal');await mountCurrentPreview();await settle();
 check(modelView?.modelLoaded&&!modelView.paused,'Leaving rescue builds a fresh functioning preview');
 const beforeBackend=modelView;await changeGraphicsMode('compatibility');await mountCurrentPreview();await settle();
 check(beforeBackend.disposed&&modelView!==beforeBackend&&modelView.mode==='compatibility','Graphics backend change invalidates renderer resources');
 await goto('settings');const lostView=modelView;lostView.gl.getExtension('WEBGL_lose_context').loseContext();await settle();
 check(lostView.disposed&&modelView===null,'Context loss while hidden disposes the retained instance');
 await goto('geometry');if(!preview().open)await togglePreview();check(modelView!==lostView&&modelView?.modelLoaded,'A different preview slot cannot attach the lost context');
 state.session={state:'idle'};await serialArm.fixtureFlags({modelError:true});await open('copy');
 check(state.page==='lifecycle'&&state.config.profile==='fixture_model_copy'&&state.modelData===null&&modelView===null&&!state.blockingBusy,'Native model failure keeps the new Profile and clears old geometry');
 acknowledgePriorityError();await serialArm.fixtureFlags({modelError:false});await open('first');
 check(modelView?.modelLoaded&&modelView.paused,'Failed loading can be retried normally');
 await goto('diagnostics');const previousLegacy=modelView,legacySelect=document.getElementById('profile-select');
 legacySelect.value='fixture_model_copy';await legacySelect.onchange();await settle();
 check(previousLegacy.disposed&&state.config.profile==='fixture_model_copy'&&modelView?.payload.profile===state.config.profile&&modelView.paused,'Legacy Profile selector also preloads the selected model');
 const beforeRefresh=modelView,beforeRefreshStats=await serialArm.fixtureStats();await refreshProfiles();await settle();
 check(modelView===beforeRefresh&&JSON.stringify((await serialArm.fixtureStats()).reads)===JSON.stringify(beforeRefreshStats.reads),'Legacy Profile refresh reuses unchanged preloaded geometry');
 await serialArm.fixtureFlags({holdScene:true});
 const scopedOpen=blockingOperation('Opening Profile',()=>openLibraryEntry('scoped'));
 await new Promise(r=>setTimeout(r,45));
 check(!document.querySelector('#operation-overlay').hidden&&/Preloading/.test(document.querySelector('#operation-message').textContent),
  'Opening a scoped Profile shows preload while resources are read');
 const waitUntil=performance.now()+2500;
 while(total(await serialArm.fixtureStats())===total(beforeRefreshStats)&&performance.now()<waitUntil)await new Promise(r=>setTimeout(r,15));
 check(total(await serialArm.fixtureStats())>total(beforeRefreshStats)&&state.blockingBusy&&modelView?.paused,
  'Standalone mesh reads overlap pending scene configuration without showing a view');
 await serialArm.fixtureFlags({holdScene:false});
 await scopedOpen; const scopedView=modelView,scopedCanvas=modelView?.canvas;
 check(state.page==='lifecycle'&&stationSelection&&scopedView?.modelLoaded&&scopedView.paused,
  'Scoped Profile opens with its paused scene renderer prepared');
 const scopedStats=await serialArm.fixtureStats();
 await goto('model');check(modelView===scopedView&&modelView.canvas===scopedCanvas,'Scoped model viewer uses preloaded scene canvas');
 await goto('workbench');check(modelView===scopedView&&modelView.canvas===scopedCanvas,'Scoped workbench uses preloaded scene canvas');
 await goto('model');check(modelView===scopedView&&modelView.canvas===scopedCanvas,'Scoped scene returns to model viewer without rebuilding');
 const stats=await serialArm.fixtureStats(),allowed=['status','logs','profile_library','profiles','inspect','readiness','model','model_preview','profile_editor_load','hardware_inspect','geometry_fixed_state','trajectory_list','gain_source_inventory','geometry_repeat_status','scene_configure','scene_sample'];
 check(JSON.stringify(stats.reads)===JSON.stringify(scopedStats.reads)&&stats.calls.filter(c=>c.name==='scene_configure').length===1,
  'Scoped navigation reuses prepared scene and mesh resources');
 const unexpected=stats.calls.filter(c=>!allowed.includes(c.name)&&!(c.name==='pose_library'&&(c.action??'load')==='load'));
 check(!unexpected.length,'Fixture makes only isolated read-only requests, no device command',unexpected);
 await goto('lifecycle'); invalidateStationScene();
 await serialArm.fixtureFlags({sceneError:true});
 const sceneError=await preloadAvailableProfileModel();
 check(sceneError?.message.includes('Fixture scene configuration failure')&&!modelView&&!graphicsState.current?.fault,
  'Scene failure discards the pending preview without reporting a renderer fault');
 clearInterval(fixtureFreshness);
 return {checks:lifecycleChecks,initialReads,stats,graphics:'Actual Three.js, Electron WebGL renderer'};
 // Native samples come from the read-only probe for the fixture Profile
 async function verifyWorkbenchModelZeroPose(){
  const find=selector=>document.querySelector(selector);
  const click=selector=>find(selector).click();
  const wait=async(condition,label)=>{
   const deadline=performance.now()+10000;
   while(!condition()){
    if(performance.now()>deadline)throw Error('Timed out waiting for '+label);
    await new Promise(requestAnimationFrame);
   }
  };
  async function dragHandle(selector){
   const handle=find('.tcp-gimbal:not([hidden]) '+selector);
   const ring=handle.hasAttribute('data-ring'), matrix=handle.getScreenCTM();
   const point=t=>{
    const p=(ring?new DOMPoint(60*Math.cos(t),60*Math.sin(t)):new DOMPoint(t,0)).matrixTransform(matrix);
    return [Math.round(p.x),Math.round(p.y)];
   };
   const samples=Array.from({length:72},(_,i)=>ring?i*Math.PI/36:82-i);
   const t=samples.find(t=>document.elementFromPoint(...point(t))?.closest('[data-axis]')===handle);
   check(t!==undefined,'Pointer can reach '+selector,{matrix:matrix.toString()});
   const eye=modelView.camera.position.clone(), start=point(t), end=point(t+(ring ? .16:-10));
   await serialArm.fixturePointer('mouseDown',...start);
   await serialArm.fixturePointer('mouseMove',...end);
   await serialArm.fixturePointer('mouseUp',...end);
   await wait(()=>!find('.tcp-gimbal .active'),'released '+selector);
   check(eye.distanceTo(modelView.camera.position)<1e-6,'Gizmo drag leaves camera still '+selector);
  }
  const grid=find('.model-workspace'),stage=find('.stage-surface');
  const coords=[...stage.querySelectorAll('.stage-coordinates output')];
  if(studioUiData.library[0].chains)check(activeStation()?.standalone&&!!stationSelection&&
   !!find('[data-stage=tcp]')&&find('.stage-point').classList.contains('is-draggable'),
   'The Soft library entry exposes TCP dragging inside its standalone scene',
   {standalone:activeStation()?.standalone,tool:!!find('[data-stage=tcp]'),marker:find('.stage-point').className});
  check(stage.contains(firstCanvas)&&find('.stage-point:not([hidden])')&&coords.length===3&&
   coords.every(node=>node.value!==''&&Number.isFinite(Number(node.value))),
   'The prepared canvas displays the TCP marker and numeric coordinates');
  const buttons=modelView.controls.mouseButtons;
  click('[data-stage="pan"]');
  check(buttons.LEFT===buttons.RIGHT,'Pan changes the primary pointer binding');
  click('[data-stage="rotate"]');
  check(buttons.LEFT!==buttons.RIGHT,'Orbit restores the rotation binding');
  const prefs=document.documentElement.dataset,previous=prefs.reduceMotion;
  const {smoothZoom,cameraTransition,camera,controls}=modelView;
  const wheel=()=>{
   const box=firstCanvas.getBoundingClientRect();
   firstCanvas.dispatchEvent(new WheelEvent('wheel',{deltaY:-30,cancelable:true,
    clientX:box.left+box.width/2,clientY:box.top+box.height/2}));
  };
  try {
   if(!window.serialArmStudio.motionReduced()){
    modelView.setCameraView('right');
    check(cameraTransition.active,'Ordinary camera changes use a spring');
    prefs.reduceMotion='true';await Promise.resolve();
    check(!cameraTransition.active&&camera.position.clone().sub(controls.target).normalize().x>.999,
     'The application preference finishes an in-flight camera change');
    prefs.reduceMotion='false';wheel();
    check(smoothZoom.active,'Turning motion back on restores wheel smoothing');
   }
   prefs.reduceMotion='true';await Promise.resolve();
   check(!smoothZoom.active,'The application preference finishes in-flight wheel zoom');
   const distance=camera.position.distanceTo(controls.target);
   wheel();
   check(!smoothZoom.active&&camera.position.distanceTo(controls.target)<distance,'Reduced motion zooms without animation');
   modelView.resetView();
   check(!cameraTransition.active,'Reduced motion fits the camera immediately');
  } finally {
   if(previous===undefined)delete prefs.reduceMotion;else prefs.reduceMotion=previous;
  }
  click('.stage-views summary');click('[data-stage="view-front"]');
  await wait(()=>!modelView.cameraTransition.active,'front view');
  const dir=modelView.camera.position.clone().sub(modelView.controls.target).normalize();
  check(!find('.stage-views').open&&dir.y<-.999,'Front view orients the live camera and closes its menu');
  click('[data-stage="in"]');
  await wait(()=>!modelView.cameraTransition.active,'zoom');
  check(parseInt(find('[data-stage="reset"]').textContent,10)>100,'Zoom updates the camera readout');
  click('[data-stage="fit"]');
  await wait(()=>!modelView.cameraTransition.active,'fit');
  click('[data-stage="focus"]');await settle();
  check(grid.hasAttribute('data-focus')&&!find('.model-inspector').getClientRects().length,'Focus hides the inspector',
   {focus:grid.hasAttribute('data-focus'),inspector:getComputedStyle(find('.model-inspector')).display});
  grid.dispatchEvent(new KeyboardEvent('keydown',{key:'Escape',bubbles:true}));
  check(!grid.hasAttribute('data-focus'),'Escape restores the model layout');
  if(grid.dataset.layoutInspector!=='true')click('[data-layout-action="inspector"]');
  if(grid.dataset.layoutTree==='true')click('[data-layout-action="tree"]');
  await settle();
  const parts=find('.stage-parts');
  click('[data-layout-action="tree"]');
  await wait(()=>parts.clientWidth>0&&grid.querySelector(':scope > .model-tree').contains(parts),'tree slide');
  check(grid.querySelector(':scope > .model-tree').contains(parts)&&parts.clientWidth>0,'Detached tree displays the original model objects',
   {layout:grid.dataset.layoutTree,compact:grid.dataset.layoutCompact,parent:parts.parentElement.className,
    width:parts.clientWidth,grid:grid.clientWidth,style:grid.style.cssText});
  click('[data-layout-action="tree"]');await settle();
  check(find('.stage-tree-slot').contains(parts),'Reattaching restores the same controls to the inspector');
  click('.stage-layers summary');await settle();
  const visual=find('.stage-layers [data-model-layer="visual"]');
  visual.click();
  check(!state.modelLayers.visual&&!modelView.layers.visual,'Layer menu hides actual visual meshes');
  visual.click();click('.stage-layers summary');
  await wait(()=>!find('.stage-layers').hasAttribute('data-studio-disclosure-animating'),'layer menu exit');
  check(find('.stage-inspector-slot').contains(visual)&&modelView.layers.visual,'Closing the menu returns the live layer switch to the inspector');
  const rows=parts.querySelectorAll('.tree-row-link');
  const selected=rows[1].querySelector('[data-model-select]'),eye=rows[2].querySelector('[data-model-visible="links"]');
  selected.click();eye.click();
  check(state.modelSelection===selected.dataset.modelSelect&&find('.stage-summary strong').textContent===state.modelSelection&&
   !modelView.linkGroups.get(eye.dataset.modelName).visible,'Hiding a different link preserves selection and inspector details');
  click('#model-show-all');
  check(modelView.linkGroups.get(eye.dataset.modelName).visible,'Show all restores the hidden mesh');

  click('[data-stage=joints]');await settle();
  const shelf=find('.stage-shelf'),field=find('[data-model-number="0"]');
  const previewReady=()=>!previewInFlight&&!previewDirty&&!previewFrame&&shelf.getAttribute('aria-busy')==='false';
  check(find('#model-pose-preview').open&&field.clientWidth>0&&state.modelPositions.every(q=>q===0),'Offline zero pose is editable');
  const config=state.modelData.native.config;
  check(localStorage.getItem(oldKey)===null&&workbenchModel.poses(config).items[0]?.name===zeroName,
    'Legacy shelf imported before the first model render');
  shelf.querySelector('input').value=zeroName;shelf.requestSubmit();
  await wait(()=>workbenchModel.poses(config).items[0]?.preview,'save thumbnail');
  const {items,key}=workbenchModel.poses(config);
  check(items[0]?.name===zeroName&&items[0].q.every(q=>q===0)&&items[0].preview?.startsWith('data:image/webp;base64,'),
   'Offline zero pose saves native coordinates and a thumbnail from the active canvas');
  check(workbenchModel.poses({...config,tool_frame:'other-frame'}).key!==key,'Pose storage is scoped to the tool frame');
  const poseMenu=()=>{
   find('.stage-poses button').dispatchEvent(new KeyboardEvent('keydown',{key:'F10',shiftKey:true,bubbles:true,cancelable:true}));
   return find('.pose-menu:popover-open');
  };
  shelf.querySelector('input').value='Extra pose';shelf.requestSubmit();
  await wait(()=>workbenchModel.poses(config).items.length===2,'save second pose');
  poseMenu().querySelector('button').click();
  const rename=find('#pose-rename');
  rename.value=zeroName;rename.form.requestSubmit();
  check(!find('#pose-error').hidden&&workbenchModel.poses(config).items.length===2,'Duplicate name never replaces another pose');
  const beforeRename=workbenchModel.poses(config).items[0];
  rename.value='  Renamed  ';rename.form.requestSubmit();
  await wait(()=>!find('#confirm-dialog').open,'rename pose');
  check(JSON.stringify(workbenchModel.poses(config).items[0])===JSON.stringify({...beforeRename,name:'Renamed'}),
    'Rename preserves thumbnail and coordinates');
  poseMenu().querySelector('.danger').click();
  find('#confirm-dialog [type=button]').click();
  check(workbenchModel.poses(config).items.length===2,'Cancelling leaves both poses intact');
  poseMenu().querySelector('.danger').click();
  find('#confirm-dialog [type=submit]').click();
  await wait(()=>!find('#confirm-dialog').open,'delete pose');
  check(JSON.stringify(workbenchModel.poses(config).items)===JSON.stringify(items),'Deletion only removes the confirmed pose');
  const {urdf_fingerprint,joint_names,tool_frame}=config;
  const stored=await api.request('pose_library',{config:state.config,model:{urdf_fingerprint,joint_names,tool_frame}});
  check(JSON.stringify(stored.items)===JSON.stringify(items)&&localStorage.getItem(oldKey)===null,
    'A new reader sees only the remaining disk pose and the legacy key stays absent');
  field.parentElement.querySelector('.stage-step:last-child').click();
  check(Number(field.value)===1&&state.modelPositions[0]>0&&shelf.querySelector('[type="submit"]').disabled,
   'Joint step updates the editor and blocks a stale thumbnail while the preview is pending');
  await wait(previewReady,'joint edit');
  click('.stage-poses button');await wait(previewReady,'zero pose recall');
  // The nearest step relative to a fractional URDF minimum may lie beyond
  // a zero upper limit. In that case Chromium uses the preceding valid step.
  function nearestZero(slider){
   const lo=Number(slider.min),hi=Number(slider.max),step=Number(slider.step);
   const index=Math.min(Math.round(-lo/step),Math.floor((hi-lo)/step+1e-9));
   return lo+Math.max(0,index)*step;
  }
  const fields=[...grid.querySelectorAll('[data-model-number]')],sliders=[...grid.querySelectorAll('[data-model-joint]')];
  check(state.modelPositions.every(q=>q===0)&&fields.length===config.joint_names.length&&fields.every(node=>node.valueAsNumber===0)&&
   sliders.length===fields.length&&sliders.every(node=>Math.abs(node.valueAsNumber-nearestZero(node))<1e-8),
   'Recalling the offline zero pose resets every joint and returns sliders to their nearest step',
   {positions:state.modelPositions,fields:fields.map(n=>n.valueAsNumber),sliders:sliders.map(n=>n.valueAsNumber)});
  modelView.setCameraView('isometric',null,{immediate:true});await settle();
  if(studioUiData.library[0].chains){
   // A blocked scene check must not stall the inspector's pose or TCP input.
   await serialArm.fixtureFlags({holdSample:true});
   const moveSlider=value=>{sliders[0].value=value;sliders[0].dispatchEvent(new Event('input',{bubbles:true}));};
   moveSlider(8);await wait(()=>previewInFlight,'native viewer request');
   const origin=find('.stage-point').getBoundingClientRect();
   moveSlider(-12);await settle();
   const handle=find('.stage-point').getBoundingClientRect(),prior=state.modelPositions.slice();
   check(Math.hypot(handle.x-origin.x,handle.y-origin.y)>3&&state.modelData.native.state.positions[0]===0&&
    shelf.getAttribute('aria-busy')==='true','Joint preview moves before the previous native scene result');
   await serialArm.fixtureDrag(Math.round(handle.left+handle.width/2),Math.round(handle.top+handle.height/2));
   await wait(()=>state.modelPositions.some((v,i)=>Math.abs(v-prior[i])>.0001),'viewer drag during delayed sample');
   await settle();
   const next=find('.stage-point').getBoundingClientRect();
   check(Math.hypot(handle.x-next.x,handle.y-next.y)>2&&state.modelData.native.state.positions[0]===0,
    'The TCP and rendered mesh move while Core is still checking an older pose');
   await serialArm.fixtureFlags({holdSample:false});
   await wait(previewReady,'native viewer catch-up');
   check(state.modelPositions.every((v,i)=>Math.abs(v-state.modelData.native.state.positions[i])<1e-7),
    'Only the final inspected pose becomes eligible for saving');
   click('#model-zero');await wait(previewReady,'zero after delayed viewer edit');await settle();
  }
  const tcp=find('.stage-point'),before=tcp.getBoundingClientRect();
  check(tcp.classList.contains('is-draggable')&&before.width>0,'Offline model exposes a TCP drag handle');
  await serialArm.fixtureDrag(Math.round(before.left+before.width/2),Math.round(before.top+before.height/2));
  await wait(()=>state.modelPositions.some(q=>Math.abs(q)>.0001)&&previewReady(),'TCP drag');
  await settle();
  const moved=tcp.getBoundingClientRect();
  check(Math.hypot(moved.x-before.x,moved.y-before.y)>2&&fields.every((input,i)=>
   Math.abs(input.valueAsNumber-state.modelData.native.state.positions[i]*jointDisplaySpec(config.joint_names[i]).factor)<.001),
   'Dragging the TCP moves the rendered tool and synchronizes every angle with the native preview');
  click('#model-zero');await wait(previewReady,'zero after TCP drag');
  click('[data-stage=tcp]');await settle();
  const canvas=modelView.canvas.getBoundingClientRect(),dragEye=modelView.camera.position.clone();
  await serialArm.fixtureDrag(Math.round(canvas.left+canvas.width*.45),Math.round(canvas.top+canvas.height*.44));
  await wait(()=>state.modelPositions.some(q=>Math.abs(q)>.0001)&&previewReady(),'TCP canvas drag');
  check(dragEye.distanceTo(modelView.camera.position)<1e-6&&find('[data-stage=tcp]').getAttribute('aria-pressed')==='true',
   'TCP canvas gesture adjusts the preview without orbiting the camera');
  click('[data-stage=rotate]');click('#model-zero');await wait(previewReady,'zero after canvas drag');
  const toggle='.stage-edit button[data-tcp-gimbal]';
  check(find(toggle).getAttribute('aria-pressed')==='false'&&find('.tcp-gimbal').hidden,'Free drag remains the default');
  click(toggle);await settle();
  check(find(toggle).getAttribute('aria-pressed')==='true'&&!find('.tcp-gimbal').hidden&&
   find('.tcp-gimbal').querySelectorAll('[data-axis]').length===6,'The model viewer exposes three rings and three arrows');
  await dragHandle('[data-ring=X]');
  await wait(()=>state.modelPositions.some(q=>Math.abs(q)>.0001)&&previewReady(),'offline ring');
  click(toggle);click('#model-zero');await wait(previewReady,'zero after rotation');
  if(studioUiData.library[0].chains&&!studioUiData.collisionFixture){
   await serialArm.fixtureViewport({width:2560,height:1440});await settle();
   const box=firstCanvas.getBoundingClientRect(),x=Math.round(box.left+box.width*.4),y=Math.round(box.top+box.height*.5);
   const width=firstCanvas.width,height=firstCanvas.height,full=modelView.renderer.info.render.triangles;
   await serialArm.fixturePointer('mouseDown',x,y);
   await serialArm.fixturePointer('mouseMove',x+40,y-10);
   await wait(()=>firstCanvas.width<width&&modelView.orbiting,'large stage orbit');
   const moving=modelView.renderer.info.render.triangles;
   check(moving<full&&firstCanvas.getBoundingClientRect().width===box.width&&
    [...modelView.dragMeshes].every(([mesh,item])=>mesh.geometry===item.original),
    'Large orbit reduces drawn triangles without changing hit geometry or CSS coordinates',{full,moving});
   await serialArm.fixturePointer('mouseUp',x+40,y-10);
   await wait(()=>!modelView.orbiting&&firstCanvas.width===width&&firstCanvas.height===height,'restore large stage');
   check(modelView.renderer.info.render.triangles>moving,'Release restores full resolution and mesh detail');
   modelView.setCameraView('isometric',null,{immediate:true});
  }
  const drawsBeforeResize=modelView.drawCount;
  await serialArm.fixtureViewport({width:1000,height:720});await settle();
  await wait(()=>modelView.resizeTimer==null&&modelView.drawCount>=drawsBeforeResize+2&&!modelView.needsRender,'settled resize redraw');
  check(modelView.canvas.width===Math.floor(modelView.container.clientWidth*modelView.renderer.getPixelRatio())&&
   modelView.canvas.height===Math.floor(modelView.container.clientHeight*modelView.renderer.getPixelRatio()),
   'An idle model redraws at the final drawing buffer size after resizing');
  const frame=stage.getBoundingClientRect();
  const inside=['.model-tools','.stage-coordinates','.stage-zoom','.stage-edit'].every(selector=>{
   const box=find(selector).getBoundingClientRect();
   return box.width>0&&box.left>frame.left&&box.right<frame.right&&box.top>frame.top&&box.bottom<frame.bottom;
  });
  check(innerWidth===1000&&inside&&shelf.scrollWidth<=shelf.clientWidth,'Narrow stage keeps its floating controls inset and pose shelf within bounds');
  await goto('settings');await goto('model');
  check(modelView===firstView&&modelView.canvas===firstCanvas&&find('.stage-poses button')?.title===zeroName,
   'The saved offline zero pose and original model canvas survive navigation');
  state.readiness.commissioning={selected_path:'MIT',groups:[{id:'path',steps:[{id:'gravity_verification',label:'Gravity compensation'}]}]};
  state.commissioningContext={profile:JSON.stringify(profileWorkspaceIdentity()),task:'gravity_verification',path:'MIT'};
  render();await mountCurrentPreview();await settle();
  if(find('.model-workspace').dataset.layoutInspector!=='true')click('[data-layout-action=inspector]');
  await settle();
  const button=find('#model-pose-preview summary').getBoundingClientRect();
  check(button.height>0&&button.bottom<innerHeight&&find('.stage-shelf').getBoundingClientRect().bottom<innerHeight&&
   find('.commission-context').getBoundingClientRect().bottom<=find('.stage-surface').getBoundingClientRect().top,
   'The commissioning banner leaves the pose library and joint editor visible',
   {button:button.toJSON(),height:innerHeight,shelf:find('.stage-shelf').getBoundingClientRect().bottom,
    banner:find('.commission-context').getBoundingClientRect().bottom,stage:find('.stage-surface').getBoundingClientRect().top});
  if(studioUiData.library[0].chains){
   await serialArm.fixtureViewport({width:1700,height:1040});await settle();
   state.commissioningContext=null;
   const q=[-8.251,-.557,-2.153,1.191,.579,-4.339].map(v=>v*Math.PI/180);
   const measured=await api.request('model_preview',{config:state.config,positions:q});
   state.workbenchTab='control';await goto('workbench');await settlePreview();
   const offlineCanvas=modelView.canvas;
   const connect=id=>{
    syncStationSession({state:'running',mode:'workbench',session_id:id});
    render();
   };
   connect('isolated');
   state.telemetry={valid:true,write_enabled:true,hardware_connected:true,impedance_mode:'RIGID',feedback_age_ms:1,feedback_receive_ns:1000000,sequence:1,robot_state:'INACTIVE',
    joint_names:config.joint_names,joint:{pos:q.slice(),vel:positionsZero(),tor:positionsZero()},frames:measured.state.frames};
   const limits=config.joint_names.map(name=>state.modelData.model.joints.find(j=>j.name===name).limit);
   state.telemetry.safety_limits={min_pos:limits.map(l=>l.lower),max_pos:limits.map(l=>l.upper),pos_margin:positionsZero()};
   const scope=stationScopes.get(stationSelection.groupId);
   scope.session=state.session;scope.telemetry=state.telemetry;
   // A software WebGL frame can block JS timers longer than the feedback
   // timeout. Model a continuous stream, then explicitly stop it below.
   const heartbeat=active=>{
    for(const [object,key] of [[scope,'receivedAt'],[state,'telemetryReceivedAt']]){
     Object.defineProperty(object,key,{configurable:true,enumerable:true,...(active?
      {get:()=>Date.now(),set:()=>{}}:{value:0,writable:true})});
    }
   };
   heartbeat(true);
   updateWorkbenchLive();await settlePreview();
   const projector=modelView.createTargetProjector(state.modelData),predicted=projector(q).state;
   const frameError=Math.max(...predicted.frames.map(frame=>{
    const actual=measured.state.frames.find(item=>item.name===frame.name);
    return Math.hypot(...actual.position.map((v,i)=>v-frame.position[i]));
   }));
   const jacobianError=Math.max(...predicted.tool_jacobian.slice(0,3).flatMap((row,i)=>
    row.map((v,j)=>Math.abs(v-measured.state.tool_jacobian[i][j]))));
   check(frameError<1e-7&&jacobianError<1e-7,'Local target projection matches native FK and translational Jacobian',{frameError,jacobianError});
   await wait(()=>graphicsState.ghostKey,'checked target');
   refreshWorkbenchTargetFields();updateWorkbenchModel();
   const marker=find('.ref-marker'),range=find('[data-target-range="0"]');
   check(modelView.canvas===offlineCanvas&&find('#refText').textContent==='Target draft'&&!range.disabled&&marker.classList.contains('is-draggable')&&!marker.hidden,
    'Connected inactive arm exposes drag for the draft only',{marker:marker.className,text:find('#refText').textContent,reused:modelView.canvas===offlineCanvas,range:range.disabled,problem:workbenchTargetProblem()});
   check(Math.abs(+range.min-limits[0].lower*180/Math.PI)<1e-6&&range.max===find('#target-value-0').max,
    'Slider and numeric field adopt the first live limits after connecting',{min:range.min,max:range.max});
   const ghost=()=>modelView.ghostLinkGroups.get(config.tool_frame).matrix.elements.slice(12,15);
   const results=find('#station-interference-results');
   const [currentDetails,targetDetails]=results.querySelectorAll('details');
   const renderer=modelView.renderer,setSize=renderer.setSize;
   let resizes=0,blankFrames=0;
   renderer.setSize=function(...args){
    const before=modelView.drawCount;
    resizes++;
    queueMicrotask(()=>{if(modelView.drawCount===before)blankFrames++;});
    return setSize.apply(this,args);
   };
   for(const details of [currentDetails,targetDetails]){
    details.querySelector('summary').click();
    await wait(()=>details.open&&!details.hasAttribute('data-studio-disclosure-animating'),'gripper details');
    await settle();
   }
   renderer.setSize=setSize;
   check(resizes>0&&!blankFrames&&currentDetails.open&&targetDetails.open,'Expanding gripper checks never exposes a cleared WebGL buffer',{resizes,blankFrames});
   const canvasHeight=()=>modelView.canvas.getBoundingClientRect().height;
   const expandedHeight=canvasHeight();
   const stableDetails=()=>currentDetails.isConnected&&targetDetails.isConnected&&currentDetails.open&&targetDetails.open&&canvasHeight()===expandedHeight;
   await serialArm.fixtureFlags({holdSample:true});
   range.scrollIntoView({block:'center',behavior:'instant'});await settle();
   const bounds=range.getBoundingClientRect();
   const pointer=(type,t)=>serialArm.fixturePointer(type,Math.round(bounds.left+bounds.width*t),Math.round(bounds.top+bounds.height/2));
   await pointer('mouseDown',.5);
   for(const t of [.54,.57,.46]){
    const before=range.value,drawn=modelView.drawCount;
    await pointer('mouseMove',t);
    await wait(()=>range.value!==before&&modelView.drawCount>drawn,'held slider '+t);
    const sample={...state.telemetry,sequence:state.telemetry.sequence+1,feedback_receive_ns:state.telemetry.feedback_receive_ns+1000000};
    recordScopedEvent({event:'telemetry',workspace_group:stationSelection.groupId,session_id:state.session.session_id,data:sample});
    acceptTelemetrySnapshot(sample);updateWorkbenchLive();await settle();
    const tip=projector(state.workbenchTargets).state.frames.find(frame=>frame.name===config.tool_frame).position;
    check(stableDetails()&&document.activeElement===range&&!graphicsState.ghostKey&&find('#target-move').disabled&&
     Math.abs(state.workbenchTargets[0]*180/Math.PI-range.valueAsNumber)<.001&&
     ghost().every((v,i)=>Math.abs(v-tip[i])<1e-7)&&results.querySelector('[data-target-label]').textContent==='Last target',
     'Held slider previews before mouseup with incoming telemetry at '+t,{value:range.value,draws:modelView.drawCount-drawn,height:canvasHeight(),expandedHeight,current:currentDetails.isConnected,open:currentDetails.open,target:targetDetails.isConnected,targetOpen:targetDetails.open,focus:document.activeElement===range,problem:workbenchTargetProblem(),tip,ghost:ghost()});
   }
   await pointer('mouseUp',.46);
   for(const value of [12,18,-8]){
    const prev=ghost(),drawn=modelView.drawCount;
    range.value=value;range.dispatchEvent(new Event('input',{bubbles:true}));
    await wait(()=>modelView.drawCount>drawn&&ghost().some((v,i)=>Math.abs(v-prev[i])>1e-4),'local slider draw '+value);
    const tip=projector(state.workbenchTargets).state.frames.find(frame=>frame.name===config.tool_frame).position;
    check(!graphicsState.ghostKey&&find('#target-move').disabled&&Math.abs(state.workbenchTargets[0]-value*Math.PI/180)<.001&&
     stableDetails()&&ghost().every((v,i)=>Math.abs(v-tip[i])<1e-7)&&
     Math.abs(parseFloat(find('.ref-axes output').textContent)-value)<.1,
     'Fine adjustment redraws while the scene check is pending at '+value,{height:canvasHeight(),expandedHeight,tip,ghost:ghost()});
   }
   await settle();
   const origin=marker.getBoundingClientRect(),prev=state.workbenchTargets.slice();
   await serialArm.fixtureDrag(Math.round(origin.left+origin.width/2),Math.round(origin.top+origin.height/2));
   await wait(()=>state.workbenchTargets.some((v,i)=>Math.abs(v-prev[i])>.0001),'connected TCP draft');
   await settle();
   const moved=marker.getBoundingClientRect(),draft=state.workbenchTargets.slice();
   check(Math.hypot(moved.x-origin.x,moved.y-origin.y)>2&&!graphicsState.ghostKey&&
    q.every((v,i)=>state.telemetry.joint.pos[i]===v&&Math.abs(find('#target-value-'+i).valueAsNumber-draft[i]*180/Math.PI)<.001),
    'Dragging the TCP changes the target fields and overlay without touching feedback or authorizing Move');
   await serialArm.fixtureFlags({holdSample:false});
   await wait(()=>graphicsState.ghostKey&&graphicsState.ghostKey===state.ghostRequestKey,'latest checked target');
   check(stableDetails(),'Scene results preserve both gripper disclosures and viewport height across target changes');
   const checked=await api.request('model_preview',{config:state.config,positions:draft});
   const tip=checked.state.frames.find(f=>f.name===config.tool_frame).position;
   check(ghost().every((v,i)=>Math.abs(v-tip[i])<1e-7)&&find('#target-move').disabled,
    'Only the latest checked pose survives delayed results and inactive status still blocks Move');
   state.telemetry.robot_state='ACTIVE';updateWorkbenchLive();await queueStationPose();
   const screenshot=[28.652,.688,1.126,-.710,.579,10.262].map(v=>v*Math.PI/180);
   state.workbenchTargets=screenshot.slice();
   const beforeInvalid=(await serialArm.fixtureStats()).calls.length;
   markWorkbenchTargetEdited();await queueStationPose();await settle();
   const followsDraft=()=>{
    const tip=projector(state.workbenchTargets).state.frames.find(frame=>frame.name===config.tool_frame).position;
    return modelView.ghostRoot?.visible&&ghost().every((v,i)=>Math.abs(v-tip[i])<1e-7);
   };
   const invalidAxes=()=>[...document.querySelectorAll('[data-target-joint][aria-invalid="true"]')].map(n=>n.dataset.targetJoint).join();
   check(invalidAxes()==='1,2'&&marker.classList.contains('is-draggable')&&followsDraft()&&state.workbenchTargets.every((v,i)=>v===screenshot[i])&&
    workbenchTargetProblem().includes('joint2')&&!graphicsState.ghostKey&&!state.ghostRequestKey&&!workbenchTargetMayMove()&&
    find('#target-move').disabled&&results.querySelector('[data-scene-target]').textContent.includes('Preview only'),
    'ACTIVE with J2 and J3 beyond zero retains the exact purple draft and draggable TCP without authorizing Move',
    {marker:marker.className,follows:followsDraft(),checked:graphicsState.ghostKey,issue:workbenchTargetProblem(),invalid:invalidAxes()});
   range.value=24;range.dispatchEvent(new Event('input',{bubbles:true}));await queueStationPose();await settle();
   check(followsDraft()&&state.workbenchTargets[0]!==screenshot[0]&&state.workbenchTargets[1]===screenshot[1]&&
    !(await serialArm.fixtureStats()).calls.slice(beforeInvalid).some(c=>c.target)&&!workbenchTargetMayMove(),
    'A J1 slider edit redraws locally and leaves out-of-range values out of native checks');
   const recovery=marker.getBoundingClientRect();
   const center=[Math.round(recovery.left+recovery.width/2),Math.round(recovery.top+recovery.height/2)];
   await serialArm.fixturePointer('mouseDown',...center);
   await serialArm.fixturePointer('mouseUp',...center);
   check(invalidAxes()==='1,2'&&state.workbenchTargets[1]===screenshot[1]&&state.workbenchTargets[2]===screenshot[2],
    'Clicking without motion does not rewrite a draft');
   await serialArm.fixtureDrag(...center);
   await wait(()=>!workbenchTargetProblem()&&graphicsState.ghostKey,'repair out-of-range target with TCP');
   check(!invalidAxes()&&followsDraft()&&state.workbenchTargets.every((v,i)=>v>=limits[i].lower&&v<=limits[i].upper)&&
    q.every((v,i)=>state.telemetry.joint.pos[i]===v),'Dragging the preview restores bounded targets without moving the measured arm');
   const gizmo='#refCamera button[data-tcp-gimbal]';
   click(gizmo);await settle();
   check(!find('.tcp-gimbal').hidden&&localStorage.getItem('studio-tcpGimbal')==='true','Joint control exposes the shared persisted gizmo');
   for(const selector of ['[data-ring=X]','[data-linear=X]']){
    const start=state.workbenchTargets.slice();
    await dragHandle(selector);
    await wait(()=>state.workbenchTargets.some((v,i)=>Math.abs(v-start[i])>.0001)&&graphicsState.ghostKey,'live '+selector);
    check(followsDraft()&&q.every((v,i)=>v===state.telemetry.joint.pos[i]),'Connected '+selector+' updates the ghost and leaves feedback untouched');
   }
   const restored=state.workbenchTargets.slice();
   state.workbenchTargets[0]=null;markWorkbenchTargetEdited();await queueStationPose();await settle();
   check(!marker.classList.contains('is-draggable')&&!modelView.ghostRoot?.visible&&!graphicsState.ghostKey,
    'An incomplete numeric input cannot become a drawable target');
   state.workbenchTargets=restored;markWorkbenchTargetEdited();
   await wait(()=>graphicsState.ghostKey&&marker.classList.contains('is-draggable'),'restore finite draft');
   state.telemetry.robot_state='INACTIVE';
   heartbeat(false);updateWorkbenchModel();await settle();
   check(!marker.classList.contains('is-draggable')&&!graphicsState.ghostKey,'Stale feedback cancels target dragging');
   const snapshot=state.telemetry;
   syncStationSession({state:'exited',mode:'workbench',session_id:state.session.session_id});
   scope.telemetry=null;render();await settlePreview();
   check(!find('.ref-marker').classList.contains('is-draggable')&&!state.workbenchTargets.length&&!graphicsState.ghostKey,
    'Disconnect clears the drag target and invalidates the checked overlay');
   heartbeat(true);
   connect('reconnected');
   scope.telemetry=state.telemetry=snapshot;
   updateWorkbenchLive();await settlePreview();
   await wait(()=>graphicsState.ghostKey&&find('.ref-marker')?.classList.contains('is-draggable'),'reconnected target');
   check(modelView.canvas===offlineCanvas&&document.querySelectorAll('#refLower').length===1&&
    document.querySelectorAll('.ref-marker').length===1&&state.workbenchTargets.every((v,i)=>v===q[i]),
    'Reconnecting binds one live target to the retained canvas and discards old edits');
   await goto('settings');await goto('workbench');await settlePreview();
   await wait(()=>graphicsState.ghostKey&&find('.ref-marker')?.classList.contains('is-draggable'),'connected on entry');
   check(find('#refText').textContent==='Target draft','Entering joint motion while connected binds the active session');
   check(!find('.tcp-gimbal').hidden&&find(gizmo).getAttribute('aria-pressed')==='true','Gizmo preference survives reconnect and navigation');
   heartbeat(false);
   const stats=await serialArm.fixtureStats();
   check(!stats.calls.some(c=>/command|enable|move|start_session/.test(c.name)),'No hardware actions while previewing the connected fixture');
  }else{
   await serialArm.fixtureViewport({width:1700,height:1040});
   state.commissioningContext=null;
   state.workbenchTab='control';await goto('workbench');await settlePreview();
   click('[data-ref="poses"]');
   const library=find('#ref-library');
   check(library.children[1]?.firstChild.textContent===zeroName,'Reference panel reads the model shelf');
   library.querySelector('input').value='Reference pose';
   library.querySelector('button').click();
   await wait(()=>workbenchModel.poses(config).items.length===2,'reference pose save');
   const editor=document.createElement('div');
   editor.innerHTML=teachCompositionHtml({draft:true,visits:[],algorithm:'stop'},false);
   const names=[...editor.querySelectorAll('#teach-pose-choice option')].map(option=>option.textContent);
   check(names.join('|')==='Reference pose|'+zeroName,'Teach composition reads both sources in the same order');
   await goto('model');
   check(find('.stage-poses button')?.title==='Reference pose','Reference pose returns to the model shelf');
  }
  const stats=await serialArm.fixtureStats();
  check(JSON.stringify(stats.reads)===JSON.stringify(initial.reads)&&stats.calls.filter(c=>c.name==='model_preview').length>=2,
   'Pose edits reuse preloaded meshes and exercise the read-only preview path');
  return {checks:lifecycleChecks,initialReads,stats,graphics:'Actual Three.js, Electron WebGL renderer',scenario:'Offline zero pose'};
 }
 function positionsZero(){return studioUiData.editor.joint_names.map(()=>0);}
}
app.whenReady().then(async()=>{
 const poseRoot=fs.mkdtempSync(path.join(fixture.directory,'pose-store-'));
 ipcMain.handle('fixture-pose-library',(_event,params)=>{
  const result=spawnSync(backend.python,['-B','-c',`
import json, sys
from pathlib import Path
from pose_library import pose_library
root = Path(sys.argv[1])
params, model = json.load(sys.stdin)
info = dict(profile=params['config']['profile'], profile_file=root/'profiles.yaml', model_identity=model)
print(json.dumps(pose_library(info, root, params)))
`,poseRoot],{cwd:path.join(launcher,'backend'),env:backend.env,encoding:'utf8',timeout:10000,
    input:JSON.stringify([params,data.model.native.config])});
  if(result.status!==0)throw Error(result.stderr);
  return JSON.parse(result.stdout);
 });
 const win=new BrowserWindow({width:1200,height:900,frame:false,show:true,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false}});
 ipcMain.handle('fixture-model-pointer',(_event,type,x,y)=>{
  win.webContents.sendInputEvent({type,x,y,button:'left',clickCount:1,modifiers:type==='mouseMove'?['leftButtonDown']:[]});
 });
 ipcMain.handle('fixture-model-drag',async(_event,x,y)=>{
  win.webContents.sendInputEvent({type:'mouseDown',x,y,button:'left',clickCount:1});
  await new Promise(resolve=>setTimeout(resolve,60));
  win.webContents.sendInputEvent({type:'mouseMove',x:x+8,y:y-12,button:'left',modifiers:['leftButtonDown']});
  win.webContents.sendInputEvent({type:'mouseUp',x:x+8,y:y-12,button:'left',clickCount:1});
 });
 ipcMain.handle('fixture-model-preview',(_event,q)=>{
  if(!workbenchModelOnly)return data.model.native;
  const result=spawnSync(path.join(manifest.install_prefix,'bin/serial_arm_model_probe'),
   ['--config',data.editor.core_path,'--positions',q.join(',')],{env:backend.env,encoding:'utf8',timeout:10000});
  if(result.status!==0)throw Error(result.stderr);
  return JSON.parse(result.stdout);
 });
 ipcMain.handle('lifecycle-fixture-viewport',(_event,size)=>{win.setContentSize(size.width,size.height);});
 const deadline=setTimeout(()=>app.exit(1),120000);
 win.webContents.on('render-process-gone',(_event,details)=>{fs.writeFileSync(path.join(output,'renderer-crash.json'),JSON.stringify(details,null,2));console.error('MODEL_LIFECYCLE_RENDERER_GONE',details);app.exit(1);});
 win.webContents.on('console-message',(_event,level,message)=>{if(level>=3)console.error('MODEL_LIFECYCLE_CONSOLE',message);});
 try {
  await win.loadFile(fixture.index);
  await win.webContents.executeJavaScript('document.fonts.ready.then(()=>new Promise(r=>setTimeout(r,100)))');
  const report=await win.webContents.executeJavaScript('('+verifyLifecycle.toString()+')('+workbenchModelOnly+')');
  fs.writeFileSync(path.join(output,'model-lifecycle.png'),(await win.webContents.capturePage()).toPNG());
  await win.webContents.executeJavaScript('disposeModelPreview();void 0');
  report.geometrySource=process.argv.includes('--collision-geometry')?'Actual URDF collision STL rendered as visual; real native forward kinematics':'Actual URDF visual GLB and collision STL';
  fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(report,null,2));
  console.log((workbenchModelOnly?'MODEL_WORKBENCH_ZERO_PASS ':'MODEL_LIFECYCLE_PASS ')+JSON.stringify({checks:report.checks.length,initialReads:report.initialReads,report:path.join(output,'report.json')}));
 } catch(error) {
  fs.writeFileSync(path.join(output,'failure.json'),JSON.stringify({error:error.stack,checks:await win.webContents.executeJavaScript('window.lifecycleChecks||[]')},null,2));throw error;
 } finally {clearTimeout(deadline);if(!win.isDestroyed())win.destroy();app.quit();}
}).catch(error=>{console.error(error.stack);app.exit(1);});
