/* Actual production renderer/Three.js lifecycle with isolated read-only data.
 * DISPLAY=:1 node_modules/.bin/electron --no-sandbox --use-gl=angle \
 * --use-angle=swiftshader --enable-unsafe-swiftshader scripts/verify-model-lifecycle.cjs
 * --collision-geometry uses the same URDF's actual collision STL for visual rendering.
 */
const {app,BrowserWindow,ipcMain}=require('electron');
const fs=require('node:fs'),path=require('node:path'),{spawnSync}=require('node:child_process');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const launcher=path.resolve(__dirname,'..'),repo=path.resolve(launcher,'../..');
const arg=process.argv.indexOf('--out'),output=path.resolve(arg<0?'/tmp/serialarm-model-lifecycle':process.argv[arg+1]);
if(!output.startsWith('/tmp/'))throw Error('Fixture output must be inside /tmp');
const fixture=buildFixture(path.join(output,'fixture'),{model:true});
const dataPath=path.join(fixture.directory,'data.json'),data=JSON.parse(fs.readFileSync(dataPath,'utf8'));
data.library=[{id:'first',profile:data.editor.profile,source:'builtin'},{id:'copy',profile:'fixture_model_copy',source:'builtin'},
 {id:'scoped',profile:'fixture_scoped',source:'builtin',chains:[{id:'main',name:'Main'}]}];
const {developmentBackend}=require('../desktop/native-runtime.cjs'),backend=developmentBackend(repo);
const manifest=JSON.parse(fs.readFileSync(path.join(repo,'.install/manifest.json'),'utf8'));
const positions=data.editor.joint_names.map(()=>.1);
const native=spawnSync(path.join(manifest.install_prefix,'bin/serial_arm_model_probe'),['--config',data.editor.core_path,'--positions',positions.join(',')],{env:backend.env,encoding:'utf8',timeout:10000});
if(native.status!==0)throw Error(native.stderr);
data.actualNative=JSON.parse(native.stdout);
if(process.argv.includes('--collision-geometry'))for(const link of data.model.model.links)link.visuals=structuredClone(link.collisions||[]);
fs.writeFileSync(dataPath,JSON.stringify(data));
function fixtureApi(){
 const {contextBridge,ipcRenderer}=require('electron'),fs=require('node:fs'),path=require('node:path');
 const data=require('__DATA_PATH__'),calls=[],reads={};let mode='normal',flags={},scene;
 const fail=name=>{throw Error('Read-only lifecycle fixture rejects '+name);};
 contextBridge.exposeInMainWorld('studioUiData',data);
 contextBridge.exposeInMainWorld('serialArm',{
  prefs:async()=>({theme:'light',language:'en'}),savePrefs:async()=>({}),
  request:async(name,arg={})=>{calls.push({name,profile:arg.config?.profile});
   if(name==='status')return {installed:true,session:{state:'idle'}};
   if(name==='logs')return '';if(name==='profile_library')return {profiles:data.library};
   if(name==='profiles')return {profiles:data.library.map(p=>({name:p.profile}))};
   if(name==='inspect')return {...data.info,profile:arg.profile,available:{...data.info.available,model:!flags.unavailable},model_identity:{urdf:data.editor.urdf_path,profile:arg.profile,revision:flags.revision||0}};
   if(name==='readiness')return {state:'configuring',checks:{},evidence:{},control_available:true};
   if(name==='profile_editor_load')return {...structuredClone(data.editor),profile:arg.config.profile};
   if(name==='geometry_fixed_state')return {active:false,suggested_frame:''};
   if(name==='trajectory_list')return {items:[]};
   if(name==='geometry_repeat_status')return {supported:false,reason:'Read-only fixture'};
   if(name==='model'){if(flags.modelError)throw Error('Fixture native model load failure');return {...structuredClone(data.model),profile:arg.config.profile};}
   if(name==='model_preview')return structuredClone(data.model.native);
   if(name==='scene_configure'){
    while(flags.holdScene)await new Promise(resolve=>setTimeout(resolve,10));
    if(flags.sceneError)throw Error('Fixture scene configuration failure');
    scene={revision:1,models:arg.models.map(({id})=>({id,model:data.model.model})),
     groups:arg.groups.map(({id,model})=>({id,model,write_enabled:false,joints:data.model.model.joints.filter(joint=>joint.controlled)}))};
    return scene;
   }
   if(name==='scene_sample')return {current:{frames:scene.models.flatMap(({id})=>
    data.model.native.state.frames.map(frame=>({...frame,name:id+':'+frame.name}))),contacts:[],unavailable:[],missing:[],checked:true}};
   if(name==='hardware_inspect')return {plugin:'serial_arm_hardware_damiao',drivers:[]};
   return fail(name);
  },
  modelResource:async(file)=>{const p=path.resolve(file);if(!data.model.mesh_files.includes(p))return fail('modelResource outside fixture');reads[p]=(reads[p]||0)+1;await new Promise(r=>setTimeout(r,12));if(flags.resourceError)throw Error('Fixture mesh read failure');return {path:p,extension:path.extname(p).toLowerCase(),data:Uint8Array.from(fs.readFileSync(p)).buffer};},
  graphics:{status:async()=>({effectiveMode:mode,requestedMode:mode,requiresRestart:false,status:'ready'}),report:async()=>({}),setMode:async(value)=>{mode=value;return {};}},
  fixtureStats:async()=>({calls,reads}),fixtureFlags:async(value)=>{flags={...flags,...value};},
  fixtureViewport:async(size)=>ipcRenderer.invoke('lifecycle-fixture-viewport',size),
  onEvent:()=>{},onCloseRequest:()=>{},window:()=>{},selectProfile:async()=>null,selectProfilePackage:async()=>null,
  revealFile:async()=>{},clipboard:{write:async()=>{},read:async()=>''}
 });
}
fs.writeFileSync(fixture.preload,'('+fixtureApi.toString().replace("'__DATA_PATH__'",JSON.stringify(dataPath))+')()');
app.setPath('userData',path.join(output,'electron-userdata'));
async function verifyLifecycle(){
 window.lifecycleChecks=[];
 const check=(ok,name,evidence)=>{if(!ok)throw Error(name+' '+JSON.stringify(evidence));lifecycleChecks.push({name,...(evidence?{evidence}:{})});};
 const settle=()=>new Promise(r=>setTimeout(()=>requestAnimationFrame(()=>requestAnimationFrame(r)),100));
 const settlePreview=async()=>{
  const started=performance.now();
  while(document.querySelector('[data-workspace-preview][data-studio-disclosure-animating]')&&performance.now()-started<2500)await new Promise(requestAnimationFrame);
  await mountCurrentPreview();await settle();
 };
 const open=async id=>{await blockingOperation('Opening Profile...',()=>openLibraryEntry(id));await settle();};
 const goto=async page=>{await navigate(page);await mountCurrentPreview();await settle();};
 const clickStudioRoute=async route=>{await studioNavigate(route);await settlePreview();};
 const total=s=>Object.values(s.reads).reduce((a,b)=>a+b,0);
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
 const taskBox=document.querySelector('.workbench-task').getBoundingClientRect(),layoutBox=document.querySelector('.studio-workspace-layout').getBoundingClientRect();
 value={sameView:modelView===firstView,sameCanvas:modelView.canvas===firstCanvas,sameRenderer:modelView.renderer===firstRenderer,paused:modelView.paused,open:preview().open,taskWidth:taskBox.width,layoutWidth:layoutBox.width};
 check(value.sameView&&value.sameCanvas&&value.sameRenderer&&value.paused&&!value.open&&value.taskWidth>=value.layoutWidth-32,'Monitor prioritizes live data and keeps its model retained and paused',value);
 const monitorDraws=modelView.drawCount,monitorCalls=(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length;
 await updateStartGhost(true);modelView.requestRender();await settle();
 check(modelView.drawCount===monitorDraws&&modelView.animationFrame===null&&modelView.frameTimer===null&&(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length===monitorCalls,'Collapsed monitor preview schedules no draw, timer or ghost request');
 preview().querySelector(':scope > summary').click();await settlePreview();
 check(preview().open&&modelView===firstView&&modelView.canvas===firstCanvas&&!modelView.paused,'Monitor preview opens by attaching and resuming the retained canvas');
 preview().querySelector(':scope > summary').click();await settlePreview();
 await clickStudioRoute('workbench:control');
 check(preview().open&&modelView===firstView&&!modelView.paused,'Returning to wide control restores the mounted preview without rebuilding');
 await serialArm.fixtureViewport({width:1000,height:720});await settlePreview();
 const firstTaskSection=document.querySelector('.workbench-task .workspace-section');
 value={width:innerWidth,height:innerHeight,dock:document.querySelector('.studio-workspace-layout').dataset.layoutDock,open:preview().open,paused:modelView.paused,modelHeight:modelView.container.clientHeight,afterPrimary:preview().getBoundingClientRect().top>=document.querySelector('.workbench-task').getBoundingClientRect().bottom};
 check(value.width===1000&&value.dock==='bottom'&&value.open&&!value.paused&&value.afterPrimary&&value.modelHeight>=180,'Narrow control keeps a usable model below its primary task',value);
 preview().querySelector(':scope > summary').click();await settlePreview();
 check(!preview().open&&modelView.paused,'Explicitly collapsing the narrow model pauses its preview');
 const narrowInput=document.querySelector('#workbench-speed'),inputValue=narrowInput?.value;
 const hiddenNarrowDraws=modelView.drawCount,narrowStats=await serialArm.fixtureStats();
 await updateStartGhost(true);modelView.requestRender();await settle();
 check(modelView.drawCount===hiddenNarrowDraws&&modelView.animationFrame===null&&modelView.frameTimer===null&&(await serialArm.fixtureStats()).calls.filter(c=>c.name==='model_preview').length===narrowStats.calls.filter(c=>c.name==='model_preview').length,'Narrow collapsed preview performs no hidden ghost request or draw');
 preview().querySelector(':scope > summary').click();await settlePreview();
 check(preview().open&&modelView===firstView&&modelView.canvas===firstCanvas&&modelView.renderer===firstRenderer&&!modelView.paused&&(!narrowInput||narrowInput.isConnected&&narrowInput.value===inputValue),'Narrow preview expansion preserves renderer, canvas and current task inputs');
 modelView.camera.position.multiplyScalar(1.1);const narrowCamera=modelView.camera.position.toArray();
 preview().querySelector(':scope > summary').click();await settlePreview();
 check(modelView.paused&&!modelView.controls.enabled,'Narrow preview collapse pauses camera controls');
 preview().querySelector(':scope > summary').click();await settlePreview();
 check(modelView.camera.position.toArray().every((v,i)=>Math.abs(v-narrowCamera[i])<1e-9),'Narrow preview reopening preserves its camera');
 check(JSON.stringify((await serialArm.fixtureStats()).reads)===JSON.stringify(narrowStats.reads),'Monitor and narrow preview disclosure reuse all loaded model resources');
 await serialArm.fixtureViewport({width:1200,height:900});await settlePreview();
 await goto('geometry');preview().querySelector(':scope > summary').click();await settlePreview();check(modelView===firstView,'Geometry reuses instance');
 await goto('calibration');check(modelView===firstView,'Calibration reuses instance');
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
 await goto('geometry');if(!preview().open)preview().querySelector(':scope > summary').click();await settlePreview();check(modelView!==lostView&&modelView?.modelLoaded,'A different preview slot cannot attach the lost context');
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
 const stats=await serialArm.fixtureStats(),allowed=['status','logs','profile_library','profiles','inspect','readiness','model','model_preview','profile_editor_load','hardware_inspect','geometry_fixed_state','trajectory_list','geometry_repeat_status','scene_configure','scene_sample'];
 check(JSON.stringify(stats.reads)===JSON.stringify(scopedStats.reads)&&stats.calls.filter(c=>c.name==='scene_configure').length===1,
  'Scoped navigation reuses prepared scene and mesh resources');
 check(stats.calls.every(c=>allowed.includes(c.name)),'Fixture makes only isolated read-only requests, no device command',stats.calls.filter(c=>!allowed.includes(c.name)));
 await goto('lifecycle'); invalidateStationScene();
 await serialArm.fixtureFlags({sceneError:true});
 const sceneError=await preloadAvailableProfileModel();
 check(sceneError?.message.includes('Fixture scene configuration failure')&&!modelView&&!graphicsState.current?.fault,
  'Scene failure discards the pending preview without reporting a renderer fault');
 clearInterval(fixtureFreshness);
 return {checks:lifecycleChecks,initialReads,stats,graphics:'Actual Three.js, explicitly selected Electron SwiftShader'};
 function positionsZero(){return studioUiData.editor.joint_names.map(()=>0);}
}
app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1200,height:900,frame:false,show:true,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false}});
 ipcMain.handle('lifecycle-fixture-viewport',(_event,size)=>{win.setContentSize(size.width,size.height);});
 const deadline=setTimeout(()=>app.exit(1),30000);
 win.webContents.on('render-process-gone',(_event,details)=>{fs.writeFileSync(path.join(output,'renderer-crash.json'),JSON.stringify(details,null,2));console.error('MODEL_LIFECYCLE_RENDERER_GONE',details);app.exit(1);});
 win.webContents.on('console-message',(_event,level,message)=>{if(level>=3)console.error('MODEL_LIFECYCLE_CONSOLE',message);});
 try {
  await win.loadFile(fixture.index);
  await win.webContents.executeJavaScript('document.fonts.ready.then(()=>new Promise(r=>setTimeout(r,100)))');
  const report=await win.webContents.executeJavaScript('('+verifyLifecycle.toString()+')()');
  fs.writeFileSync(path.join(output,'model-lifecycle.png'),(await win.webContents.capturePage()).toPNG());
  await win.webContents.executeJavaScript('disposeModelPreview();void 0');
  report.geometrySource=process.argv.includes('--collision-geometry')?'Actual URDF collision STL rendered as visual; real native forward kinematics':'Actual URDF visual GLB and collision STL';
  fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(report,null,2));
  console.log('MODEL_LIFECYCLE_PASS '+JSON.stringify({checks:report.checks.length,initialReads:report.initialReads,report:path.join(output,'report.json')}));
 } catch(error) {
  fs.writeFileSync(path.join(output,'failure.json'),JSON.stringify({error:error.stack,checks:await win.webContents.executeJavaScript('window.lifecycleChecks||[]')},null,2));throw error;
 } finally {clearTimeout(deadline);if(!win.isDestroyed())win.destroy();app.quit();}
}).catch(error=>{console.error(error.stack);app.exit(1);});
