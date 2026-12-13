/* Production split panels and control grouping, using only the offline fixture.
 * node_modules/.bin/electron --no-sandbox scripts/verify-layout-controls.cjs
 * --collision-geometry uses the same URDF's real collision meshes for constrained renderers.
 */
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),os=require('node:os');
const {app,BrowserWindow}=require('electron');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const args=process.argv.slice(2),at=args.indexOf('--out'),output=at<0?fs.mkdtempSync(path.join(os.tmpdir(),'serialarm-layout-controls-')):path.resolve(args[at+1]);
const fixture=buildFixture(path.join(output,'fixture'),{model:true,commissioning:true});
if(args.includes('--collision-geometry')){const file=path.join(fixture.directory,'data.json'),data=JSON.parse(fs.readFileSync(file,'utf8'));for(const link of data.model.model.links)link.visuals=structuredClone(link.collisions||[]);fs.writeFileSync(file,JSON.stringify(data));}
const render=fs.readFileSync(path.join(__dirname,'render-studio-ui.cjs'),'utf8');
const scene=render.slice(render.indexOf('function setScene('),render.indexOf('function snapshot('));
app.setPath('userData',path.join(fixture.directory,'userdata'));
app.commandLine.appendSwitch('force-device-scale-factor','1');
if(args.includes('--software')){app.commandLine.appendSwitch('use-gl','angle');app.commandLine.appendSwitch('use-angle','swiftshader');app.commandLine.appendSwitch('enable-unsafe-swiftshader');}
const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms));
let auditWindow,auditReport;
app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1440,height:1100,frame:false,show:true,enableLargerThanScreen:true,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false}});
 auditWindow=win;
 const report=auditReport={checks:[],panes:[],states:[],source:'Production renderer with offline fixture; focused native window, pointer/keyboard events with delivery receipts'};
 const check=(ok,name,value)=>{if(!ok)report.failure={name,value};assert(ok,name+' '+JSON.stringify(value||''));report.checks.push(name)};
 const js=code=>win.webContents.executeJavaScript(code);
 const waitFor=async(predicate,label,timeout=4000)=>{const start=Date.now();while(!await predicate()){if(Date.now()-start>timeout)throw Error('Timed out waiting for '+label);await pause(20);}};
 const settle=async()=>{await pause(250);await js(`(async()=>{const start=performance.now();while(state.modelData&&(state.page==='model'||workspacePreviewVisible())&&(!modelView?.modelLoaded||modelView.paused)&&performance.now()-start<10000)await new Promise(r=>setTimeout(r,50));await new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(r)));})()`)};
 await win.loadFile(fixture.index);win.show();win.focus();win.webContents.focus();await js('document.fonts.ready');await js(`window.layoutInputLog=[];window.layoutInputSequence=0;for(const type of ['pointerdown','pointermove','pointerup','pointercancel','gotpointercapture','lostpointercapture','keydown','keyup'])document.addEventListener(type,e=>{window.layoutInputLog.push({sequence:++window.layoutInputSequence,type,at:Math.round(performance.now()),key:e.key,pointer:e.pointerId,buttons:e.buttons,x:e.clientX,y:e.clientY,target:e.target.dataset?.layoutSplit||e.target.id||e.target.className,hit:e.clientX==null?null:document.elementFromPoint(e.clientX,e.clientY)?.dataset?.layoutSplit,capture:e.target.hasPointerCapture?.(e.pointerId),focused:document.hasFocus()});if(window.layoutInputLog.length>600)window.layoutInputLog.shift();},true);window.addEventListener('blur',()=>window.layoutInputLog.push({type:'window-blur'}));void 0`);await js(`term?.dispose();term=null;fit=null;window.Terminal=undefined;window.layoutScene=${scene};void 0`);
 const set=async name=>{await js(`layoutScene(${JSON.stringify(name)},'light');void 0`);await settle();};
 const value=async name=>js(`(()=>{const n=document.querySelector('[data-layout-split="${name}"]'),r=n.getBoundingClientRect();return {value:+n.getAttribute('aria-valuenow'),min:+n.getAttribute('aria-valuemin'),max:+n.getAttribute('aria-valuemax'),x:Math.round(r.left+r.width/2),y:Math.round(r.top+Math.min(r.height/2,100)),width:r.width,height:r.height,hit:document.elementFromPoint(Math.round(r.left+r.width/2),Math.round(r.top+Math.min(r.height/2,100)))?.dataset?.layoutSplit,focus:document.hasFocus()};})()`);
 // Native events are acknowledged in the DOM before reading geometry. A fixed
 // 35ms delay races software rendering and can read the previous pointer value.
 let leftHeld=false;
 const receipt=async(sequence,type,detail)=>waitFor(()=>js(`window.layoutInputLog.some(event=>event.sequence>${sequence}&&event.type===${JSON.stringify(type)}&&${detail})`),type+' delivery');
 const mouse=async(type,point,more={})=>{
  const sequence=await js('window.layoutInputSequence');
  if(type==='mouseDown')leftHeld=true;
  const held=type==='mouseMove'&&leftHeld?{button:'left',modifiers:['leftButtonDown']}:{};
  win.webContents.sendInputEvent({type,...point,...held,...more});
  await receipt(sequence,{mouseMove:'pointermove',mouseDown:'pointerdown',mouseUp:'pointerup'}[type],`event.x===${point.x}&&event.y===${point.y}`);
  if(type==='mouseUp')leftHeld=false;
 };
 const key=async(keyCode,modifiers=[])=>{
  const code=keyCode.replace(/^Arrow/,''),domKey=['Left','Right','Up','Down'].includes(code)?'Arrow'+code:code;
  for(const type of ['keyDown','keyUp']){
   const sequence=await js('window.layoutInputSequence');win.webContents.sendInputEvent({type,keyCode:code,modifiers});
   await receipt(sequence,type.toLowerCase(),`event.key===${JSON.stringify(domKey)}`);
  }
 };
 await waitFor(()=>js('document.hasFocus()'),'native window focus');
 win.setContentSize(1920,1200);await set('parameters-hardware');
 const tall=await js(`(()=>{const content=document.querySelector('.studio-page-body'),body=content.getBoundingClientRect(),style=getComputedStyle(content);return {height:body.height,remaining:innerHeight-body.bottom,paddingTop:parseFloat(style.paddingTop),paddingBottom:parseFloat(style.paddingBottom)};})()`);
 check(tall.height>820&&Math.abs(tall.remaining)<2,'tall parameter scrollport reaches the bottom of the window',tall);
 await js(`document.querySelector('[data-layout-action="model-focus"]').click();void 0`);
 await waitFor(()=>js(`!document.querySelector('[data-layout-preview-moving]')`),'parameter reference expansion spring');
 // Opening the reference moves the heading into the task column
 const large=await js(`(()=>{const layout=document.querySelector('[data-layout-ready]'),preview=layout.querySelector('[data-workspace-preview]').getBoundingClientRect();return {expanded:layout.dataset.layoutExpanded==='true',taskHidden:!layout.querySelector('.studio-workspace-task').getClientRects().length,width:preview.width,layoutWidth:layout.clientWidth,height:preview.height,top:preview.top,bottom:preview.bottom,toolbarBottom:document.querySelector('#tabs').getBoundingClientRect().bottom,windowHeight:innerHeight};})()`);
 check(large.expanded&&large.taskHidden&&Math.abs(large.width-large.layoutWidth)<2&&Math.abs(large.top-large.toolbarBottom)<2&&Math.abs(large.bottom+tall.paddingBottom-large.windowHeight)<2,'expanded parameter model fills the usable scrollport',large);report.states.push({tall,large});
 win.setContentSize(1440,1100);
 const pane=async name=>{
  const axis=name==='referenceHeight'?'y':'x',sign=['inspector','referenceHeight'].includes(name)||(name==='reference'&&await js(`document.querySelector('[data-layout-ready]').dataset.layoutPosition==='right'`))?-1:1;
  await js(`document.querySelector('[data-layout-split="${name}"]').scrollIntoView({block:'nearest',inline:'nearest'})`);await settle();
  const before=await value(name),change=before.value+50<=before.max?50:-50,point={x:before.x,y:before.y},moved={...point,[axis]:point[axis]+change*sign};
  check(before.width>=8&&before.height>=8&&before.hit===name&&before.focus,name+' handle is reachable and receives native input',before);
  await mouse('mouseMove',point);await mouse('mouseDown',point,{button:'left',clickCount:1});await mouse('mouseMove',moved);const during=await value(name);
  check(during.value===before.value+change,name+' tracks pointer pixel for pixel',{before,during,change});
  await key('Escape');const cancelled=await value(name);await mouse('mouseUp',moved,{button:'left',clickCount:1});check(cancelled.value===before.value&&Math.abs(cancelled[axis]-before[axis])<2,name+' Escape restores prior width and handle position immediately',cancelled);
  await mouse('mouseMove',point);await mouse('mouseDown',point,{button:'left',clickCount:1});await mouse('mouseMove',moved);await mouse('mouseUp',moved,{button:'left',clickCount:1});
  const committed=await value(name);check(committed.value===before.value+change,name+' release retains width',committed);
  const persisted=await js(`JSON.parse(localStorage.getItem('serialarm-studio-layout-v1')).widths['${name}']`);check(persisted===committed.value,name+' released width persists',persisted);
  await key('Home');const home=await value(name);check(home.value===Math.max(home.min,Math.min(home.max,{nav:208,tree:224,inspector:350,reference:420,referenceHeight:334}[name])),name+' Home resets the panel size',home);const direction=home.value+8<=home.max?1:-1;
  await key(axis==='y'?(direction*sign>0?'ArrowDown':'ArrowUp'):(direction*sign>0?'ArrowRight':'ArrowLeft'));const small=await value(name);check(small.value===home.value+direction*8,name+' arrow adjusts eight pixels',{home,small});
  await key(axis==='y'?(direction*sign>0?'ArrowDown':'ArrowUp'):(direction*sign>0?'ArrowRight':'ArrowLeft'),['shift']);const fast=await value(name);check(fast.value===Math.max(fast.min,Math.min(fast.max,small.value+direction*24)),name+' Shift arrow adjusts twenty-four pixels',{small,fast});await key('Home');
  report.panes.push({name,before,during,cancelled,committed,home,small,fast});
 };
 await set('model');
 await js(`if(document.querySelector('[data-layout-model]')?.dataset.layoutTree==='false')document.querySelector('[data-layout-action="tree"]').click();void 0`);
 await settle();
 await js('window.layoutInitialView=modelView;window.layoutInitialCanvas=modelView.canvas;void 0');
 for(const name of ['nav','tree','inspector'])await pane(name);
 check(await js('modelView===layoutInitialView&&modelView.canvas===layoutInitialCanvas'),'model pane resizing preserves renderer and canvas');
 // Model selection spans the row; the frame toggle keeps its own action.
 await js(`const firstLink=document.querySelector('.model-tree .tree-row-link');if(!firstLink.matches('.active'))firstLink.querySelector('.tree-item').click();void 0`);await pause(350);
 async function verifyRowTravel(rows,trigger,index){
  const travel=await js(`(async()=>{
   const target=document.querySelectorAll('${rows}')[${index}];
   const group=target.closest('.stage-parts,.table-scroll'),plate=()=>group.querySelector(':scope > .studio-segment-indicator');
   const marker=plate(),top=node=>node.getBoundingClientRect().top-group.getBoundingClientRect().top;
   const start=top(marker),end=top(target),samples=[];
   document.querySelector('${trigger}').click();
   const deadline=performance.now()+2400;
   do{await new Promise(requestAnimationFrame);samples.push(top(marker));}
   while(Math.abs(samples.at(-1)-end)>.5&&performance.now()<deadline);
   return {start,end,samples,same:marker===plate(),active:target.matches('.active,.is-selected')};
  })()`);
  const {start,end,samples,same,active}=travel;
  check(same&&active&&samples.some(y=>y>start+.5&&y<end-.5)&&Math.abs(samples.at(-1)-end)<=.5,rows+' selection slides to the new row',travel);
 }
 await verifyRowTravel('.model-tree .tree-row-link','.model-tree .tree-row-link + .tree-row-link .tree-item',1);
 const modelToggle=await js(`(()=>{const b=document.querySelectorAll('.model-tree .tree-row-link')[1].querySelector('.tree-frame'),before=b.getAttribute('aria-pressed'),selection=state.modelSelection;b.click();return {before,after:b.getAttribute('aria-pressed'),selection,afterSelection:state.modelSelection};})()`);
 check(modelToggle.before!==modelToggle.after&&modelToggle.selection===modelToggle.afterSelection,'frame action remains independent of row selection',modelToggle);
 // Layer chips use the whole label as the hit target, with distinct interaction states.
 const chip='.model-toolbar label:has(>input[type=checkbox])';
 const style=()=>js(`(()=>{const n=document.querySelector(${JSON.stringify(chip)}),s=getComputedStyle(n),r=n.getBoundingClientRect();return {background:s.backgroundColor,border:s.borderColor,x:Math.round(r.left+r.width/2),y:Math.round(r.top+r.height/2),checked:n.querySelector('input').checked,hover:n.matches(':hover'),active:n.matches(':active'),hit:n.contains(document.elementFromPoint(Math.round(r.left+r.width/2),Math.round(r.top+r.height/2)))};})()`);
 await mouse('mouseMove',{x:0,y:0});await pause(180);const normal=await style();await mouse('mouseMove',{x:normal.x,y:normal.y});await waitFor(async()=>{const s=await style();return s.hover&&s.hit&&s.background!==normal.background},'layer chip hover presentation');const hover=await style();await mouse('mouseDown',{x:normal.x,y:normal.y},{button:'left',clickCount:1});await waitFor(async()=>{const s=await style();return s.active&&s.background!==hover.background},'layer chip pressed presentation');const pressed=await style();
 check(!normal.hover&&hover.hover&&pressed.active&&normal.background!==hover.background&&hover.background!==pressed.background,'model layer chip shows default, hover and pressed surfaces',{normal,hover,pressed});await mouse('mouseUp',{x:0,y:0},{button:'left',clickCount:1});report.states.push({normal,hover,pressed});
 await set('calibration-gravity-verify');
 const projection=await js(`(()=>{
  state.readiness.commissioning={selected_path:'MIT',groups:[{id:'path',steps:[{id:'gravity_verification',label:'重力补偿验证'}]}]};
  state.commissioningContext={profile:JSON.stringify(profileWorkspaceIdentity()),task:'gravity_verification',path:'MIT'};
  render();
  const banner=document.querySelector('.studio-workspace-task > .commission-context').getBoundingClientRect();
  const strip=document.querySelector('.studio-page-context').getBoundingClientRect();
  const view=modelView,marker=view.container.querySelector('.ref-marker'),fingerprint=state.info.fingerprint;
  const errors=[];
  try {
   state.info.fingerprint='updated-while-docked';
   for(const direction of ['front','right','isometric']){
    view.setCameraView(direction,null,{immediate:true});
    view.renderOnce();
    const position=view.poseFrames.get(state.modelData.native.config.tool_frame).position;
    const [x,y]=view.projectReference(position);
    const box=marker.getBoundingClientRect(),canvas=view.canvas.getBoundingClientRect();
    errors.push(Math.hypot(box.left+box.width/2-canvas.left-canvas.width*x/100,box.top+box.height/2-canvas.top-canvas.height*y/100));
   }
  } finally {state.info.fingerprint=fingerprint;}
  return {gap:banner.top-strip.bottom,errors};
 })()`);
 check(projection.gap>=8,'commissioning task starts below the session controls',projection);
 check(projection.errors.every(error=>error<1),'TCP remains on the rendered tool frame after an inspection refresh',projection);
 await set('workbench');await js('window.layoutInitialView=modelView;window.layoutInitialCanvas=modelView.canvas;document.querySelector("#workbench-speed").value="31";document.querySelector("#workbench-speed").dispatchEvent(new Event("input",{bubbles:true}));void 0');
 const targetPoint=await js(`(()=>{const r=document.querySelectorAll('[data-target-row]')[1].querySelector('td').getBoundingClientRect();return {x:Math.round(r.left+r.width/2),y:Math.round(r.top+r.height/2)};})()`);
 await mouse('mouseMove',targetPoint);await mouse('mouseDown',targetPoint,{button:'left',clickCount:1});await mouse('mouseUp',targetPoint,{button:'left',clickCount:1});
 check(await js('state.workbenchFineJoint===1'),'clicking a joint row outside its input selects that joint');
 check(await js(`document.querySelector('[data-ref-axis="1"]')?.getAttribute('aria-pressed')==='true'`),'reference highlights the joint selected in the task');
 await verifyRowTravel('[data-target-row]','[data-ref-axis="3"]',3);
 check(await js('state.workbenchFineJoint===3'),'reference selection updates fine adjustment without a target change');
 const inputSelection=await js(`(()=>{const before=state.workbenchFineJoint;document.querySelector('[data-target-row="2"] input').dispatchEvent(new MouseEvent('click',{bubbles:true}));return {before,after:state.workbenchFineJoint};})()`);
 check(inputSelection.before===inputSelection.after,'interacting with a target field does not select another row',inputSelection);
 check(await js(`!document.querySelector('.control-fine-control #workbench-speed')&&!!document.querySelector('.control-execution-panel #workbench-speed')`),'global speed belongs to the execution panel, outside single-joint fine control');
 check(await js(`document.querySelector('.control-execution-panel').innerText.includes('全部关节')`),'speed scope explicitly covers all joints');
 await pane('reference');
 // Sample real animation frames, including an interruption. An empty hidden box
 // is a valid start, and the WebGL backing store must not shrink on the way out.
 const previewMotion=async dock=>{
  const result=await js(`(async()=>{
   const p=document.querySelector('[data-workspace-preview]'), toggle=document.querySelector('[data-layout-action="preview-toggle"]');
   const data={},axis=${JSON.stringify(dock)}==='side'?'left':'top';
   const read=()=>{
    const r=p.getBoundingClientRect(), canvas=p.querySelector('canvas');
    const width=s=>document.querySelector(s).getBoundingClientRect().width;
    return {task:width('.studio-workspace-task'),head:width('.page-head'),strip:width('.studio-page-context'),position:r[axis],left:r.left,top:r.top,opacity:Number(getComputedStyle(p).opacity),open:p.open,inert:p.inert,
     size:[r.width,r.height],canvas:canvas&&[canvas.width,canvas.height],
     moving:p.hasAttribute('data-layout-preview-moving'),expanded:toggle.getAttribute('aria-expanded')};
   };
   const frame=()=>new Promise(resolve=>requestAnimationFrame(resolve));
   for (const action of ['close','open','reverse']){
    const samples=data[action]=[read()];
    toggle.click();samples.push(read());
    for(let i=0;i<160&&p.hasAttribute('data-layout-preview-moving');i++){
     await frame();const value=read();samples.push(value);
     if(action==='reverse'&&!value.open&&value.moving&&value.opacity<.85){
      toggle.click();data.turn=[value,read()];
      // A second interruption must not reapply the old transform when closing
      toggle.click();data.turnBack=read();
      toggle.click();
     }
    }
    await frame();
   }
   const reduced=document.documentElement.dataset.reduceMotion;
   document.documentElement.dataset.reduceMotion='true';
   toggle.click();data.reducedClose=read();
   toggle.click();data.reducedOpen=read();
   if(reduced===undefined)delete document.documentElement.dataset.reduceMotion;
   else document.documentElement.dataset.reduceMotion=reduced;
   return data;
  })()`);
  for(const action of ['close','reverse']){
   const [before,first]=result[action];
   check(first.moving&&Math.abs(first.left-before.left)<1&&Math.abs(first.top-before.top)<1&&
     Math.abs(first.opacity-before.opacity)<.01,dock+' '+action+' starts at the visible dock before any spring travel',{before,first});
  }
  for(const action of ['close','open']){
   const samples=result[action], frames=samples.filter(v=>v.moving),shown=action==='open';
   const first=frames[0], last=frames.at(-1), resting=samples.at(-1);
   check(frames.length>2&&frames.some(v=>v.opacity>.05&&v.opacity<.95)&&
     (shown?first.position-last.position:last.position-first.position)>8&&
     frames.every(v=>v.open===shown&&v.inert!==shown&&v.expanded===String(shown))&&
     !resting.moving&&resting.open===shown,dock+' '+action+' has visible intermediate frames and immediate control state',samples);
   if(dock==='side'){
    const middle=frames.filter(v=>Math.min(samples[0].task,resting.task)+2<v.task&&v.task<Math.max(samples[0].task,resting.task)-2);
    check(new Set(middle.map(v=>Math.round(v.task))).size>=3&&frames.every(v=>Math.abs(v.task-v.head)<2&&Math.abs(v.task-v.strip)<2),
     'side '+action+' resizes the actual task, heading and device controls together',samples);
   }
   const stores=new Set(frames.filter(v=>v.canvas).map(v=>v.canvas.join()));
   check(frames.every(v=>Math.abs(v.size[0]-first.size[0])<1&&Math.abs(v.size[1]-first.size[1])<1)&&stores.size===1,
      dock+' '+action+' keeps the model and WebGL viewport at their natural sizes',samples);
  }
  const [before,after]=result.turn||[];
  check(before&&Math.abs(before.opacity-after.opacity)<.01&&Math.abs(before.position-after.position)<1&&
      result.reverse.at(-1).open&&!result.reverse.at(-1).moving,dock+' reversal continues from its visible frame',result.turn);
  check(!result.turnBack.open&&Math.abs(result.turnBack.position-after.position)<1&&Math.abs(result.turnBack.opacity-after.opacity)<.01,
      dock+' interrupted opening starts to close without a second jump',{after,turnBack:result.turnBack});
  check(!result.reducedClose.open&&!result.reducedClose.moving&&result.reducedOpen.open&&!result.reducedOpen.moving,
      dock+' reduced motion goes straight to each endpoint');
  await settle();
  report.states.push({dock,previewMotion:result});
 };
 await previewMotion('side');

 await js('document.querySelector("#control-settings").open=true;void 0');await settle();
 const executionPathMarker=()=>js(`(()=>{
  const selected=document.querySelector('[data-reference-behavior="MIT"][aria-pressed="true"]');
  const marker=selected.parentElement.querySelector('.studio-segment-indicator');
  const box=selected.getBoundingClientRect(),highlight=marker.getBoundingClientRect();
  return {left:box.left,width:box.width,markerLeft:highlight.left,markerWidth:highlight.width};
 })()`);
 const fitsExecutionPath=({left,width,markerLeft,markerWidth})=>Math.abs(left-markerLeft)<1&&Math.abs(width-markerWidth)<1;
 const sidePathMarker=await executionPathMarker();
 check(fitsExecutionPath(sidePathMarker),'execution path marker fits the selected MIT button in the side dock',sidePathMarker);
 const switchDock=async()=>{
  const samples=await js(`(async()=>{
   const width=s=>document.querySelector(s).getBoundingClientRect().width;
   const read=()=>[width('.studio-workspace-task'),width('.page-head'),width('.studio-page-context')];
   const values=[read()];
   document.querySelector('[data-layout-action="dock"]').click();
   while(document.querySelector('[data-layout-preview-moving]')&&values.length<160){
    values.push(read());await new Promise(requestAnimationFrame);
   }
   return values.concat([read()]);
  })()`);
  check(Math.abs(samples[0][0]-samples.at(-1)[0])>250&&Math.abs(samples[0][0]-samples[1][0])<2&&
   new Set(samples.map(([task])=>Math.round(task))).size>4&&samples.every(([task,head,strip])=>Math.abs(task-head)<2&&Math.abs(task-strip)<2),
   'dock change moves the task and both control rows together through intermediate widths',samples);
 };
 await switchDock();
 const bottomPathMarker=await executionPathMarker();
 check(bottomPathMarker.width>sidePathMarker.width+40&&fitsExecutionPath(bottomPathMarker),'execution path marker follows the wider MIT button after docking below',bottomPathMarker);
 report.states.push({sidePathMarker,bottomPathMarker});
 await previewMotion('bottom');
 await pane('referenceHeight');
 // Exercise the actual smallest permitted bottom dock, not only the remembered
 // Home height; the full canvas must fit inside the clipped preview body.
 const minimumBefore=await value('referenceHeight'),minimumPoint={x:minimumBefore.x,y:minimumBefore.y};
 await mouse('mouseMove',minimumPoint);await mouse('mouseDown',minimumPoint,{button:'left',clickCount:1});
 const minimumMoved={x:minimumPoint.x,y:minimumPoint.y+minimumBefore.value-minimumBefore.min};
 await mouse('mouseMove',minimumMoved);await mouse('mouseUp',minimumMoved,{button:'left',clickCount:1});
 const minimumDock=await js(`(()=>{const rect=node=>{const r=node.getBoundingClientRect();return {top:r.top,bottom:r.bottom,height:r.height};};return {preview:rect(document.querySelector('[data-workspace-preview]')),body:rect(document.querySelector('.workspace-preview-body')),viewport:rect(modelView.container),canvas:rect(modelView.canvas)};})()`);
 report.states.push({minimumDock});
 check(minimumDock.viewport.bottom<=minimumDock.body.bottom+1&&minimumDock.canvas.bottom<=minimumDock.body.bottom+1&&minimumDock.viewport.top>=minimumDock.body.top-1,'minimum bottom dock contains the complete model canvas',minimumDock);
 await key('Home');
 for(const action of ['model-focus','model-focus']){
  await js(`document.querySelector('[data-layout-action="${action}"]').click();void 0`);await settle();
  await waitFor(()=>js('!document.querySelector("[data-layout-task-moving],[data-layout-preview-moving]")'),'panel animation settles');
 }
 await switchDock();
 check(await js('modelView===layoutInitialView&&modelView.canvas===layoutInitialCanvas'),'docking and expanding preserve renderer and canvas');
 check(await js('document.querySelector("#workbench-speed").value==="31"&&state.speedScale===.31'),'panel operations retain the edited global speed');
 await js('document.querySelector("#workbench-speed").scrollIntoView({block:"center",behavior:"instant"});void 0');await settle();
 check(await js('(()=>{const a=document.querySelector(".control-fine-control").getBoundingClientRect(),b=document.querySelector(".control-execution-panel").getBoundingClientRect(),v=document.querySelector("#workbench-speed").getBoundingClientRect();return a.bottom<=b.top&&v.top>=0&&v.bottom<=innerHeight;})()'),'fine adjustment and global execution occupy separate, reachable blocks');
 fs.writeFileSync(path.join(output,'global-execution-controls.png'),(await win.webContents.capturePage()).toPNG());
 await js('document.querySelector("#control-settings").open=true;void 0');
 for(const [width,height] of [[1440,900],[1100,800],[1000,720],[900,720]]){
  win.setContentSize(width,height);await settle();await js(`document.querySelector('.studio-page-body').scrollTop=0;void 0`);await settle();
  const task=await js(`(()=>{const scroller=document.querySelector('.studio-page-body'),s=scroller.getBoundingClientRect(),p=document.querySelector('.workbench-task').getBoundingClientRect();return {height:p.height,visible:Math.min(p.bottom,s.bottom)-Math.max(p.top,s.top),startsInView:p.top>=s.top-1,canScroll:scroller.scrollHeight>scroller.clientHeight};})()`);
  await js(`document.querySelector('[data-workspace-preview]').scrollIntoView({block:'nearest',behavior:'instant'});void 0`);await settle();
  const measured=await js(`(()=>{const v=modelView.container.getBoundingClientRect(),p=document.querySelector('.workbench-task').getBoundingClientRect(),s=document.querySelector('.studio-page-body').getBoundingClientRect(),root=document.querySelector('[data-layout-ready]'),m=document.querySelector('[data-workspace-preview]').getBoundingClientRect();return {width:innerWidth,dock:root.dataset.layoutDock,modelWidth:v.width,canvasHeight:v.height,modelHeight:m.height,canvasContained:v.top>=document.querySelector('.workspace-preview-body').getBoundingClientRect().top-1&&v.bottom<=document.querySelector('.workspace-preview-body').getBoundingClientRect().bottom+1,modelVisible:m.top>=s.top-1&&m.bottom<=s.bottom+1,separate:root.dataset.layoutDock==='bottom'?p.bottom<=m.top:m.right<=p.left||p.right<=m.left,overflow:document.documentElement.scrollWidth>innerWidth};})()`);
  check(task.height>=200&&task.visible>=180&&task.startsInView&&(task.visible>=task.height-1||task.canScroll),'task starts in the viewport and remains reachable at '+width,task);
  check(measured.modelWidth>=200&&measured.modelHeight>=170&&measured.canvasHeight>=180&&measured.canvasContained&&measured.modelVisible&&measured.separate&&!measured.overflow,'model reaches the viewport with its canvas contained at '+width,measured);
  const axes=await js(`(()=>{
   const group=document.querySelector('#refLower .ref-axes'),bounds=group.getBoundingClientRect();
   const buttons=[...group.querySelectorAll('[data-ref-axis]')];
   return {count:buttons.length,expected:state.modelData.native.config.joint_names.length,
    fit:group.clientWidth>0&&group.scrollWidth<=group.clientWidth+1&&buttons.every(button=>{
     const rect=button.getBoundingClientRect();
     return rect.width>0&&rect.left>=bounds.left-1&&rect.right<=bounds.right+1;
    })};
  })()`);
  check(axes.count===axes.expected&&axes.fit,'all model reference joints fit without horizontal scrolling at '+width,axes);
  if (width===1440) {
   const follow=await js(`(()=>{
    const scroll=document.querySelector('.studio-page-body'),panel=document.querySelector('[data-workspace-preview]'),task=document.querySelector('.workbench-task');
    const bounds=scroll.getBoundingClientRect();scroll.scrollTop=0;
    const start=panel.getBoundingClientRect(),taskTop=task.getBoundingClientRect().top;
    scroll.scrollTop=Math.min(240,scroll.scrollHeight-scroll.clientHeight);
    const current=panel.getBoundingClientRect();
    return {dock:panel.parentElement.dataset.layoutDock,scroll:scroll.scrollTop,taskTravel:taskTop-task.getBoundingClientRect().top,start:start.top,current:current.top,within:current.top>=bounds.top&&current.bottom<=bounds.bottom,rendererPreserved:modelView===layoutInitialView&&modelView.canvas===layoutInitialCanvas};
   })()`);
   check(follow.dock==='side'&&follow.scroll>60&&follow.taskTravel>60&&Math.abs(follow.current-follow.start)<2&&follow.within&&follow.rendererPreserved,'side-docked model stays visible while the task scrolls',follow);
   report.states.push({follow});
  }
  fs.writeFileSync(path.join(output,'workbench-'+width+'.png'),(await win.webContents.capturePage()).toPNG());report.states.push(measured);
 }
 report.inputEvents=await js('window.layoutInputLog');
 report.calls=await js('window.serialArm.fixtureCalls()');check(!report.calls.includes('workbench_start'),'fixture sends no device connection request');
 fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(report,null,2));console.log('LAYOUT_CONTROLS_PASS '+JSON.stringify({checks:report.checks.length,report:path.join(output,'report.json')}));win.destroy();app.quit();
}).catch(async error=>{console.error(error.stack);if(auditWindow&&!auditWindow.isDestroyed()){auditReport.inputEvents=await auditWindow.webContents.executeJavaScript('window.layoutInputLog');fs.writeFileSync(path.join(output,'failure.json'),JSON.stringify(auditReport,null,2));fs.writeFileSync(path.join(output,'failure.png'),(await auditWindow.webContents.capturePage()).toPNG());console.error('Failure evidence: '+path.join(output,'failure.json'));}app.exit(1)});
