/* Production disclosure motion and scroll continuity; the fixture rejects device APIs.
 * DISPLAY=:1 node_modules/.bin/electron --no-sandbox scripts/verify-disclosure-scroll.cjs */
const assert=require('node:assert/strict');
const fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {app,BrowserWindow}=require('electron');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const directory=fs.mkdtempSync(path.join(os.tmpdir(),'serialarm-disclosure-scroll-'));
const output=process.argv.includes('--out')?path.resolve(process.argv[process.argv.indexOf('--out')+1]):directory;
const fixture=buildFixture(path.join(directory,'fixture'),{model:true});
const renderSource=fs.readFileSync(path.join(__dirname,'render-studio-ui.cjs'),'utf8');
const scene=renderSource.slice(renderSource.indexOf('function setScene('),renderSource.indexOf('function snapshot('));
app.setPath('userData',path.join(directory,'electron-userdata'));
app.commandLine.appendSwitch('force-device-scale-factor','1');
function disclosureChecks(){
 const pause=ms=>new Promise(resolve=>setTimeout(resolve,ms)),frame=()=>new Promise(requestAnimationFrame);
 const result={cases:[],checks:[]};
 const check=(ok,name,evidence)=>{if(!ok)throw Error(name+' '+JSON.stringify(evidence||''));result.checks.push(name);};
 const animating=node=>node.hasAttribute('data-studio-disclosure-animating');
 const settle=async node=>{
  const deadline=performance.now()+2000;
  let frames=0;
  do{await frame();frames++;}while(animating(node)&&performance.now()<deadline);
  check(!animating(node),'disclosure settles to natural layout',{id:node.id,classes:node.className,open:node.open,frames,height:node.offsetHeight,content:getComputedStyle(node,'::details-content').blockSize,style:node.style.cssText});
 };
 return (async()=>{
  // Exercise an in-flight conditional redraw without changing any profile data
  const host=document.createElement('div');
  host.style.cssText='position:fixed;left:10px;top:10px;width:320px';
  host.innerHTML='<details id="test-redraw"><summary style="height:120px">Outer</summary><details><summary>Inner</summary><div style="height:68px"></div></details><div inert style="height:64px"></div></details>';
  document.body.append(host);await frame();
  const parent=host.firstElementChild,inner=parent.querySelector('details');
  parent.firstElementChild.click();await frame();inner.firstElementChild.click();
  inner.lastElementChild.style.height='168px';await frame();
  check(animating(parent)&&animating(inner),'nested disclosures run independent springs');
  await settle(parent);await settle(inner);
  check(parent.offsetHeight>=120+168+64,'parent follows the growing nested content');
  parent.firstElementChild.click();await frame();
  parent.firstElementChild.style.height='26px';
  const replacement=document.createElement('button');
  parent.append(replacement);await frame();
  check(replacement.inert&&inner.inert,'re-rendered controls stay inert before collapse completes');
  let lastHeight=parent.offsetHeight;
  const until=performance.now()+2000;
  while(animating(parent)&&performance.now()<until){lastHeight=parent.offsetHeight;await frame();}
  check(!animating(parent)&&parent.offsetHeight<120&&Math.abs(lastHeight-parent.offsetHeight)<=1,'shorter collapsed header retargets without a final jump',{height:parent.offsetHeight,lastHeight});
  check(!inner.inert&&!replacement.inert&&replacement.previousElementSibling.inert,'collapse restores original inert states');
  parent.firstElementChild.click();await frame();await frame();
  const mid=parent.offsetHeight;
  host.innerHTML='<details id="test-redraw" open><summary style="height:26px">Outer</summary><div style="height:225px"></div></details>';
  const redraw=host.firstElementChild;
  await Promise.resolve();await Promise.resolve();
  check(animating(redraw)&&Math.abs(redraw.offsetHeight-mid)<2&&!animating(parent),'keyed conditional redraw continues at the presented height',{mid,height:redraw.offsetHeight});
  await settle(redraw);
  check(redraw.offsetHeight>=251&&!redraw.style.getPropertyValue('--studio-disclosure-height'),'replacement settles at its own natural height',{height:redraw.offsetHeight});
  redraw.firstElementChild.click();await frame();
  host.remove();await frame();await frame();
  check(!redraw.lastElementChild.inert&&!animating(redraw),'removed closing disclosure leaves no stale clipping or inert state');
  window.disclosureScrollScene('model','light');await pause(350);
  // Exercise production group forms and the pose shelf without starting WebGL
  const fixture=document.createElement('div');
  fixture.style.cssText='position:fixed;left:0;top:0;width:470px';
  const stations=window.serialArmStations;
  stations.create('Panel '+innerWidth);
  fixture.innerHTML=stations.libraryHtml(state.library,{icon:wbIcon})+
   '<div data-workspace-preview><div class="workspace-preview-body"><div class="studio-workspace-preview"><div id="fixture-model"></div></div></div></div>';
  document.body.append(fixture);
  stations.bindLibrary(fixture,{library:state.library,icon:wbIcon,bindMenu(){}});
  const model={container:fixture.querySelector('#fixture-model'),canvas:document.createElement('canvas'),
   layers:{},select(){},renderer:{setClearAlpha(){}},grid:{scale:{setScalar(){}}}};
  window.serialArmReference.attach(model,model.container);
  for(const selector of ['[data-station-new]','[data-station-add-toggle]','[data-station-register-toggle]','[data-ref="poses"]']){
   const button=fixture.querySelector(selector),panel=fixture.querySelector('#'+CSS.escape(button.getAttribute('aria-controls')));
   check(button.clientWidth&&panel.hidden,selector+' starts collapsed');
   button.click();
   const box=panel.parentElement,height=()=>box.getBoundingClientRect().height;
   const nextHeight=async from=>{
    const deadline=performance.now()+500;
    do {await frame();} while(height()===from&&box.style.blockSize&&performance.now()<deadline);
   };
   await nextHeight(0);
   const mid=height();
   check(mid>0&&mid<panel.offsetHeight&&button.ariaExpanded==='true',selector+' springs open',{mid,full:panel.offsetHeight,width:innerWidth,style:box.style.cssText,expanded:button.ariaExpanded});
   button.click();
   check(panel.inert&&!panel.hidden&&button.ariaExpanded==='false'&&Math.abs(height()-mid)<1,selector+' reverses without a jump');
   await frame();button.click();
   const rest=async()=>{
    const deadline=performance.now()+1500;
    while(box.style.blockSize&&performance.now()<deadline)await frame();
    check(!box.style.blockSize&&!panel.inert,selector+' settles');
   };
   await rest();const full=height();
   button.click();await nextHeight(full);
   check(panel.inert&&height()>0&&height()<full,selector+' springs closed',{current:height(),full,inert:panel.inert});
   await rest();
   check(panel.hidden&&!height(),selector+' collapsed');
   document.documentElement.dataset.reduceMotion='true';
   button.click();check(!panel.hidden&&!box.style.blockSize,selector+' immediate open');
   button.click();check(panel.hidden&&!height(),selector+' immediate close');
   if(selector==='[data-station-add-toggle]')button.click();
   delete document.documentElement.dataset.reduceMotion;
  }
  model.referenceDisplay.detach();fixture.remove();
  const views=document.querySelector('.model-tools .stage-views'),layers=document.querySelector('.model-tools .stage-layers');
  check(views&&layers,'production model contains both floating menus');
  const startMenu=async menu=>{
   menu.firstElementChild.click();
   const deadline=performance.now()+1000;
   do{await frame();}while(animating(menu)&&Number(getComputedStyle(menu.lastElementChild).opacity)===0&&performance.now()<deadline);
  };
  for(const menu of [views,layers]){
   const summary=menu.firstElementChild,panel=summary.nextElementSibling;
   await startMenu(menu);
   const alpha=Number(getComputedStyle(panel).opacity);
   check(animating(menu)&&menu.open&&alpha>0&&alpha<1&&getComputedStyle(menu).overflow!=='clip','floating menu springs in without clipping',{alpha,menu:menu.className,open:menu.open,connected:menu.isConnected,animating:animating(menu),style:menu.style.cssText,transition:getComputedStyle(panel).transition,overflow:getComputedStyle(menu).overflow});
   summary.click();
   check(!menu.open&&panel.inert&&Math.abs(Number(getComputedStyle(panel).opacity)-alpha)<.01,'floating reversal preserves opacity and disables interactions',{alpha,now:getComputedStyle(panel).opacity,style:menu.style.cssText,inert:panel.inert,open:menu.open});
   summary.click();await settle(menu);
   check(menu.open&&!panel.inert,'reopening restores the panel');
   const toolbar=menu===layers&&panel.querySelector('.model-toolbar');
   if(menu===layers)check(toolbar,'model toolbar is mounted in the open layer menu');
   summary.focus();summary.dispatchEvent(new KeyboardEvent('keydown',{key:'Escape',bubbles:true,cancelable:true}));await frame();
   check(!menu.open&&animating(menu)&&panel.inert&&document.activeElement===summary,'Escape springs out with focus on its summary');
   if(toolbar)check(panel.contains(toolbar),'layer menu keeps its toolbar mounted until the exit is complete');
   await settle(menu);
   if(toolbar)check(toolbar.closest('.stage-inspector-slot'),'closed layer menu returns the mounted toolbar to the inspector');
   check(!panel.inert&&getComputedStyle(menu,'::details-content').contentVisibility==='hidden','closing restores native menu visibility and inert state');
  }
  await startMenu(views);
  document.body.dispatchEvent(new PointerEvent('pointerdown',{bubbles:true}));await frame();
  check(!views.open&&animating(views),'outside dismissal uses the same closing spring');
  await settle(views);await startMenu(views);
  window.dispatchEvent(new Event('blur'));await frame();
  check(!views.open&&animating(views),'window blur dismisses the open model menu');
  document.documentElement.dataset.reduceMotion='true';await frame();
  check(!animating(views)&&!views.lastElementChild.inert,'reduced motion removes a floating exit in progress');
  views.firstElementChild.click();
  check(views.open&&!animating(views)&&Number(getComputedStyle(views.lastElementChild).opacity)===1,'reduced motion opens a floating menu synchronously');
  views.firstElementChild.click();delete document.documentElement.dataset.reduceMotion;
  {
   if(document.querySelector(".model-workspace").dataset.layoutInspector!=="true"){
    document.querySelector(".model-workspace [data-layout-action=inspector]").click();await pause(650);
   }
   const pose=document.querySelector('.model-inspector > #model-pose-preview'),inspector=pose.parentElement;
   const switcher=pose.firstElementChild,structure=inspector.querySelector('.stage-structure'),joints=pose.querySelector('.model-pose-body');
   const y=node=>node.getBoundingClientRect().top-inspector.getBoundingClientRect().top,start=y(switcher),travel=structure.getBoundingClientRect().height;
   const moving=async from=>{
    await frame();
    for(let n=0;n<15&&Math.abs(y(switcher)-from)<1;n++)await frame();
    check(animating(pose)&&!pose.hasAttribute('data-studio-content-enter')&&Math.abs(y(switcher)-from)>1&&
     Math.abs(y(switcher)-start-y(structure))<1&&y(switcher)>start-travel&&y(switcher)<start,
     'both inspector pages move vertically together without fading',{from,start,travel,pos:y(switcher),other:y(structure)});
   };
   switcher.click();await moving(start);
   check(pose.open&&structure.inert,'the structure stops accepting input while the joint page opens');
   const poseMid=y(switcher);switcher.click();
   check(!pose.open&&Math.abs(y(switcher)-poseMid)<1&&joints.inert,'reversal keeps the current position and locks the exiting page');
   await settle(pose);
   check(!structure.inert&&Math.abs(y(switcher)-start)<1,'the model structure returns to its original position');
   pose.open=true;await moving(start);await settle(pose);
   const atTop=y(switcher);
   joints.scrollTop=joints.scrollHeight;await frame();
   check(joints.clientHeight>0&&Math.abs(atTop-start+travel)<1&&Math.abs(y(switcher)-atTop)<1&&pose.open&&
    joints.scrollTop+joints.clientHeight>=joints.scrollHeight-1,'only the joint list scrolls and the return button stays visible',
    {atTop,start,travel,scroll:joints.scrollTop,client:joints.clientHeight,total:joints.scrollHeight});
   switcher.click();await moving(atTop);await settle(pose);
   check(!pose.open&&Math.abs(y(switcher)-start)<1,'the return button slides back down to the structure page');
   switcher.click();await moving(start);
   document.documentElement.dataset.reduceMotion='true';await frame();
   check(!animating(pose)&&Math.abs(y(switcher)-atTop)<1&&!joints.inert,'reduced motion settles the inspector immediately');
   switcher.click();await frame();delete document.documentElement.dataset.reduceMotion;
  }
  for(const scene of ['parameters-motion','parameters-csp']){
   window.disclosureScrollScene(scene,'light');await document.fonts.ready;await pause(350);
   const detail=document.querySelector('.setup-main details.calibration-locks');
   check(!!detail,'production parameter group includes its boundary disclosure '+scene);
   const summary=detail.firstElementChild,scroller=document.querySelector('.studio-page-body');
   if(!detail.open){summary.click();await settle(detail);}
   scroller.scrollTop=scroller.scrollHeight;await frame();
   const input=[...detail.querySelectorAll('input[data-profile-field]')].find(node=>node.type!=='checkbox');
   if(input)input.focus({preventScroll:true});
   const original=input?.value,before={top:scroller.scrollTop,max:scroller.scrollHeight-scroller.clientHeight,height:detail.getBoundingClientRect().height};
   check(before.top>100,'actual long parameter page reaches a scrolled bottom '+scene,before);
   summary.click();
   const immediate={top:scroller.scrollTop,max:scroller.scrollHeight-scroller.clientHeight,height:detail.getBoundingClientRect().height};
   check(!detail.open,'native open state changes synchronously '+scene);
   check(Math.abs(immediate.top-before.top)<=1,'target measurement preserves scroll before the first animation frame '+scene,{before,immediate});
   check(!input||document.activeElement===summary,'closing returns editor focus without scrolling '+scene);
   const samples=[immediate],deadline=performance.now()+2000;
   do{await frame();samples.push({top:scroller.scrollTop,max:scroller.scrollHeight-scroller.clientHeight,height:detail.getBoundingClientRect().height});}while(detail.hasAttribute('data-studio-disclosure-animating')&&performance.now()<deadline);
   check(!detail.hasAttribute('data-studio-disclosure-animating'),'closing clears temporary presentation '+scene);
   check(samples.every((sample,index)=>!index||Math.abs(sample.top-Math.min(samples[index-1].top,sample.max))<=1.1),'bottom scroll follows only the actual shrinking range '+scene,samples);
   check(!input||input.isConnected&&input.value===original,'collapsed editor retains its value and DOM '+scene);
   summary.click();await pause(30);
   const reversingHeight=detail.getBoundingClientRect().height;summary.click();
   check(!detail.open&&Math.abs(detail.getBoundingClientRect().height-reversingHeight)<=1,'rapid reversal continues from the rendered height '+scene);
   await pause(30);summary.click();await settle(detail);
   check(detail.open,'rapid reversal finishes at the final requested open state '+scene);
   // A user scroll during the spring is independent of the one-off measurement restoration.
   scroller.scrollTop=Math.min(160,scroller.scrollHeight-scroller.clientHeight);summary.click();await frame();
   const userTop=Math.min(70,scroller.scrollHeight-scroller.clientHeight);scroller.scrollTop=userTop;await frame();
   check(Math.abs(scroller.scrollTop-Math.min(userTop,scroller.scrollHeight-scroller.clientHeight))<=1.1,'active spring does not lock subsequent user scrolling '+scene);
   await settle(detail);
   summary.click();await pause(30);document.documentElement.dataset.reduceMotion='true';await frame();await frame();
   check(detail.open&&!detail.hasAttribute('data-studio-disclosure-animating')&&!detail.style.getPropertyValue('--studio-disclosure-height'),'reduced motion finishes an active disclosure at its static state '+scene);
   summary.click();
   check(!detail.open&&!detail.hasAttribute('data-studio-disclosure-animating'),'reduced motion toggle remains synchronous '+scene);
   delete document.documentElement.dataset.reduceMotion;
   result.cases.push({scene,before,immediate,samples});
  }
  window.disclosureScrollScene('parameters-model','light');await pause(350);
  const source=document.querySelector('.parameter-source'),units=document.querySelector('.parameter-si-note');
  check(source&&!source.open&&units&&!units.open,'configuration source and SI information start collapsed');
  for(const [label,node] of [['source',source],['SI units',units]]){
   check(!!node,label+' disclosure is present');
   const trigger=document.querySelector(`[data-studio-disclosure-target="${node.id}"]`);
   check(trigger?.getAttribute('aria-expanded')==='false',label+' visible trigger starts collapsed');
   const before=trigger.getBoundingClientRect();trigger.click();await settle(node);
   const after=trigger.getBoundingClientRect();
   check(node.open&&trigger.getAttribute('aria-expanded')==='true',label+' visible trigger follows the disclosure state');
   check(Math.abs(before.left-after.left)<1&&Math.abs(before.top-after.top)<1,label+' trigger stays in the compact summary row');
   trigger.click();await settle(node);
  }
  const inspector=document.querySelector('.setup-inspector');let checkDetails=document.querySelector('#profile-check-details'),review=document.querySelector('#profile-review-defaults');
  check(checkDetails?.querySelector(':scope > summary')&&!document.querySelector('.profile-setup-guide > summary')&&document.querySelector('.profile-guide-heading'),'compact configuration check provides an expandable detailed guide');
  if(!checkDetails.open){checkDetails.firstElementChild.click();await settle(checkDetails);}
  for(const node of [source,units,review])if(!node.open){node.firstElementChild.click();await settle(node);}
  const field=document.querySelector('[data-profile-field=\'["core","model","gravity_scale","joint1"]\']');
  field.value='1.234567';field.dispatchEvent(new Event('input',{bubbles:true}));
  checkDetails=document.querySelector('#profile-check-details');
  review=document.querySelector('#profile-review-defaults');
  check(checkDetails.open&&review.open,'updating the draft preserves the check-detail and hardware-review disclosure state');
  const scroller=document.querySelector('.studio-page-body');
  scroller.scrollTop=Math.max(150,document.querySelector('.setup-main').offsetTop-120);await frame();
  for(const group of ['motion','observation','safety','model']){
   const button=document.querySelector(`[data-profile-group="${group}"]`);
   const select=document.querySelector('[data-profile-group-select]'),compact=!button.getClientRects().length;
   const navigation=compact?select.closest('.studio-select').querySelector('.ros-select-trigger'):button;
   navigation.focus({preventScroll:true});
   const before=scroller.scrollTop;
   if(compact){navigation.click();select.closest('.studio-select').querySelector(`[role="option"][data-value="${group}"]`).click();}
   else button.click();
   await pause(350);
   const after=scroller.scrollTop,max=scroller.scrollHeight-scroller.clientHeight;
   check(inspector===document.querySelector('.setup-inspector')&&[checkDetails,source,units,review].every(node=>node.isConnected&&node.open),'parameter navigation retains mounted inspector and its expanded state '+group,{inspectorConnected:inspector.isConnected,sameInspector:inspector===document.querySelector('.setup-inspector'),details:[checkDetails,source,units,review].map(node=>({id:node.id,class:node.className,connected:node.isConnected,open:node.open}))});
   check(Math.abs(after-Math.min(before,max))<=1.1,'parameter navigation keeps the current editor scroll without jumping to the page top '+group,{before,after,max});
   check(document.activeElement===navigation,'parameter navigation preserves the selected navigation focus '+group,{compact,width:innerWidth,focus:document.activeElement?.className});
   check(state.profileDirty&&state.profileEditor.core.model.gravity_scale.joint1===1.234567,'parameter navigation retains the edited draft '+group);
  }
  check(document.querySelector('[data-profile-field=\'["core","model","gravity_scale","joint1"]\']').value==='1.234567','returning to a parameter group restores its edited field');
  return result;
 })();
}
app.whenReady().then(async()=>{
 fs.mkdirSync(output,{recursive:true});
 const win=new BrowserWindow({width:1280,height:900,show:false,webPreferences:{preload:fixture.preload,sandbox:false,backgroundThrottling:false,offscreen:process.argv.includes('--hidden')}});
 const deadline=setTimeout(()=>{console.error('Disclosure checks exceeded 60 seconds');app.exit(1);},60000);
 await win.loadFile(fixture.index);if(!process.argv.includes('--hidden'))win.showInactive();
 await win.webContents.executeJavaScript(`term?.dispose();term=null;fit=null;window.Terminal=undefined;window.studioFixtureRescue=true;window.disclosureScrollScene=${scene};void 0`);
 const report={source:'Production renderer, CSS and motion; device-rejecting offline fixture',runtime:process.versions.electron,viewports:[]};
 for(const width of [1280,680]){
  win.setContentSize(width,900);
  const result=await win.webContents.executeJavaScript(`(${disclosureChecks})()`);
  report.viewports.push({width,...result});
 }
 fs.writeFileSync(path.join(output,'report.json'),JSON.stringify(report,null,2));
 clearTimeout(deadline);
 console.log('DISCLOSURE_SCROLL_PASS '+JSON.stringify({viewports:report.viewports.length,checks:report.viewports.reduce((n,value)=>n+value.checks.length,0),report:path.join(output,'report.json')}));
 win.destroy();app.quit();
}).catch(error=>{console.error(error.stack);app.exit(1);});
