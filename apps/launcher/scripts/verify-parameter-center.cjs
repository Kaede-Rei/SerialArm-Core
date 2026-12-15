/* Real renderer + real scoped Profile persistence, restricted to temporary files. */
const fs=require('node:fs'),path=require('node:path'),os=require('node:os');
const {spawnSync}=require('node:child_process');
const {app,BrowserWindow}=require('electron');
const {buildFixture}=require('./studio-ui-fixture.cjs');
app.commandLine.appendSwitch('force-device-scale-factor','1');
const out=fs.mkdtempSync(path.join(os.tmpdir(),'serialarm-parameter-center-'));
const fixture=buildFixture(path.join(out,'fixture'));
const dataPath=path.join(fixture.directory,'data.json'),data=JSON.parse(fs.readFileSync(dataPath));
const program=path.join(__dirname,'parameter-center-fixture.py'),home=path.join(out,'profile');
const result=spawnSync('python3',[program,home,'initialize'],{input:JSON.stringify({editor:data.editor}),encoding:'utf8'});
if(result.status!==0)throw Error(result.stderr);
data.editor=JSON.parse(result.stdout);data.info.available.model=false;
fs.writeFileSync(dataPath,JSON.stringify(data));
let preload=fs.readFileSync(fixture.preload,'utf8');
preload=preload.replace("if(name==='status')",`if(['profile_editor_save','profile_editor_load'].includes(name)){const r=require('node:child_process').spawnSync('python3',[${JSON.stringify(program)},${JSON.stringify(home)},name],{input:JSON.stringify(params||{}),encoding:'utf8'});if(r.status!==0)throw Error(r.stderr);return JSON.parse(r.stdout);}if(name==='inspect')return data.info;if(name==='readiness')return {state:'configuring',checks:{},evidence:{}};if(name==='status')`);
fs.writeFileSync(fixture.preload,preload);
const renderScript=fs.readFileSync(path.join(__dirname,'render-studio-ui.cjs'),'utf8');
const scene=renderScript.slice(renderScript.indexOf('function setScene('),renderScript.indexOf('function snapshot('));
async function verifyReviewLayout(width,height){
 const frame=()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
 const check=(ok,message)=>{if(!ok)throw Error(width+'×'+height+' '+message);};
 const rect=node=>node.getBoundingClientRect();
 const exposed=node=>{
  const {x,y,width,height}=rect(node);
  return node.contains(document.elementFromPoint(x+width/2,y+height/2));
 };
 await frame();
 check(innerWidth===width&&innerHeight===height,'Unexpected viewport '+innerWidth+'×'+innerHeight);
 Object.assign(state,{profileCenterView:'edit',profileSearchQuery:'',profileReviewSelection:null,profileRawInputs:{},profileFieldErrors:{}});
 setScene('parameters-offsets','light');
 document.documentElement.dataset.reduceMotion='true';
 state.session={state:'running',mode:'workbench'};
 state.telemetry={robot_state:'INACTIVE'};
 render();await frame();
 const sidebar=document.querySelector('.setup-sidebar'),group=document.querySelector('[data-profile-group-select]');
 const nav=sidebar.querySelector('.parameter-groups'),switcher=document.querySelector('.dv-view-mode');
 check(group.value==='offsets'&&nav.querySelector('[aria-current]').dataset.profileSheet==='offsets','Wrong offset group');
 document.querySelector('[data-axis-mode=single]').click();
 profileScrollport().scrollTop=1e6;await frame();
 const summary=rect(document.querySelector('.profile-configuration-status'));
 check(rect(nav).bottom<=summary.top,'Navigation overlaps the status footer');
 if(nav.getClientRects().length){
  const selected=rect(nav.querySelector('[aria-current]')),marker=rect(nav.querySelector('.studio-segment-indicator'));
  check(['left','top','width','height'].every(key=>Math.abs(selected[key]-marker[key])<1),
   'Active group highlight is misaligned '+JSON.stringify({selected,marker}));
 }
 if(!sidebar.getClientRects().length){
  profileScrollport().scrollTop=0;await frame();
  const picker=rect(group.closest('.setup-group-compact')),mode=rect(switcher);
  check(picker.right<=mode.left||picker.bottom<=mode.top,'Group picker overlaps axis mode');
 }
 document.querySelector('[data-axis-mode=all]').click();
 setScene('parameters-hardware','light');
 const {core,joint_names}=state.profileEditor;
 for(const joint of joint_names){
  core.control.controller.rigid.kp[joint]+=1;
  core.control.controller.rigid.kd[joint]+=1;
  core.model.gravity_scale[joint]+=.01;
 }
 render();bindProfileCenter();
 document.querySelector('[data-profile-review]').click();
 await document.fonts.ready;await frame();
 const footer=document.querySelector('.profile-review-footer'),table=document.querySelector('.profile-review-table');
 const rows=table.tBodies[0].rows,scrollport=profileScrollport();
 check(rows.length>=12&&scrollport.scrollHeight>scrollport.clientHeight,'Expected a scrollable review');
 const gaps=()=>{
  const box=rect(footer),label=rect(footer.querySelector('span')),save=rect(footer.querySelector('[data-profile-save-selected]'));
  return [Math.min(label.left,save.left)-box.left,box.right-Math.max(label.right,save.right),Math.min(innerHeight,box.bottom)-Math.max(label.bottom,save.bottom)];
 };
 const start=gaps();
 const first=rows[0].querySelector('[data-profile-review-field]');
 const left=rect(first).left-rect(table).left;
 check(exposed(first),'First review checkbox is covered');
 const last=rows[rows.length-1].querySelector('[data-profile-revert]');
 scrollport.scrollTop=scrollport.scrollHeight;
 table.parentElement.scrollLeft=table.parentElement.scrollWidth;
 await frame();
 const end=gaps(),right=rect(table).right-rect(last).right;
 const result={width,height,rows:rows.length,start,end,left,right,clearance:rect(footer).top-rect(last).bottom};
 const details=JSON.stringify(result);
 for(const [l,r,b] of [start,end])check(l>=12&&r>=12&&b>=10,'Review footer insets '+details);
 for(const row of [table.tHead.rows[0],rows[0],rows[rows.length-1]]){
  const firstCell=getComputedStyle(row.firstElementChild),lastCell=getComputedStyle(row.lastElementChild);
  check(parseFloat(firstCell.paddingLeft)>=12&&parseFloat(lastCell.paddingRight)>=12,'Review cell insets '+details);
 }
 check(left>=12&&right>=12,'Review table insets '+details);
 check(result.clearance>=0&&rect(last).right<=innerWidth&&exposed(last),'Final review action is clipped '+details);
 check(exposed(footer.querySelector('[data-profile-save-selected]')),'Save action is covered '+details);
 document.querySelector('[data-profile-review-close]').click();await frame();
 check(document.querySelector('[data-profile-review]')&&!document.querySelector('.profile-review-footer'),'Back to editing');
 return result;
}
app.setPath('userData',path.join(out,'userdata'));
app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1440,height:900,frame:false,show:false,webPreferences:{preload:fixture.preload,sandbox:false,offscreen:true,backgroundThrottling:false}});
 try{
  await win.loadFile(fixture.index);await win.webContents.executeJavaScript('document.fonts.ready');
  await win.webContents.executeJavaScript(scene+`;setScene('parameters-hardware','light');bindProfileCenter();`);
  const value=await win.webContents.executeJavaScript(`(async()=>{
   const assert=(value,message)=>{if(!value)throw Error(message);};
   const acc=state.profileEditor.core.safety_policy.max_acc,prior=structuredClone(acc);
   const [first,second,third]=state.profileEditor.joint_names;
   switchProfileGroup('safety');
   assert(!$('profile-lower-acc'),'No Seeed reference on other profiles');
   state.profileEditor.seeed_planning_max_acc=1;
   Object.assign(acc,{[first]:.7,[second]:2,[third]:1.5});render();
   const invalid=[...document.querySelectorAll('.profile-safety-limits input[data-profile-field]')].find(n=>JSON.parse(n.dataset.profileField).join('.')==='core.safety_policy.max_acc.'+third);
   invalid.value='';invalid.dispatchEvent(new Event('input',{bubbles:true}));
   $('profile-lower-acc').click();
   assert(acc[first]===.7&&acc[second]===1&&invalid.value===''&&acc[third]===1.5,'Only valid draft values above the planning limit are reduced');
   assert(JSON.stringify(profileSavedValues().core.safety_policy.max_acc)===JSON.stringify(prior),'Planning reference never auto-saves');
   state.profileEditor.core.safety_policy.max_acc=prior;delete state.profileEditor.seeed_planning_max_acc;
   state.profileRawInputs={};state.profileFieldErrors={};state.profileGroup='hardware';render();
   assert(document.querySelectorAll('[data-profile-group]').length===7,'The parameter directory includes integration and the control subgroups');
   for(const theme of ['light','dark']) {
    state.theme=theme;applyTheme();const header=document.querySelector('.profile-center .setup-save-context'),card=header.closest('.studio-workspace-task');
    assert(getComputedStyle(header).backgroundColor===getComputedStyle(card).backgroundColor,'Save toolbar matches its card surface in '+theme);
    assert(getComputedStyle(header,'::before').backgroundColor===getComputedStyle(card).backgroundColor,'Sticky toolbar cover matches its card in '+theme);
   }
   state.theme='light';applyTheme();
   state.readiness.commissioning={groups:[{id:'foundation',steps:[{id:'mapping_validation',label:'Mapping and limits'}]}]};
   state.commissioningContext={task:'mapping_validation',path:'MIT',profile:JSON.stringify(profileWorkspaceIdentity())};
   render();bindProfileCenter();
   assert(document.querySelector('[data-commissioning-return]')&&!document.querySelector('#profile-return-ready'),'Commissioning edit exposes one return to the task');
   openProfileReview();bindProfileCenter();
   assert(document.querySelector('.profile-review-empty')&&!document.querySelector('[data-profile-review-all],[data-profile-save-selected]'),'An empty review shows no selection or save controls');
   assert(!document.querySelector('.setup-inspector,[data-profile-review]')&&document.querySelector('[data-profile-review-close]'),'Review keeps editing controls out of its workspace');
   assert(document.activeElement===document.querySelector('.profile-review .section-title'),'Opening review focuses its heading');
   assert(window.serialArmStudio.motionReduced()||document.querySelector('#page[data-studio-content-enter] .profile-review')&&!document.querySelector('#page [data-studio-content-enter]'),'Review enters as one page');
   document.querySelector('[data-profile-review-close]').click();bindProfileCenter();
   assert(document.activeElement===document.querySelector('[data-profile-review]')&&document.querySelector('.setup-inspector'),'Returning from review restores editing controls and focus');
   switchProfileGroup('safety');
   const scroller=profileScrollport();
   scroller.scrollTop=Math.min(180,scroller.scrollHeight-scroller.clientHeight);
   const editorScroll=scroller.scrollTop,groupReview=document.querySelector('[data-profile-save-group]');
   assert(editorScroll>0,'Review starts from an internally scrolled editor');
   groupReview.focus({preventScroll:true});
   document.documentElement.dataset.reduceMotion='true';
   groupReview.click();
   assert(!document.querySelector('[data-studio-content-enter]'),'Reduced motion settles review without animating');
   document.querySelector('[data-profile-review-close]').click();
   assert(Math.abs(profileScrollport().scrollTop-editorScroll)<2&&document.activeElement===document.querySelector('[data-profile-save-group]'),'Back to editing restores the original scroll and control');
   delete document.documentElement.dataset.reduceMotion;
   state.commissioningContext=null;
   switchProfileGroup('hardware');
   const original=structuredClone(profileSavedValues()),bus=Object.keys(state.profileEditor.hardware.buses)[0];
   state.profileEditor.hardware.buses[bus].device='/unfinished-draft';state.profileDirty=true;
   const joint=state.profileEditor.joint_names[0],path=['core','control','controller','rigid','kp',joint];
   profileAssignPath(state.profileEditor,path,profileGet(state.profileEditor,path)+1);
   state.profileFieldErrors={'core.safety_policy.cmd_vel_scale':'unfinished numeric input'};state.profileRawInputs={'core.safety_policy.cmd_vel_scale':'-'};
   render();bindProfileCenter();openProfileReview('motion');bindProfileCenter();
   assert(document.querySelectorAll('[data-profile-review-field]').length===3,'Changes from separate groups share one review');
   assert(state.profileReviewSelection.length===1,'Current-group save selects only its fields');
   const selectAll=document.querySelector('[data-profile-review-all]'),table=document.querySelector('.profile-review-table');
   const fields=[...document.querySelectorAll('[data-profile-review-field]')],selectionCount=document.querySelector('[data-profile-selection-count]');
   assert(selectAll.indeterminate&&selectionCount.textContent.startsWith('1 / 3'),'Partial review selection is visible at entry');
   selectAll.focus();selectAll.click();
   assert(fields.every(input=>input.checked)&&selectAll.checked&&!selectAll.indeterminate,'Select all checks each field in place');
   assert(document.activeElement===selectAll&&selectAll.isConnected&&table.isConnected&&fields.every(input=>input.isConnected),'Select all retains the mounted table, checkboxes and focus');
   fields[0].click();
   assert(selectAll.indeterminate&&selectionCount.textContent.startsWith('2 / 3'),'Changing one field updates partial selection and count');
   selectAll.click();selectAll.click();
   assert(fields.every(input=>!input.checked)&&document.querySelector('[data-profile-save-selected]').disabled,'Clearing all disables the save action');
   await saveProfileSelected([path]);
   assert(state.profileEditor.hardware.buses[bus].device==='/unfinished-draft','Other draft survives scoped save');
   assert(profileSavedValues().hardware.buses[bus].device===original.hardware.buses[bus].device,'Unselected hardware was not saved');
   assert(profileGet(profileSavedValues(),path)===profileGet(original,path)+1,'Selected gain really saved');
   assert(state.profileRawInputs['core.safety_policy.cmd_vel_scale']==='-','Unfinished invalid input survives scoped save');
   assert(profileChanges().length===2,'Only remaining unsaved changes remain');
   state.profileCenterView='edit';state.profileSearchQuery='';state.profileGroup='hardware';render();bindProfileCenter();
   const search=document.querySelector('#profile-search');search.value='joint2 direction';search.dispatchEvent(new Event('input',{bubbles:true}));
   assert(document.querySelectorAll('[data-profile-search-target]').length===1,'Joint and field search resolves exact field');
   assert(document.querySelector('[data-profile-search-target]').dataset.profileSearchTarget==='core.calibration.joints.joint2.direction','Search retains stable field identity');
   openProfileReview();bindProfileCenter();document.querySelector('[data-profile-revert]').click();bindProfileCenter();
   assert(profileChanges().length===1,'Field revert preserves other edits');
   assert(profileHasUnsavedChanges(),'Invalid raw input counts as an unsaved draft');
   const fresh={...structuredClone(state.profileEditor),...structuredClone(profileSavedValues())};
   fresh.core.model.gravity_scale[joint]=1.15;fresh.saved_values=structuredClone({core:fresh.core,hardware:fresh.hardware,profile_entry:fresh.profile_entry});
   rebaseProfileDraft(fresh);
   assert(state.profileEditor.core.model.gravity_scale[joint]===1.15,'Fresh saved values are not overwritten by stale untouched draft fields');
   assert(profileChanges().length===1,'Rebase retains only actual unsaved edits');
   switchProfileGroup('mapping');
   assert(state.profileGroup==='actuators'&&document.querySelector('[data-profile-sheet=actuators][aria-current]')&&
    document.querySelector('[data-profile-group-select]').value==='actuators','Mapping selects actuator assignments in both navigation modes');
   document.querySelector('[data-actuator-id-radix="16"]').click();
   const ids=['motor_id','master_id'].map(key=>['hardware','damiao','actuators',joint,key]);
   for(const [index,input] of [...document.querySelectorAll('[data-actuator-id]')].slice(0,2).entries()){
    input.value=index===0?'2A':'0x11';
    input.dispatchEvent(new Event('input',{bubbles:true}));
   }
   openProfileReview('hardware');
   const idRows=ids.map(path=>[...document.querySelectorAll('[data-profile-review-field]')].find(box=>box.dataset.profileReviewField===path.join('.'))?.closest('tr'));
   assert(idRows[0]?.cells[3].textContent==='0x2A'&&idRows[1]?.cells[3].textContent==='0x11','Review uses the same hexadecimal display as the editor');
   await saveProfileSelected(ids);
   const disk=await api.request('profile_editor_load',{config:state.config});
   assert(profileGet(disk,ids[0])===42&&profileGet(disk,ids[1])===17,'Hexadecimal entry saves integer IDs to Hardware YAML');
   assert(state.profileRawInputs['core.safety_policy.cmd_vel_scale']==='-','Saving CAN IDs retains unrelated invalid input');
   state.profileEditor.core.control.hold_compensation={enabled:false,integral_gain:{[joint]:.15}};
   delete state.profileEditor.saved_values.core.control.hold_compensation;
   const added=profileChanges().filter(item=>item.id.startsWith('core.control.hold_compensation.'));
   assert(added.length===2&&added.every(item=>item.group==='motion'),'Added parameter blocks produce exact field changes in the right group');
   state.calibrationEntry='gravity_verify';state.page='calibration';state.session={state:'stopped'};state.telemetry={};
   state.profileEditor.core.control.runtime.control_path='MIT';
   state.profileEditor.hardware.buses[bus].device='/unrelated-draft';
   renderedPage='';renderedPageViewKey='';shell();
   const scaleInput=document.querySelector('[data-verify-scale-index="0"]');
   assert(scaleInput&&!scaleInput.disabled&&$('gravity-verify-activate').hidden,'Offline scales remain visible without inactive workflow actions');
   scaleInput.value='1.1234567890123457';
   const measure=document.createElement('span');
   measure.style.cssText='position:absolute;white-space:pre;visibility:hidden';
   measure.style.font=getComputedStyle(scaleInput).font;
   measure.textContent=scaleInput.value;
   scaleInput.after(measure);
   assert(scaleInput.clientWidth>=measure.getBoundingClientRect().width+32,'Full precision fits beside the number control and padding');
   measure.remove();
   scaleInput.value='0.92';scaleInput.dispatchEvent(new Event('input'));
   const cancelled=saveVerificationScales();
   assert($('confirm-dialog').open&&document.querySelector('.gravity-scale-review').textContent.includes('0.92'),'Scale save reviews the requested target');
   $('safety-dismiss').click();await cancelled;
   assert((await api.request('profile_editor_load',{config:state.config})).core_sha===disk.core_sha,'Cancelling preserves disk contents');
   const accepted=saveVerificationScales();
   $('safety-accept').click();await accepted;
   const applied=await api.request('profile_editor_load',{config:state.config});
   assert(applied.core.model.gravity_scale[joint]===.92&&applied.hardware.buses[bus].device===disk.hardware.buses[bus].device,'Only the requested scale is saved to disk');
   assert(!applied.core.model.gravity_model_validated&&state.profileEditor.hardware.buses[bus].device==='/unrelated-draft','Scale save preserves drafts without granting hardware verification');
   const savedToast=document.querySelector('.action-toast button');
   assert(savedToast,'A successful scale save offers a shortcut to parameters');
   savedToast.click();
   for(let i=0;i<40&&state.page!=='profile_setup';i++)await new Promise(resolve=>setTimeout(resolve,30));
   assert(state.page==='profile_setup'&&state.profileGroup==='model','Toast opens gravity parameters');
   return {groups:7,gravityScaleSave:true,scopedSave:true,remainingDraft:true,invalidDraftRetained:true,search:true,revert:true,hexIdSave:true};
  })()`);
  const layouts=[];
  for(const [width,height] of [[1000,720],[1280,800],[1800,960]]){
   win.setContentSize(width,height);
   layouts.push(await win.webContents.executeJavaScript(scene+';('+verifyReviewLayout+')('+width+','+height+')'));
  }
  console.log(JSON.stringify({out,...value,layouts}));win.destroy();app.quit();
 }catch(error){console.error(error);win.destroy();app.exit(1);}
});
