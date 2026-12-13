/* 隔离的离线界面，验证关节表、单轴分段、焦点和快速反向切换 */
const fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {app,BrowserWindow}=require('electron');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const directory=fs.mkdtempSync(path.join(os.tmpdir(),'serialarm-local-motion-'));
const fixture=buildFixture(path.join(directory,'fixture'));
const renderer=fs.readFileSync(path.join(__dirname,'render-studio-ui.cjs'),'utf8');
const scene=renderer.slice(renderer.indexOf('function setScene('),renderer.indexOf('function snapshot('));
app.setPath('userData',path.join(directory,'userdata'));
app.commandLine.appendSwitch('force-device-scale-factor','1');


async function verifyMotion(){
 const frame=()=>new Promise(requestAnimationFrame);
 const check=(value,message)=>{if(!value)throw Error(message);};
 const plate=group=>group.querySelector(':scope > .studio-segment-indicator');
 const pos=(node,group,axis)=>node.getBoundingClientRect()[axis]-group.getBoundingClientRect()[axis];
 async function travel(group,target,axis,select,reverse=false){
  const marker=plate(group);
  check(marker&&!marker.hidden&&getComputedStyle(marker).pointerEvents==='none','找不到可见且不挡点击的选中底板 '+group.className+' '+[!!marker,marker?.hidden,marker&&getComputedStyle(marker).pointerEvents,document.activeElement.className]);
  const current=()=>pos(marker,group,axis);
  const start=current(),end=pos(target,group,axis),samples=[];
  const deadline=performance.now()+2400;
  select();
  do{
   await frame();samples.push(current());
   check(plate(group)===marker&&!marker.hidden&&getComputedStyle(marker).opacity==='1','过渡期间底板被替换或淡化');
   if(reverse&&Math.abs(current()-start)>1)break;
  }while(Math.abs(current()-end)>.25&&performance.now()<deadline);
  check(samples.some(v=>v>Math.min(start,end)+.25&&v<Math.max(start,end)-.25),'未经过中间位置 '+state.profileGroup+' '+[start,end,samples]);
  if(!reverse)check(Math.abs(current()-end)<=.25,'底板未对齐 '+state.profileGroup+' '+[start,end,samples]);
  return samples.length;
 }
 const result={};
 for(const page of ['parameters-model','parameters-mapping','parameters-offsets','parameters-safety']){
  setScene(page,'light');
  await frame();await frame();
  const sheets=[...document.querySelectorAll('.dv-sheet')].filter(node=>node.getClientRects().length&&node.querySelectorAll('tr[data-parameter-joint]').length>=5);
  check(sheets.length,page+' 未找到关节表');
  const sheet=sheets[0],rows=sheet.querySelector('tbody').rows;
  const pick=i=>rows[i].querySelector('.dv-axis-name').click();
  document.documentElement.dataset.reduceMotion='true';
  pick(0);await frame();
  delete document.documentElement.dataset.reduceMotion;
  const target=rows[4],badge=target.querySelector('b'),y=pos(badge,sheet,'top');
  await travel(sheet,target,'top',()=>pick(4),true);
  check(target.classList.contains('dv-current'),page+' 选中状态滞后');
  const mid=pos(plate(sheet),sheet,'top');
  pick(0);await Promise.resolve();await Promise.resolve();
  check(Math.abs(pos(plate(sheet),sheet,'top')-mid)<.1,page+' 反向时发生跳变');
  for(let i=0;i<100&&Math.abs(pos(plate(sheet),rows[0],'top'))>.1;i++)await frame();
  check(Math.abs(pos(plate(sheet),rows[0],'top'))<=.1,page+' 反向后未对齐');
  const field=target.querySelector('input:not(:disabled)')||target.querySelector('button:not(:disabled)');
  result[page]=await travel(sheet,target,'top',()=>field.focus({preventScroll:true}));
  check(target.classList.contains('dv-current')&&field===document.activeElement&&Math.abs(pos(badge,sheet,'top')-y)<1,page+' 焦点或行高变化');
  for(const group of sheets){
   const row=group.querySelector('tr.dv-current'),marker=plate(group);
   check(row===group.querySelector('tbody').rows[4]&&Math.abs(pos(marker,row,'top'))<1&&Math.abs(marker.offsetWidth-row.offsetWidth)<1&&Math.abs(marker.offsetHeight-row.offsetHeight)<1,page+' 多表高亮未对齐');
  }
  if(page==='parameters-offsets'){
   const trigger=target.querySelector('.ros-select-trigger'),select=trigger.parentElement.querySelector('select');
   const saved=select.value;
   trigger.click();
   const menu=trigger.parentElement.querySelector('.ros-select-options'),scroll=menu.querySelector('.ros-select-scroll');
   for(let i=0;i<60&&(!plate(scroll)||!menu.contains(document.activeElement));i++)await frame();
   check(plate(scroll)&&menu.contains(document.activeElement),'下拉菜单没有选项或键盘焦点');
   const options=[...scroll.querySelectorAll('[role=option]:enabled')],next=options[(options.indexOf(document.activeElement)+1)%options.length];
   result.dropdown=await travel(scroll,next,'top',()=>document.activeElement.dispatchEvent(
    new KeyboardEvent('keydown',{key:'ArrowDown',bubbles:true,cancelable:true})));
   check(document.activeElement===next&&select.value===saved,'键盘浏览选项不应提前写入参数');
   menu.hidePopover();await frame();
   const single=document.querySelector('[data-axis-mode=single]'),all=document.querySelector('[data-axis-mode=all]');
   const height=()=>sheet.getBoundingClientRect().height,before=height();
   const moving=travel(single.parentElement,single,'left',()=>single.click());
   await frame();await frame();
   const midHeight=height();
   result.mode=await moving;
   for(let i=0;i<120&&sheet.dataset.studioLayoutResizing;i++)await frame();
   check(Math.abs(before-midHeight)>1&&Math.abs(height()-midHeight)>1&&!sheet.style.blockSize,'单轴切换应平滑改变表格高度并释放临时尺寸');
   check(plate(sheet).hidden,'单轴模式不应重复显示整行底板');
   const strip=sheet.querySelector('.dv-axis-strip'),button=strip.querySelector('button');
   result.strip=await travel(strip,button,'left',()=>button.click());
   await travel(all.parentElement,all,'left',()=>all.click());
  }
  document.documentElement.dataset.reduceMotion='true';
  pick(3);await frame();
  check(!plate(sheet).hidden&&Math.abs(pos(plate(sheet),rows[3],'top'))<.5,page+' 减弱动效未直接到达终点');
  delete document.documentElement.dataset.reduceMotion;
 }
 return result;
}

app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1440,height:900,show:true,frame:false,webPreferences:{
  preload:fixture.preload,sandbox:false,backgroundThrottling:false
 }});
 try{
  await win.loadFile(fixture.index);win.show();win.focus();win.webContents.focus();
  await win.webContents.executeJavaScript("window.motionErrors=[];window.addEventListener('error',e=>motionErrors.push(e.message));void 0");
  console.log(await win.webContents.executeJavaScript(scene+';('+verifyMotion+')()'));
  const errors=await win.webContents.executeJavaScript('motionErrors');
  if(errors.length)throw Error(errors.join(' / '));
  win.destroy();app.quit();
 }catch(error){console.error(error);win.destroy();app.exit(1);}
});
