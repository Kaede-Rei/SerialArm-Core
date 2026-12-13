/* 隔离的离线界面，验证设备状态面板在刷新和切换会话期间的双向动效 */
const fs=require('node:fs'),os=require('node:os'),path=require('node:path');
const {app,BrowserWindow}=require('electron');
const {buildFixture}=require('./studio-ui-fixture.cjs');
const directory=fs.mkdtempSync(path.join(os.tmpdir(),'serialarm-session-strip-'));
const fixture=buildFixture(path.join(directory,'fixture'));
const renderer=fs.readFileSync(path.join(__dirname,'render-studio-ui.cjs'),'utf8');
const scene=renderer.slice(renderer.indexOf('function setScene('),renderer.indexOf('function snapshot('));
app.setPath('userData',path.join(directory,'userdata'));
app.commandLine.appendSwitch('force-device-scale-factor','1');

async function verifySession(sceneName){
 const frame=()=>new Promise(requestAnimationFrame);
 const check=(value,message)=>{if(!value)throw Error(sceneName+' '+message);};
 const panel=()=>document.querySelector('.workspace-operation-panel');
 const toggle=()=>document.querySelector('#workbench-session-details');
 const strip=()=>toggle().parentElement;
 const moving=()=>!!strip().dataset.sessionMoving;
 const height=()=>strip().getBoundingClientRect().height;
 const sample=()=>({height:height(),opacity:+getComputedStyle(panel()).opacity,angle:parseFloat(getComputedStyle(toggle().lastElementChild).rotate)});
 const settled=async()=>{
  const samples=[sample()],deadline=performance.now()+2400;
  while(moving()&&performance.now()<deadline){
   await frame();refreshWorkbenchStatus();updateWorkbenchControlState();samples.push(sample());
  }
  check(!moving()&&!$('page').style.getPropertyValue('--session-height'),'动效结束后仍有临时高度');
  return samples;
 };
 setScene(sceneName,'light');
 await document.fonts.ready;await frame();await frame();
 check(toggle()&&!toggle().hidden&&!panel().getClientRects().length,'未连接时应默认收起');
 const closed=height();
 toggle().click();
 const opening=await settled(),expanded=height();
 check(expanded>closed+30,'展开高度异常 '+JSON.stringify({closed,expanded}));
 toggle().click();
 check(panel().inert&&toggle().getAttribute('aria-expanded')==='false','收起时立即退出交互');
 const closing=await settled();
 check(height()===closed&&!panel().getClientRects().length,'收起后未恢复自然布局');
 for(const [samples,start] of [[opening,closed],[closing,expanded]]){
  check(Math.abs(samples[0].height-start)<1,'切换时高度跳变');
  check(samples.some(s=>s.height>closed+2&&s.height<expanded-2&&s.opacity>0&&s.opacity<1&&s.angle>0&&s.angle<180),'缺少弹簧中间帧 '+JSON.stringify(samples));
 }
 toggle().click();await frame();await frame();
 const mid=height();toggle().click();
 check(moving()&&Math.abs(height()-mid)<1,'快速反向时跳变');
 await frame();toggle().click();
 const before=height();
 render();
 check(Math.abs(height()-before)<1,'重渲染时跳变');
 await settled();
 check(height()===expanded&&toggle().getAttribute('aria-expanded')==='true','刷新后展开状态丢失');
 toggle().click();await frame();
 const duringClose=height();
 render();
 check(Math.abs(height()-duringClose)<1&&toggle().getAttribute('aria-expanded')==='false','刷新打断收起动效');
 state.session={state:'running',mode:'workbench'};state.telemetry={robot_state:'FAULT'};
 updateWorkbenchControlState();
 check(toggle().hidden&&!moving()&&!panel().inert&&panel().getClientRects().length,'进入运行或故障状态后控件仍被遮挡');
 state.session=null;state.telemetry={};updateWorkbenchControlState();
 toggle().click();await frame();
 document.documentElement.dataset.reduceMotion='true';await frame();
 check(!moving()&&height()===expanded,'中途减弱动效未立即展开');
 toggle().click();
 check(!moving()&&height()===closed,'减弱动效未立即收起');
 toggle().click();
 check(!moving()&&height()===expanded,'减弱动效未立即展开');
 toggle().click();
 delete document.documentElement.dataset.reduceMotion;
 return {sceneName,closed,expanded,opening:opening.length,closing:closing.length};
}

async function verifyFrozenHeaders(){
 const frames=()=>new Promise(resolve=>requestAnimationFrame(()=>requestAnimationFrame(resolve)));
 const routes=['hardware','calibration-teaching','calibration-observation','workbench','geometry-repeat','parameters-model','run','settings'];
 for(const name of routes){
  setScene(name,'light');
  await frames();
  const page=document.querySelector('#page'),body=page.querySelector('.studio-page-body');
  const task=body.querySelector('.studio-workspace-task')||body;
  const extent=document.createElement('div');
  extent.style.height='1400px';task.append(extent);
  await frames();
  const headers=[...page.querySelectorAll(':scope > .page-head,:scope > .studio-page-context, #workbench-session-details, #start-workbench')].filter(el=>el.getClientRects().length);
  const top=node=>node.getBoundingClientRect().top, before=headers.map(top);
  const dock=body.querySelector('[data-layout-dock=side][data-layout-open=true] > [data-workspace-preview]');
  if(name==='hardware'&&(!dock||Math.abs(top(dock)-top(headers[0]))>2))throw Error('硬件页右侧模型未占满可用高度');
  if(name==='calibration-observation'&&(page.querySelector('.page-title')?.textContent!=='外力估计 · 校准与验证'||!document.querySelector('#railbody').textContent.includes('外力估计')))throw Error('外力估计标题与导航不匹配');
  body.scrollTop=250;
  await frames();
  if(!headers.length||body.scrollTop<100||headers.some((node,i)=>Math.abs(top(node)-before[i])>1))
   throw Error(name+' 顶部操作随正文移动 '+JSON.stringify({before,after:headers.map(top),scroll:body.scrollTop}));
 }
 return routes;
}

app.whenReady().then(async()=>{
 const win=new BrowserWindow({width:1440,height:900,show:false,frame:false,webPreferences:{
  preload:fixture.preload,sandbox:false,offscreen:true,backgroundThrottling:false
 }});
 try{
  await win.loadFile(fixture.index);
  console.log(await win.webContents.executeJavaScript(scene+';('+verifyFrozenHeaders+')()'));
  for(const [name,width,height] of [['workbench-tuning',1440,900],['geometry-repeat',1000,720]]){
   win.setContentSize(width,height);
   console.log(await win.webContents.executeJavaScript(scene+';('+verifySession+')('+JSON.stringify(name)+')'));
  }
  win.destroy();app.quit();
 }catch(error){console.error(error);win.destroy();app.exit(1);}
});
