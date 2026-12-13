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
 const value=node=>Number(node.style.getPropertyValue('--studio-selection'));
 const sample=async(node,end)=>{
  const frames=[],deadline=performance.now()+2400;
  do{
   await frame();frames.push(value(node));
  }while(value(node)!==end&&performance.now()<deadline);
  check(value(node)===end&&frames.some(v=>v>0&&v<1),'缺少过渡帧 '+state.profileGroup+' '+end+' '+node.outerHTML.slice(0,100)+' '+frames);
  return frames.length;
 };
 const result={};
 for(const page of ['parameters-model','parameters-mapping','parameters-offsets','parameters-safety']){
  setScene(page,'light');
  await frame();await frame();
  const tables=[...document.querySelectorAll('.dv-sheet tbody')].filter(node=>node.getClientRects().length&&node.rows.length>=5);
  check(tables.length,page+' 未找到关节表');
  const rows=tables[0].rows;
  const pick=i=>rows[i].querySelector('.dv-axis-name').click();
  pick(0);await frame();
  if(value(rows[0])!==1)await sample(rows[0],1);
  const target=rows[4],badge=target.querySelector('b');
  check(target.dataset.studioSelection==='true',page+' 未接入动效');
  const start=getComputedStyle(badge).backgroundColor;
  const y=badge.getBoundingClientRect().top;
  pick(4);
  check(target.classList.contains('dv-current')&&value(target)<1,page+' 选中状态与动效没有分离');
  await frame();await frame();
  const mid=value(target);
  check(mid>0&&mid<1&&getComputedStyle(badge).backgroundColor!==start&&getComputedStyle(target).boxShadow!=='none',page+' 选中行没有同步渲染 '+mid);
  pick(0);await Promise.resolve();
  check(Math.abs(value(target)-mid)<.001,page+' 反向时发生跳变');
  await sample(target,0);
  const field=target.querySelector('input:not(:disabled)')||target.querySelector('button:not(:disabled)');
  field.focus({preventScroll:true});
  check(target.classList.contains('dv-current'),page+' 焦点未选中 '+field.outerHTML.slice(0,140)+' '+[field===document.activeElement,target.isConnected,field.getClientRects().length]);
  result[page]=await sample(target,1);
  check(field===document.activeElement&&Math.abs(badge.getBoundingClientRect().top-y)<1,page+' 焦点或行高变化');
  check(tables.every(t=>value(t.rows[4])===1),page+' 多表关节不同步');
  if(page==='parameters-offsets'){
   const single=document.querySelector('[data-axis-mode=single]');
   const sheet=target.closest('.dv-sheet'),height=()=>sheet.getBoundingClientRect().height;
   const before=height();
   single.click();
   await frame();await frame();
   const midHeight=height();
   result.mode=await sample(single,1);
   for(let i=0;i<120&&sheet.dataset.studioLayoutResizing;i++)await frame();
   check(Math.abs(before-midHeight)>1&&Math.abs(height()-midHeight)>1&&!sheet.style.blockSize,'单轴切换应平滑改变表格高度并释放临时尺寸');
   const strip=target.closest('.dv-sheet').querySelector('.dv-axis-strip');
   const button=strip.querySelector('button');
   button.click();result.strip=await sample(button,1);
   document.querySelector('[data-axis-mode=all]').click();await sample(single,0);
  }
  document.documentElement.dataset.reduceMotion='true';
  pick(3);await frame();
  check(value(rows[3])===1&&value(target)===0,page+' 减弱动效未直接到达终点');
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
  console.log(await win.webContents.executeJavaScript(scene+';('+verifyMotion+')()'));
  win.destroy();app.quit();
 }catch(error){console.error(error);win.destroy();app.exit(1);}
});
