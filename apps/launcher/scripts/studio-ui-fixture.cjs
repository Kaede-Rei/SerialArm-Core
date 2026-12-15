/* Read-only fixture for the complete production Electron renderer */
const fs=require('node:fs');
const path=require('node:path');
const {spawnSync}=require('node:child_process');
const {makeCandidate}=require('./gain-ui-fixture.cjs');
const launcher=path.resolve(__dirname,'..'),repo=path.resolve(launcher,'../..');
function buildFixture(directory='/tmp/serialarm-studio-ui',options={}){
 const out=path.resolve(directory);fs.mkdirSync(out,{recursive:true});
 const result=spawnSync('python3',['-c',[
  'import sys,json,pathlib,xml.etree.ElementTree as ET,yaml',
  'root=pathlib.Path(sys.argv[1]);sys.path.insert(0,str(root/"apps/launcher/backend"))',
  'from control_parameters import canonical_core',
  'from parameter_contract import field_constraints',
  'base=root/"src/robot_supports/robots/dm_arm/description"',
  'core_path=base/"config/core/dm_arm.yaml";hardware_path=base/"config/hardware.yaml"',
  'core=canonical_core(yaml.safe_load(core_path.read_text()));hardware=yaml.safe_load(hardware_path.read_text())',
  'urdf=(core_path.parent/core["model"]["urdf_path"]).resolve()',
  'limits={node.get("name"):{"type":node.get("type"),**{k:float(v) for k,v in node.find("limit").attrib.items()}} for node in ET.parse(urdf).getroot().findall("joint") if node.find("limit") is not None}',
  'print(json.dumps(dict(profile="DM-Arm",core=core,hardware=hardware,joint_names=core["model"]["joint_names"],urdf_joint_limits=limits,core_path=str(core_path),hardware_path=str(hardware_path),urdf_path=str(urdf),profile_entry={"hardware":{"plugin":"serial_arm_hardware_damiao"}},field_constraints=field_constraints(core,hardware,{"hardware":{"plugin":"serial_arm_hardware_damiao"}},limits),setup_issues=[])))'
 ].join('\n'),repo],{encoding:'utf8'});
 if(result.status!==0)throw Error(result.stderr);
 const editor=JSON.parse(result.stdout);
 editor.core.model.gravity=[0.012345678901234568,-0.0012345678901234567,-9.81];
 editor.core.model.gravity_scale.joint1=1.1234567890123457;
 const candidate=makeCandidate();
 Object.assign(candidate.model_initialization,{unconstrained_kp:candidate.model_initialization.kp.map(v=>v*4),unconstrained_kd:candidate.model_initialization.kd.map(v=>v*2),pre_modal_kp:candidate.model_initialization.kp.map(v=>v*1.5),pre_modal_kd:candidate.model_initialization.kd.map(v=>v*1.2),modal_adjustments:['sample=0;mode=2;axis=2;stiffness_participation=.85;action=allocate_damping','sample=0;mode=3;axis=3;action=reduce_participating_frequency'],physical_prior:'urdf_geometry_mass_com_inertia',response_demand_source:'checked_demonstration_and_user_acceptance_targets',constraint_role:'execution_guards_not_mechanical_identification'});
 const data={editor,candidate,info:{profile:editor.profile,profile_file:'/offline/robot_profiles.yaml',hardware_plugin:'serial_arm_hardware_damiao',available:{terminal:true,hardware:false,model:true,moveit:false},adapter_status:{terminal:{installed:true,configured:true},hardware:{installed:false,configured:false},moveit:{installed:false,configured:false}},resources:{core:editor.core_path,hardware:editor.hardware_path},checks:[{name:'core',ok:true,detail:editor.core_path},{name:'description',ok:true,detail:editor.urdf_path},{name:'hardware',ok:true,detail:'serial_arm_hardware_damiao'},{name:'ros2_control',ok:false,detail:'未安装 ROS2 适配层'}]},library:[{id:'fixture-white',profile:'DM-Arm',source:'builtin',readiness:{state:'configuring'}},{id:'fixture-tomato',profile:'tomato_picker',source:'external',profile_file:'/offline/tomato_picker/robot_profiles.yaml',readiness:{state:'ready'}}]};
 if(options.fixedPointRecord)data.fixedPointRecord={
  id:'tcp/archive/fixed-point-session.yaml',purpose:'tcp',created_at:1700000000,
  parent_frame:editor.core.model.tool_frame,directory:'/offline/geometry/archive',
  has_result:true,train:8,validation:3,
  candidate:{tcp_xyz_m:[.001,.002,.003],training_rms_mm:.5},
  report:{passed:true,rms_mm:.6,max_mm:.8,errors_mm:[.4,.5,.8]}
 };
 if(options.commissioning){
  const directory=path.join(out,'commissioning-api'),program=path.join(__dirname,'commissioning-ui-fixture.py');
  const request=(operation,params={})=>{const response=spawnSync('python3',[program,directory,operation],{input:JSON.stringify(params),encoding:'utf8'});if(response.status!==0)throw Error(response.stderr);return JSON.parse(response.stdout);};
  const initial=request('initialize'),csp=request('select_path',{path:'CSP'}),editorCSP=request('profile_editor_load');
  request('select_path',{path:'MIT'});
  data.commissioning={...initial,MIT:initial.readiness,CSP:csp,editor:request('profile_editor_load'),editorCSP};
 }
 if(options.model){
  // Offline model executable only; it constructs dynamics without a MotorBus
  // or a control session. No request is sent to the production GUI backend.
  const {developmentBackend}=require('../desktop/native-runtime.cjs');
  const backend=developmentBackend(repo),manifest=JSON.parse(fs.readFileSync(path.join(repo,'.install/manifest.json'),'utf8'));
  const probe=path.join(manifest.install_prefix,'bin/serial_arm_model_probe');
  const native=spawnSync(probe,['--config',editor.core_path],{env:backend.env,encoding:'utf8',timeout:10000});
  if(native.status!==0)throw Error('Read-only model fixture: '+native.stderr);
  const parsed=spawnSync(backend.python,['-B','-c',[
   'import json,sys,pathlib',
   'root=pathlib.Path(sys.argv[1]);sys.path.insert(0,str(root/"apps/launcher/backend"))',
   'from profiles import Inspector',
   'inspector=Inspector(root);native=json.loads(sys.argv[2]);info=json.loads(sys.argv[3])',
   'config={"profile":info["profile"],"profile_file":info["profile_file"],"resource_paths":""}',
   'print(json.dumps(inspector.model_payload(config,native,info)))'
  ].join('\n'),repo,native.stdout,JSON.stringify(data.info)],{env:backend.env,encoding:'utf8',timeout:10000});
  if(parsed.status!==0)throw Error('Read-only model payload: '+parsed.stderr);
  data.model=JSON.parse(parsed.stdout);
 }
 if(options.receipt){data.receipt=JSON.parse(fs.readFileSync(path.resolve(options.receipt),'utf8'));data.receiptLabel=path.basename(data.receipt.runtime_baseline_source||'model-receipt','.yaml')+'（只读回执）';}
 if(options.record){
  const directory=path.resolve(options.record),read=name=>JSON.parse(fs.readFileSync(path.join(directory,name),'utf8'));
  const frame=spawnSync('python3',['-c','import csv,json,sys\nwith open(sys.argv[1]) as f:\n rows=csv.DictReader(f);last=next(rows,{})\n for row in rows:last=row\nprint(json.dumps(last))',path.join(directory,'frames.csv')],{encoding:'utf8'});
  if(frame.status!==0)throw Error(frame.stderr);
  data.overlayRecord={directory,candidate:read('gain-candidate.json'),result:read('result.json'),metadata:read('metadata.json'),frame:JSON.parse(frame.stdout)};
 }
 fs.writeFileSync(path.join(out,'data.json'),JSON.stringify(data,null,2));
 fs.writeFileSync(path.join(out,'preload.cjs'),`const {contextBridge}=require('electron');const fs=require('node:fs'),path=require('node:path');const data=require(${JSON.stringify(path.join(out,'data.json'))});const calls=[];const commissioningDirectory=${JSON.stringify(options.commissioning?path.join(out,'commissioning-api'):null)};const fixtureRequest=(operation,params={})=>{if(!commissioningDirectory)throw Error('Commissioning fixture is not enabled');const result=require('node:child_process').spawnSync('python3',[${JSON.stringify(path.join(__dirname,'commissioning-ui-fixture.py'))},commissioningDirectory,operation],{input:JSON.stringify(params),encoding:'utf8'});if(result.status!==0)throw Error(result.stderr);return JSON.parse(result.stdout);};const fail=name=>{throw Error('Offline UI fixture rejects device/write request: '+name);};contextBridge.exposeInMainWorld('studioUiData',data);contextBridge.exposeInMainWorld('serialArm',{prefs:async()=>({theme:'light',language:'zh-CN'}),savePrefs:async()=>({}),request:async(name,params)=>{if(name==='pose_library'&&(params?.action??'load')==='load'){calls.push('pose_library:load');return {revision:'offline',items:[]};}calls.push(name);if(commissioningDirectory&&['readiness','readiness_record','profile_editor_load','profile_editor_save'].includes(name))return fixtureRequest(name,params);if(name==='workbench_stop'){if(params&&Object.keys(params).length)return fail('workbench_stop parameters');return {state:'exited',mode:'workbench'};}if(name==='gain_source_inventory')return {model:{},tasks:[],paths:[]};if(name==='status')return {installed:true,prefix:'/offline/install',session:{state:'idle'}};if(name==='logs')return '';if(name==='profile_library')return {profiles:data.library};if(name==='profiles')return {profiles:data.library.map(item=>({name:item.profile}))};if(name==='inspect')return data.info;if(name==='profile_editor_load')return data.editor;if(name==='model'&&data.model)return data.model;if(name==='pose_library'&&!params?.action)return {items:[],revision:'read-only'};if(name==='geometry_fixed_state'){const frame=data.editor.core.model.tool_frame;const current={active:false,suggested_frame:frame,frame_options:[frame]};const archived=data.fixedPointRecord;if(params?.record)return archived?.id===params.record?{...current,...archived,active:true,read_only:true}:fail(name);return params?.list_records?{...current,records:archived?[archived]:[]}:current;}if(name==='trajectory_list')return {items:[]};if(name==='geometry_repeat_status')return {supported:false,reason:'Offline fixture'};if(name==='hardware_inspect')return {plugin:'serial_arm_hardware_damiao',drivers:[{plugin:'serial_arm_hardware_damiao',available:true,label:'达妙 / Damiao'}]};return fail(name);},graphics:{status:async()=>({effectiveMode:'normal',requestedMode:'normal',requiresRestart:false,status:'ready'}),report:async()=>({}),setMode:async()=>fail('graphics.setMode')},onEvent:()=>{},onCloseRequest:()=>{},window:()=>{},clipboard:{write:async()=>{},read:async()=>''},selectProfile:async()=>null,selectProfilePackage:async()=>null,modelResource:async(file)=>{const resolved=path.resolve(file);if(!data.model?.mesh_files?.includes(resolved))return fail('modelResource outside fixture');const extension=path.extname(resolved).toLowerCase();if(!['.stl','.glb'].includes(extension))return fail('modelResource type');return {path:resolved,extension,data:Uint8Array.from(fs.readFileSync(resolved)).buffer};},revealFile:async()=>{},fixtureCalls:async()=>calls,fixtureReadiness:async(operation,params)=>{if(!['readiness','select_path','clear_tracking_limits','gravity_confirmation','observation','response'].includes(operation))return fail(operation);return fixtureRequest(operation,params);}});`);
 return {directory:out,preload:path.join(out,'preload.cjs'),index:path.join(launcher,'renderer/index.html')};
}
if(require.main===module)console.log(JSON.stringify(buildFixture(process.argv[2])));
module.exports={buildFixture};
