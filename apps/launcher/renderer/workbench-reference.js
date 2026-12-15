'use strict';

// UI state belongs to the mounted view, never to the robot command queue
(() => {
    let current;
    const text = (zh,en) => state.language === 'en' ? en : zh;
    const sym = key => typeof wbIcon === 'function' ? wbIcon(key) : '';
    const point = (native,tool) => native?.state?.frames?.find(frame => frame.name === tool)?.position;
    const valid = (q,count) => Array.isArray(q) && q.length === count && q.every(Number.isFinite);
    function gimbalButton() {
        const label=text('TCP 万向环 · 拖动箭头平移，拖动圆环旋转','TCP gizmo · drag an arrow to translate or a ring to rotate');
        return `<button type="button" data-tcp-gimbal data-motion="press" aria-pressed="false" disabled
            title="${label}" aria-label="${label}">${sym('orbit')}<span>${text('万向环','Gizmo')}</span></button>`;
    }
    function bindTcpDrag({view,host,marker,button,notice,names,joints,tool,read,enabled,busy,submit,signal}){
        // Project Core's translational Jacobian into the current camera plane
        // The damped least-squares step changes a local pose draft, leaving rotation free
        let drag=null;
        const canDrag=()=>{
            const sample=read()?.state;
            return !signal.aborted && enabled() && valid(sample?.positions,names.length) &&
                Array.isArray(sample.tool_jacobian) && sample.tool_jacobian.length===6 &&
                sample.tool_jacobian.slice(0,3).every(row=>valid(row,names.length));
        };
        function jointLimits(joint,i) {
            const limit=joint?.limit;
            const continuous=joint?.type==='continuous';
            let lo=continuous?-Infinity:limit?.lower,hi=continuous?Infinity:limit?.upper;
            if(!continuous && !(Number.isFinite(lo)&&Number.isFinite(hi)&&hi>lo))return null;
            const bounds=effectiveJointBounds(names[i],i,joint);
            if(bounds.limited&&Number.isFinite(bounds.lower)&&Number.isFinite(bounds.upper)){
                lo=Math.max(lo,bounds.lower);hi=Math.min(hi,bounds.upper);
            }
            return lo<hi?{lo,hi,scale:joint.type==='prismatic' ? .05 : 1}:null;
        }
        // Never rewrite a typed value or the initial measurement just to draw
        // the overlay. On deliberate TCP motion start from a bounded draft.
        function recoverDraft(bounds){
            const q=read().state.positions;
            const bounded=q.map((v,i)=>{
                const limit=bounds[i];
                return limit?Math.max(limit.lo,Math.min(limit.hi,v)):v;
            });
            if(bounded.every((v,i)=>v===q[i]))return false;
            submit(bounded);
            return true;
        }
        function dragStep(){
            if(!drag||!Number.isFinite(drag.x))return;
            if(!canDrag()){drag=null;return;}
            const pose=read();
            const p=point(pose,tool), origin=p&&view.projectReference(p);
            if(!origin){notice.hidden=false;drag=null;return;}
            const error=[drag.x-origin[0]*drag.width,drag.y-origin[1]*drag.height];
            if(Math.hypot(...error)<.8 || --drag.remaining<0){
                notice.hidden=drag.remaining>=0;
                if(drag.released)drag=null;
                return;
            }
            const bounds=joints.map(jointLimits);
            if(recoverDraft(bounds))return;
            const J=pose.state.tool_jacobian;
            const axes=names.map((name,i)=>{
                const limits=bounds[i];
                if(!limits)return null;
                const {lo,hi,scale}=limits;
                const q=pose.state.positions[i];
                if(q<lo || q>hi)return null;
                const screen=view.projectReference(p.map((v,k)=>v+.0001*J[k][i]));
                if(!screen)return null;
                return {x:(screen[0]-origin[0])*drag.width*scale*1e4,y:(screen[1]-origin[1])*drag.height*scale*1e4,lo,hi,scale};
            });
            let a=64,b=0,c=64;
            for(const axis of axes)if(axis){
                a+=axis.x*axis.x;b+=axis.x*axis.y;c+=axis.y*axis.y;
            }
            const det=a*c-b*b;
            if(!(det>0))return;
            const x=(c*error[0]-b*error[1])/det,y=(a*error[1]-b*error[0])/det;
            const step=axes.map(axis=>axis?axis.x*x+axis.y*y:0);
            const ratio=.08/Math.max(.08,...step.map(Math.abs));
            const q=pose.state.positions.map((v,i)=>{
                const axis=axes[i];
                return axis?Math.min(axis.hi,Math.max(axis.lo,v+step[i]*axis.scale*ratio)):v;
            });
            if(!q.every(Number.isFinite)||q.every((v,i)=>Math.abs(v-pose.state.positions[i])<1e-7)){
                notice.hidden=false;
                if(drag.released)drag=null;
                return;
            }
            submit(q);
        }
        function start(e){
            if(e.button!==0||busy()||!canDrag()||drag&&!drag.released)return;
            e.preventDefault();
            gimbal?.cancel();
            marker.setPointerCapture(e.pointerId);
            const rect=host.getBoundingClientRect(),start=marker.getBoundingClientRect();
            drag={id:e.pointerId,width:rect.width/100,height:rect.height/100,remaining:0,
                dx:start.x+start.width/2-rect.x-e.clientX,dy:start.y+start.height/2-rect.y-e.clientY};
            notice.hidden=true;
        }
        marker.onpointerdown=start;
        marker.onpointermove=e=>{
            if(!drag||drag.id!==e.pointerId||drag.released)return;
            drag.x=Math.max(20,Math.min(drag.width*100-20,e.clientX+drag.dx));
            drag.y=Math.max(20,Math.min(drag.height*100-20,e.clientY+drag.dy));
            drag.remaining=9;notice.hidden=true;
            if(!busy())dragStep();
        };
        marker.onpointerup=e=>{
            if(drag?.id!==e.pointerId)return;
            if(busy()&&Number.isFinite(drag.x))drag.released=true;
            else drag=null;
        };
        marker.onlostpointercapture=marker.onpointercancel=e=>{
            if(drag?.id===e.pointerId&&!drag.released)drag=null;
        };
        const cancelFree=()=>{drag=null;notice.hidden=true;};
        const gimbal=button && view.bindTcpGimbal({host,marker,button,notice,tool,names,joints,read,enabled:canDrag,
            busy,submit,signal,text,limits:jointLimits,cancelFree,recoverDraft});
        const cancel=()=>{cancelFree();gimbal?.cancel();};
        const step=()=>drag?dragStep():gimbal?.step();
        signal.addEventListener('abort',()=>{
            cancel();
            marker.onpointerdown=marker.onpointermove=marker.onpointerup=null;
            marker.onpointercancel=marker.onlostpointercapture=null;
        },{once:true});
        return {step,start,cancel,enabled:canDrag,draw:gimbal?.draw};
    }
    function toolbar(preview, trigger, dock, expanded) {
        const decorate = (node, glyph, title, label='') => {
            if (!node) return;
            if (node.title !== title) {
                node.title = title;
                node.setAttribute('aria-label',title);
            }
            if (node.dataset.glyph === glyph && node.textContent === label) return;
            node.dataset.glyph = glyph;
            node.innerHTML = sym(glyph) + (label ? '<span>'+label+'</span>' : '');
        };
        if(trigger) {
            trigger.classList.add('ref-toggle');
            decorate(trigger, dock === 'bottom' ? 'panel-bottom' : 'panel-right',preview.open?text('收起模型','Hide model'):text('显示模型','Show model'),text('模型对照','Model reference'));
        }
        const lookup = name => preview.querySelector('[data-layout-action="'+name+'"]');
        const change = lookup('dock');
        if (change) {
            const title = change.disabled
                ? text('空间不足，模型暂时停靠在下方，窗口加宽后会恢复原布局','Docked below at this width. The chosen layout returns when space allows')
                : dock === 'bottom' ? text('停靠到右侧','Dock on the right') : text('停靠到下方','Dock below');
            decorate(change,dock === 'bottom'?'panel-right':'panel-bottom',title);
        }
        decorate(lookup('model-focus'),expanded?'minimize':'maximize',expanded?text('还原','Restore'):text('放大','Expand'));
        decorate(lookup('preview-close'),'x',text('收起模型对照','Hide model reference'));
    }
    function attach(view,host) {
        const data=state.modelData;
        const names=data?.native?.config?.joint_names, tool=data?.native?.config?.tool_frame;
        const preview=host.closest('[data-workspace-preview]');
        const selection=stationSelection;
        if(!preview || (selection&&!activeStation()?.standalone) || !names?.length || !valid(data.native.state.positions,names.length)) return;
        const camera=preview.querySelector('.studio-workspace-preview');
        const body=preview.querySelector('.workspace-preview-body');
        if(!camera||!body)return;
        // Leave task-specific camera and playback controls in their original slot
        const teaching=!!preview.querySelector('.teach-view-tools');
        const config={...state.config}, identity=state.info?.fingerprint, epoch=state.workbenchEpoch;
        const controller=new AbortController(), {signal}=controller;
        const layerNames = {
            visual:text('外观','Visuals'), collision:text('碰撞网格','Collision'), jointAxes:text('关节轴','Joint axes'),
            linkFrames:text('连杆坐标系','Link frames'), com:text('质心','Center of mass'), inertia:text('惯性椭球','Inertia')
        };
        const views = {isometric:text('透视图','Isometric'),front:text('正视图','Front'),right:text('右视图','Right'),left:text('左视图','Left'),top:text('俯视图','Top'),bottom:text('仰视图','Bottom'),back:text('背视图','Back')};
        const button=(key,glyph,title,label='',cls='')=>`<button type="button" class="${cls}" data-motion="press" data-ref="${key}" title="${esc(title)}" aria-label="${esc(title)}">${glyph?sym(glyph):''}${label}</button>`;
        const overlay=document.createElement('div');
        overlay.className='ref-overlay';
        overlay.innerHTML = (teaching?'':`<div id="refCamera">
            ${button('view','box',text('观察方向','Camera'),'<span>'+views.isometric+'</span>'+sym('chevron-down'))}
            ${button('fit','scan',text('适应视图','Fit model'))}
            ${button('layers','layers',text('图层','Layers'))}
            ${gimbalButton()}
            <div class="studio-popover ref-menu" data-menu="view" popover>${Object.entries(views).map(([k,v])=>button('cam-'+k,'',v,v)).join('')}</div>
            <div class="studio-popover ref-menu" data-menu="layers" popover>${Object.entries(layerNames).map(([k,v])=>`<label><input data-ref-layer="${k}" type="checkbox" ${view.layers[k]?'checked':''}>${v}</label>`).join('')}</div>
        </div>`)+`<svg class="ref-gizmo" viewBox="0 0 60 60" aria-hidden="true">
            ${['#ee465d','#18b97e','#3e82f6'].map((color,i)=>`<g fill="${color}"><line x1="30" y1="30" stroke="${color}" stroke-width="2"/><circle r="8"/><circle r="3"/><text fill="white">${'XYZ'[i]}</text></g>`).join('')}
        </svg><div class="ref-marker" hidden><span>TCP</span></div>
            <div class="ref-warning" role="status" hidden>${text('已到可预览范围，请往回拖','Joint range reached, drag back to retry')}</div>
            <div class="ref-selected" hidden></div><div id="refDevice">${esc(config.profile||data.model.robot_name)}</div>`;
        host.append(overlay);
        const axes=[...overlay.querySelectorAll('.ref-gizmo > g')];
        view.renderer.setClearAlpha(0);
        view.grid.scale.setScalar(.5);
        const panel=document.createElement('section');
        panel.id='refLower';
        panel.innerHTML=`<div class="ref-meta"><span id="refText"></span>
            ${button('pin','pin',text('固定当前姿态为叠影','Pin current pose'),text('固定参考','Pin pose'),'pin-control')}</div>
            <div class="ref-axes" data-studio-switch-group>${names.map((name,i)=>`<button type="button" data-motion="press" data-ref-axis="${i}" title="${esc(name)}"><b>J${i+1}</b><output></output></button>`).join('')}</div>
            <div class="ref-coordinate"><span>TCP</span>${['X','Y','Z'].map(v=>'<span><b>'+v+'</b><output></output></span>').join('')}<small>mm</small></div>
            <div class="ref-editor"><div><label for="refRange" id="refLabel"></label><label class="ref-value"><input id="refAngle" aria-labelledby="refLabel" type="number" step="any"><small></small></label></div><input id="refRange" type="range" step="0.01"></div>
            <button type="button" id="refLegends" data-ref="ghost" data-motion="press" hidden><span></span><output></output></button>
            <div class="ref-buttons">${button('poses','bookmark',text('当前机械臂的姿态库','Poses for this robot'),text('姿态库','Poses'),'button')}
            ${button('reset','undo-2',text('放弃试调','Discard changes'),text('还原','Reset'))}
            ${button('apply','check',text('仅应用于模型预览','Use in the model preview only'),text('应用姿态','Apply pose'),'button primary')}</div>
            <div id="ref-library" class="ref-library" hidden></div>`;
        body.append(panel);
        const get=selector=>panel.querySelector(selector);
        const range=get('#refRange'), input=get('#refAngle'), pin=get('[data-ref="pin"]');
        const axisBtns=[...panel.querySelectorAll('[data-ref-axis]')];
        const xyz=[...panel.querySelectorAll('.ref-coordinate output')];
        const marker=overlay.querySelector('.ref-marker'), selected=overlay.querySelector('.ref-selected');
        const joints=names.map(name=>data.model.joints.find(j=>j.name===name));
        const conversions=names.map(name=>jointDisplaySpec(name));
        let index=state.page==='profile_setup'?names.indexOf(state.studioContextJoint):-1;
        if(state.page==='workbench'&&state.workbenchTab==='control'){
            index=names.indexOf((state.telemetry?.joint_names||names)[state.workbenchFineJoint]);
        }
        let pose=data.native, draft=null, history=false, frozen=null, showGhost=true, loading=false, pending=null, version=0;
        const control=state.page==='workbench'&&state.workbenchTab==='control';
        const matches=()=>view.container===host && overlay.isConnected && panel.isConnected && state.modelData===data &&
            control===(state.page==='workbench'&&state.workbenchTab==='control') &&
            state.workbenchEpoch===epoch && state.info?.fingerprint===identity && stationSelection===selection;
        const project=control?view.createTargetProjector(data):null;
        let target=null,stepFrame=0;
        const onTarget=()=>control&&state.page==='workbench'&&state.workbenchTab==='control'&&workbenchConnected();
        const targetReady=()=>onTarget()&&workbenchTargetFeedbackReady()&&!workbenchTargetProblem({previewOnly:true})&&
            names.length===state.telemetry.joint_names.length&&
            names.every((name,i)=>state.telemetry.joint_names[i]===name);
        const targetEditable=()=>target&&targetReady()&&!state.motionSubmitting&&state.pendingMotionId==null&&
            !state.blockingBusy&&!view.paused&&target.state.positions.every((v,i)=>v===state.workbenchTargets[i]);
        const editable=()=>!profileSelectionLocked()&&!workbenchConnected()&&!history&&!teaching&&!usesStationPreview();
        const assign=(node,v)=>{if(node.textContent!==v)node.textContent=v;};
        const render=()=>{
            const q=target?.state.positions||draft||pose.state.positions;
            const chosen=Math.max(0,index), {unit,factor}=conversions[chosen];
            const p=point(target||pose,tool);
            const measured=workbenchConnected(), stale=measured&&!telemetryFresh(state.telemetry,500);
            const targetTitle=target&&workbenchTargetProblem()
                ?text('目标草稿 · 仅预览','Target draft · preview only'):text('目标草稿','Target draft');
            assign(get('#refText'),history?text('历史采样','History'):draft?text('试调中 · 仅预览','Preview draft'):
                stale?text('反馈已过期','Feedback expired'):target?targetTitle:
                measured?text('实测姿态','Measured pose'):text('当前姿态','Current pose'));
            const draggable=canDrag();
            marker.classList.toggle('is-draggable',!!draggable);
            marker.title=!draggable?'':target
                ?text('拖动 TCP 预览目标，点击「移动到目标」后才执行','Drag TCP to edit the target draft, Move sends the command')
                :text('拖动试调 TCP 位置，不锁定朝向，仅用于离线预览','Drag TCP in the offline preview, orientation is unconstrained');
            const setPin=!!frozen;
            if(pin.getAttribute('aria-pressed')!==String(setPin)) {
                pin.setAttribute('aria-pressed',String(setPin));
                pin.title=setPin?text('解除参考','Unpin pose'):text('固定参考','Pin pose');
                pin.setAttribute('aria-label',pin.title);
                pin.innerHTML=sym(setPin?'pin-off':'pin')+pin.title;
            }
            pin.disabled=(!p||loading||stale)&&!setPin;
            axisBtns.forEach((btn,i)=>{
                if(btn.getAttribute('aria-pressed')!==String(i===chosen))btn.setAttribute('aria-pressed',String(i===chosen));
                const spec=conversions[i];
                assign(btn.lastElementChild,(q[i]*spec.factor).toFixed(1)+spec.unit);
            });
            const bounds=joints[chosen]?.limit;
            const bounded=Number.isFinite(bounds?.lower)&&Number.isFinite(bounds?.upper)&&bounds.lower<bounds.upper;
            const center=q[chosen]*factor, span=unit==='mm'?500:180;
            range.min=input.min=bounded?bounds.lower*factor:Math.min(-span,center);
            range.max=input.max=bounded?bounds.upper*factor:Math.max(span,center);
            range.value=center;
            const percent=v=>Math.max(0,Math.min(100,(v-range.min)/(range.max-range.min)*100))+'%';
            range.style.setProperty('--start',percent(Math.min(center,0)));
            range.style.setProperty('--end',percent(Math.max(center,0)));
            if(document.activeElement!==input) input.value=center.toFixed(2);
            assign(get('#refLabel'),'J'+(chosen+1)+'　'+names[chosen]);
            assign(get('.ref-value small'),unit);
            get('.ref-editor').hidden=get('.ref-buttons').hidden=!editable();
            get('[data-ref="reset"]').disabled=!draft;
            get('[data-ref="apply"]').disabled=!draft||loading;
            const origin=point(frozen,tool), legend=get('#refLegends');
            legend.hidden=!valid(origin,3)||!valid(p,3);
            if(!legend.hidden){
                if(legend.getAttribute('aria-pressed')!==String(showGhost)){
                    legend.setAttribute('aria-pressed',String(showGhost));
                    legend.firstChild.innerHTML=sym(showGhost?'eye':'eye-off');
                    legend.title=showGhost?text('隐藏参考叠影','Hide overlay'):text('显示参考叠影','Show overlay');
                }
                assign(legend.lastChild,text('固定参考','Pinned pose')+' · Δ '+(Math.hypot(...p.map((value,i)=>value-origin[i]))*1000).toFixed(1)+' mm');
            }
        };
        const select=(name,notify=false)=>{
            const i=names.indexOf(name);
            if(!matches()||i<0)return;
            index=i;
            view.select(name);
            render();
            if(notify)document.dispatchEvent(new CustomEvent('studio-reference-joint',{detail:{name,index}}));
        };
        function locate(el,coords){
            const screen=coords&&view.projectReference(coords);
            el.hidden=!screen;
            if(screen){el.style.left=screen[0]+'%';el.style.top=screen[1]+'%';}
        }
        function draw(){
            // Project the frame that was just drawn, even while a new profile
            // fingerprint invalidates pending pose requests for this canvas
            if(signal.aborted || view.container!==host || !overlay.isConnected)return;
            const rotation=view.camera.matrixWorldInverse.elements;
            axes.forEach((group,i)=>{
                const x=rotation[i*4]*20, y=-rotation[i*4+1]*20;
                const [line,end,base,label]=group.children;
                line.setAttribute('x2',30+x);line.setAttribute('y2',30+y);
                end.setAttribute('cx',30+x);end.setAttribute('cy',30+y);
                base.setAttribute('cx',30-x);base.setAttribute('cy',30-y);
                label.setAttribute('x',30+x);label.setAttribute('y',30+y);
            });
            const position=point(target,tool)||view.poseFrames?.get(tool)?.position;
            locate(marker,position);
            tcpDrag.draw?.();
            xyz.forEach((target,i)=>assign(target,valid(position,3)?(position[i]*1000).toFixed(1):'—'));
            if(!marker.hidden){
                marker.classList.toggle('ref-flip',(1 - parseFloat(marker.style.left)/100)*host.clientWidth<96);
                marker.classList.toggle('ref-up',(1 - parseFloat(marker.style.top)/100)*host.clientHeight<87);
            }
            const joint=joints[index];
            locate(selected,joint && (point(target,joint.child)||view.poseFrames?.get(joint.child)?.position));
            if(!selected.hidden)assign(selected,'J'+(index+1));
        }
        function paint(native){
            pose=native;
            view.updatePose(native);
            render();
            window.dispatchEvent(new CustomEvent('studio-reference-pose',{detail:native}));
        }
        function cancel(){
            version++;draft=pending=null;history=false;tcpDrag.cancel();
        }
        function sync(){
            if(!matches())return false;
            if(history)return true;
            if(draft&&!editable()){cancel();paint(data.native);}
            if(draft)return true;
            if(workbenchConnected()){
                const sample=state.telemetry;
                const positions=sample?.joint?.pos;
                if(target&&!targetReady())previewTarget(null);
                if(telemetryFresh(sample,500)&&valid(positions,names.length)&&
                   names.every((name,i)=>sample.joint_names?.[i]===name))
                    pose={state:{positions,frames:sample.frames?.length?sample.frames:[]}};
                render();
            }
            return false;
        }
        // Coalesce slider and chart events while a read-only Core request is in flight
        async function refresh(q) {
            pending={positions:q.slice(),id:++version};
            window.dispatchEvent(new Event('studio-reference-pending'));
            if(loading)return;
            loading=true;
            render();
            while(pending&&matches()){
                const {positions,id}=pending;
                pending=null;
                try{
                    const native=await api.request('model_preview',{config,positions});
                    if(!matches()||id!==version)continue;
                    if(!history&&!editable()){cancel();sync();continue;}
                    if(native.config?.urdf_fingerprint!==data.native.config.urdf_fingerprint||
                        native.config?.tool_frame!==tool||JSON.stringify(native.config?.joint_names)!==JSON.stringify(names))
                        throw Error(text('模型已更改，请重新加载','Model changed, reload it'));
                    paint(native);
                    if(!pending)tcpDrag.step();
                }catch(error){
                    if(!matches()||id!==version)continue;
                    cancel();paint(data.native);toast(error,true);
                }
            }
            loading=false;
            if(matches())render();
        }
        function change(q){
            if(!editable()||!matches()||!valid(q,names.length))return;
            tcpDrag.cancel();draft=q.slice();render();refresh(q);
        }
        function edit(value) {
            if(!editable()||!Number.isFinite(value)){render();return;}
            if(index<0)select(names[0],true);
            const q=(draft||pose.state.positions).slice();
            q[index]=Math.min(+range.max,Math.max(+range.min,value))/conversions[index].factor;
            change(q);
        }
        function observe(q){
            const chart=state.page==='studio_directory'&&state.studioDirectory==='curves'&&!workbenchConnected();
            if(!matches()||!(chart||state.page==='workbench'&&state.workbenchTab==='monitor'))return;
            if(!valid(q,names.length)){
                if(history){cancel();paint(data.native);updateWorkbenchModel();}
                return;
            }
            tcpDrag.cancel();history=true;draft=null;refresh(q);
        }
        // Keep the target separate from both the measured mesh and offline edits.
        // Only the asynchronous Core response can mark a target ready for Move.
        function previewTarget(q){
            if(!project||!matches())return false;
            if(!valid(q,names.length)||!targetReady()){
                if(target){
                    target=null;
                    view.referenceDisplay.targetKey=null;
                    tcpDrag.cancel();
                    view.setGhostPose(null);
                    render();
                }
                return false;
            }
            target=project(q);
            view.setGhostPose(target);
            render();
            return true;
        }
        const tcpDrag=bindTcpDrag({
            view,host,marker,button:overlay.querySelector('[data-tcp-gimbal]'),notice:overlay.querySelector('.ref-warning'),names,joints,tool,signal,
            read:()=>target||pose,enabled:()=>matches()&&(onTarget()?targetEditable():editable()),busy:()=>loading||!!stepFrame,
            submit:q=>{
                if(!onTarget()){draft=q;refresh(q);return;}
                state.workbenchTargets=q;
                markWorkbenchTargetEdited();
                stepFrame=requestAnimationFrame(()=>{
                    stepFrame=0;
                    if(matches()&&targetEditable()&&state.workbenchTargets===q)tcpDrag.step();
                    else tcpDrag.cancel();
                });
            }
        });
        const canDrag=tcpDrag.enabled;
        const poses=get('[data-ref="poses"]');
        poses.setAttribute('aria-controls','ref-library');
        poses.setAttribute('aria-expanded','false');
        function library(){
            const list=get('.ref-library');
            if(!list.hidden){
                if(window.serialArmStudio.togglePanel(poses,list))list.querySelector('input').focus();
                return;
            }
            function rebuild(){
                const library=window.workbenchModel.poses(data.native.config);
                list.innerHTML=`<div><input maxlength="40" aria-label="${text('姿态名称','Pose name')}" placeholder="${text('姿态名称','Pose name')}"><button type="button" class="button">${text('保存姿态','Save pose')}</button></div>`;
                const save=list.querySelector('button');
                save.onclick=async()=>{
                    const name=list.querySelector('input').value.trim();
                    if(!name||!editable()||!matches())return;
                    save.disabled=true;
                    try {
                        if(await window.workbenchModel.savePose(library,{name,q:(draft||pose.state.positions).slice()})&&matches())rebuild();
                    } catch(error){toast(error,true);}
                    finally { save.disabled=false; }
                };
                for(const [i,item] of library.items.entries()){
                    const row=document.createElement('div');
                    row.innerHTML='<button type="button">'+esc(item.name)+'</button>'+button('remove','x',text('删除姿态','Delete pose'),'','button danger icon');
                    row.firstChild.onclick=()=>{window.serialArmStudio.togglePanel(poses,list,false);change(item.q);};
                    window.workbenchModel.bindPoseActions(row.firstChild,data.native.config,i,item,next=>{
                        const pending=list.querySelector('input').value;
                        rebuild();
                        const input=list.querySelector('input');
                        input.value=pending;
                        (next<0?input:list.children[next+1].firstChild).focus();
                    },row.lastChild);
                    list.append(row);
                }
            }
            rebuild();
            window.serialArmStudio.togglePanel(poses,list,true);
            list.querySelector('input').focus();
        }
        panel.addEventListener('click',event=>{
            const axis=event.target.closest('[data-ref-axis]');
            if(axis)return select(names[+axis.dataset.refAxis],true);
            switch(event.target.closest('[data-ref]')?.dataset.ref){
                case 'pin':
                    frozen=frozen?null:(target||pose);
                    showGhost=true;
                    view.pinReference(frozen?.state.frames);render();break;
                case 'ghost':
                    if(!frozen)return;
                    showGhost=!showGhost;
                    view.pinReference(showGhost?frozen.state.frames:null);render();break;
                case 'reset':cancel();paint(data.native);break;
                case 'apply':
                    if(!draft||loading||!matches()||!editable())return;
                    data.native=pose;state.modelPositions=pose.state.positions.slice();cancel();render();break;
                case 'poses':library();break;
            }
        });
        range.oninput=()=>edit(range.valueAsNumber);
        input.onchange=()=>edit(input.valueAsNumber);
        input.onblur=render;
        input.onkeydown=e=>{
            if(e.key==='Enter')input.blur();
            if(e.key==='Escape'){e.preventDefault();input.value=range.value;input.blur();}
        };
        // Keep dropdowns in the top layer, including at minimum dock height.
        for (const menu of overlay.querySelectorAll('[data-menu]')) {
            const trigger=overlay.querySelector('[data-ref="'+menu.dataset.menu+'"]');
            trigger.popoverTargetElement=menu;
            trigger.setAttribute('aria-expanded','false');
            menu.addEventListener('beforetoggle',event=>{
                const open=event.newState==='open';
                trigger.setAttribute('aria-expanded',String(open));
                if(!open)return;
                const r=trigger.getBoundingClientRect();
                const bar=trigger.parentElement.getBoundingClientRect();
                const below=innerHeight-bar.bottom-14, above=bar.top-14;
                const flip=below<245&&above>below;
                menu.style.maxHeight=Math.min(245,flip?above:below)+'px';
                const right=Math.min(innerWidth-12,host.getBoundingClientRect().right-10);
                menu.style.left=Math.max(12,Math.min(r.left,right - 198))+'px';
                menu.style.top=flip?'auto':(bar.bottom+6)+'px';
                menu.style.bottom=flip?(innerHeight-bar.top+6)+'px':'auto';
            });
            window.serialArmStudio.anchorPopover(menu,trigger);
            const dismiss=()=>{if(menu.matches(':popover-open'))menu.hidePopover();};
            window.addEventListener('resize',dismiss,{signal});
            preview.closest('.studio-page-body')?.addEventListener('scroll',dismiss,{signal,passive:true});
        }
        overlay.onclick=event=>{
            const button=event.target.closest('[data-ref]'),key=button?.dataset.ref;
            if(key==='fit'){view.resetView();assign(overlay.querySelector('[data-ref="view"] span'),views.isometric);}
            if(key?.startsWith('cam-')){
                view.setCameraView(key.slice(4));assign(overlay.querySelector('[data-ref="view"] span'),views[key.slice(4)]);
                button.closest('[popover]').hidePopover();
            }
        };
        overlay.onchange=e=>{if(e.target.matches('[data-ref-layer]'))view.setLayers({[e.target.dataset.refLayer]:e.target.checked});};
        let down;
        view.canvas.addEventListener('pointerdown',e=>{down=e.button===0?[e.clientX,e.clientY]:null;},{signal});
        view.canvas.addEventListener('click',e=>{
            if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>4)return;
            const link=view.pickVisibleLink(e.clientX,e.clientY);
            if(link)select(joints.find(j=>j?.child===link)?.name,true);
        },{signal});
        view.canvas.addEventListener('dblclick',()=>view.resetView(),{signal});
        function detach(){
            cancelAnimationFrame(stepFrame);cancel();controller.abort();panel.remove();overlay.remove();
            if(frozen)view.pinReference(null);
            view.renderer.setClearAlpha(1);
            view.grid.scale.setScalar(1);
            if(current===view.referenceDisplay)current=null;
            view.referenceDisplay=null;
        }
        const previewPose=()=>matches()&&!loading&&editable()?pose.state.positions.slice():null;
        current=view.referenceDisplay={matches,select,observe,draw,sync,detach,previewPose,previewTarget,get hasTarget(){return !!target;}};
        // A reused canvas can carry the previous task's link selection
        view.select(names[index]||'');
        render();
        window.workbenchTracks?.restoreSample?.();
    }
    window.serialArmReference={attach,toolbar,bindTcpDrag,gimbalButton,previewPose:()=>current?.previewPose(),select:name=>current?.select(name),observe:q=>current?.observe(q),sync:view=>view?.referenceDisplay?.sync?.()};
})();
