'use strict';

// The model page works exclusively with the current URDF and offline preview
window.workbenchModel = (() => {
    const text = (zh, en) => busyText(zh, en);
    // A library profile with a default chain also has a station scope.
    // Only a standalone device shares the probe's base and camera coordinates.
    const standalone = () => !stationSelection || activeStation()?.standalone === true;
    const tool = (action, glyph, label, content = '') =>
        `<button type="button" data-stage="${action}" aria-label="${esc(label)}" title="${esc(label)}">${glyph ? wbIcon(glyph) : ''}${content}</button>`;
    const views = () => ({
        isometric:text('透视图','Perspective'), front:text('前视图','Front'), back:text('后视图','Back'),
        left:text('左视图','Left'), right:text('右视图','Right'), top:text('俯视图','Top'), bottom:text('仰视图','Bottom')
    });
    function layers() {
        const names = {
            visual:text('外观网格','Visual meshes'), labels:text('关节标识','Joint labels'), jointAxes:text('关节轴','Joint axes'),
            linkFrames:text('连杆坐标系','Link frames'), com:text('质心与总质心','Centers of mass'),
            inertia:text('惯性椭球','Inertial ellipsoids'), collision:text('碰撞网格','Collision meshes')
        };
        return `<div class="model-toolbar" aria-label="${text('模型图层','Model layers')}">${Object.entries(names).map(([key,title]) =>
            `<label><input type="checkbox" role="switch" data-model-layer="${key}" ${state.modelLayers[key]?'checked':''}>${title}</label>`).join('')}</div>`;
    }
    function options() {
        const core = state.modelInertiaSource === 'core';
        const label = text('显示与惯性','Display and inertia');
        return `<details class="model-display-options stage-layers">
            <summary aria-label="${label}" title="${label}">${wbIcon('layers')}</summary>
            <div class="model-display-options-body"><div class="stage-layer-slot"></div>
            <div class="layer-actions"><button id="model-layers-all" class="tree-action">${t('allLayers')}</button><button id="model-layers-none" class="tree-action">${t('noLayers')}</button></div>
            <span class="inertia-source-options" role="group" aria-label="${text('惯性数据来源','Inertia source')}">
                <span>${text('惯性来源','Inertia source')}</span>
                <label><input type="radio" name="model-inertia-source" value="urdf" data-model-inertia-source ${core?'':'checked'}>${text('Link 原始','Link / URDF')}</label>
                <label><input type="radio" name="model-inertia-source" value="core" data-model-inertia-source ${core?'checked':''}>${text('Core 约简','Core reduced')}</label>
            </span>
            <span class="model-legend"><i class="legend-frame"></i>XYZ <i class="legend-axis"></i>Axis <span id="model-com-legend"><i class="${core?'legend-effective':'legend-com'}"></i>${core?'Core COM':'Link COM'}</span><i class="legend-total-com"></i>Total COM</span>
            </div></details>`;
    }
    function objectInfo() {
        const data = state.modelData, link = data?.model.links.find(item=>item.name===state.modelSelection);
        const joint = data?.model.joints.find(item=>item.name===state.modelSelection || item.child===link?.name);
        const row = (label,value) => `<div>${label}<b>${esc(value)}</b></div>`;
        const limit=joint?.limit;
        return `<div class="stage-summary"><div><strong>${esc(state.modelSelection||data?.profile||'—')}</strong><small>URDF</small></div>
            ${link && Number.isFinite(link.inertial?.mass) ? row(text('质量','Mass'),link.inertial.mass.toFixed(4)+' kg') : ''}
            ${joint ? row(text('关节','Joint'),link ? joint.name : joint.type) : row(text('参考系','Frame'),data?.native.config.base_frame||'—')}
            ${Number.isFinite(limit?.lower)&&Number.isFinite(limit?.upper) ? row(text('运动范围','Range'),[limit.lower,limit.upper].map(v=>jointDisplayValue(v,joint.name,'position',1)).join(' ~ ')) : ''}
            </div><details class="stage-details"><summary>${text('详细属性','Detailed properties')}</summary>${modelInspectorHtml()}</details>`;
    }
    // Tie a revision to the loaded model, not the transient native preview frame.
    const libraries=new WeakMap();
    function poseKey({joint_names:names,tool_frame:tool,urdf_fingerprint:urdf},config=state.config) {
        return JSON.stringify([profileWorkspaceIdentity(config),urdf,names,tool]);
    }
    function poseModel({joint_names,tool_frame,urdf_fingerprint}) {
        return {joint_names,tool_frame,urdf_fingerprint};
    }
    async function loadPoses(data,config) {
        const model=poseModel(data.native.config),key=poseKey(model,config);
        const legacyKey='serialarm-preview-poses:'+key;
        const request={config,model};
        // Only this upgrade path touches the old browser store. Import is idempotent
        // and the backend verifies the file before acknowledging the migration.
        let raw;
        try { raw=localStorage.getItem(legacyKey); } catch { /* File storage works without browser storage */ }
        if(raw!=null){
            try {
                const result=await api.request('pose_library',{...request,action:'import',items:JSON.parse(raw)});
                libraries.set(data,{key,...result});
                if(localStorage.getItem(legacyKey)===raw)localStorage.removeItem(legacyKey);
                return;
            } catch(error) {
                toast(text('旧姿态仍保留在本机，重新加载模型可重试迁移','Previous poses kept locally. Reload the model to retry migration')+' · '+error.message,true);
            }
        }
        try {
            const result=await api.request('pose_library',request);
            libraries.set(data,{key,...result});
        } catch(error) { toast(error,true); }
    }
    function poses(config) {
        const key=poseKey(config),library=libraries.get(state.modelData);
        return library?.key===key?library:{key,items:[]};
    }
    async function savePoses(library,items) {
        const data=state.modelData;
        if(profileSelectionLocked()||!data||!library.revision||library!==poses(data.native.config))
            throw new Error(text('姿态库不可写，请重新加载模型','Pose library unavailable. Reload the model'));
        const result=await api.request('pose_library',{config:{...state.config},model:poseModel(data.native.config),
            action:'save',revision:library.revision,items});
        libraries.set(data,{key:library.key,...result});
        return data===state.modelData;
    }
    function savePose(library,item) {
        const others=library.items.filter(p=>p.name!==item.name);
        return savePoses(library,[item,...others].slice(0,Math.max(20,library.items.length)));
    }
    function bindPoseActions(entry,config,index,item,refresh,removeButton) {
        const scope=poseKey(config);
        const rename=text('重命名','Rename'), remove=text('删除姿态','Delete pose');
        function edit(deleting) {
            const dialog=$('confirm-dialog');
            if(!entry.isConnected||dialog.open||profileSelectionLocked())return;
            dialog.innerHTML=`<form>
                <h3>${deleting?remove:text('重命名姿态','Rename pose')}</h3>
                ${deleting?`<p class="pose-delete-name">${esc(item.name)}</p>
                    <p>${text('从姿态库删除后无法恢复，已加入组合的姿态会保留','Deletion is permanent. Existing sequences keep their copies')}</p>`:
                    `<div class="field"><label for="pose-rename">${text('姿态名称','Pose name')}</label>
                    <input id="pose-rename" autocomplete="off" maxlength="40" aria-describedby="pose-error"></div>`}
                <div id="pose-error" role="alert" hidden></div>
                <div class="actions"><button type="button" class="button">${t('cancel')}</button>
                <button type="submit" class="button ${deleting?'danger':'primary'}">${deleting?remove:text('保存名称','Save name')}</button></div>
            </form>`;
            const form=dialog.querySelector('form'),input=form.querySelector('input');
            const error=form.querySelector('[role=alert]'), cancel=form.querySelector('[type=button]');
            cancel.onclick=()=>dialog.close();
            const fail=message=>{
                error.textContent=message;error.hidden=false;
                if(input){input.setAttribute('aria-invalid','true');input.focus();}
            };
            if(input){
                input.value=item.name;
                input.oninput=()=>{error.hidden=true;input.removeAttribute('aria-invalid');};
            }
            form.onsubmit=async event=>{
                event.preventDefault();
                const library=poses(config),name=input?.value.trim(),submit=form.querySelector('[type=submit]');
                if(submit.disabled)return;
                if(profileSelectionLocked()||!entry.isConnected||library.key!==scope||library.items[index]!==item)
                    return fail(text('姿态库已变更，请关闭后重新选择姿态','The library changed. Close and select the pose again'));
                const items=library.items.slice();
                if(deleting)items.splice(index,1);
                else {
                    if(!name)return fail(text('请输入姿态名称','Enter a pose name'));
                    if(items.some((p,i)=>i!==index&&p.name===name))
                        return fail(text('姿态库里已有这个名称，请换一个','This name is in use. Choose another'));
                    items[index]={...item,name};
                }
                submit.disabled=cancel.disabled=true;
                try {
                    if(!await savePoses(library,items))return;
                    if(form.isConnected)dialog.close();
                    if(entry.isConnected)refresh(Math.min(index,items.length-1));
                } catch(error) { fail(error.message); }
                finally { submit.disabled=cancel.disabled=false; }
            };
            showWorkspaceDialog(dialog);
            if(input)input.select();else cancel.focus();
        }
        function openMenu(event) {
            event.preventDefault();
            // Linux dispatches contextmenu on press. The matching release
            // would light-dismiss an auto popover before its first frame.
            if(!(event.buttons&2))return showMenu(event);
            const pending=new AbortController(),options={signal:pending.signal,once:true};
            window.addEventListener('blur',()=>pending.abort(),options);
            document.addEventListener('pointercancel',()=>pending.abort(),options);
            document.addEventListener('pointerup',up=>{
                pending.abort();
                if(up.button===2)showMenu(event);
            },options);
        }
        function showMenu(event) {
            if(!entry.isConnected||entry.disabled||profileSelectionLocked())return;
            entry.focus({preventScroll:true});
            const menu=document.createElement('div');
            menu.className='studio-popover pose-menu';
            menu.popover='auto';menu.setAttribute('role','menu');menu.setAttribute('aria-label',item.name);
            menu.innerHTML=`<button type="button" role="menuitem" class="button">${wbIcon('pencil')}${rename}</button>
                <button type="button" role="menuitem" class="button danger">${icon('trash')}${remove}</button>`;
            const buttons=[...menu.children];
            buttons.forEach((button,i)=>button.onclick=()=>{menu.hidePopover();edit(i===1);});
            menu.onkeydown=e=>{
                if(e.key==='Tab'){menu.hidePopover();return;}
                if(!['ArrowDown','ArrowUp','Home','End'].includes(e.key))return;
                e.preventDefault();
                buttons[e.key==='Home'?0:e.key==='End'?1:Number(document.activeElement===buttons[0])].focus();
            };
            document.body.append(menu);
            window.serialArmStudio.anchorPopover(menu,entry);
            menu.addEventListener('toggle',async e=>{
                if(e.newState==='closed'){
                    await Promise.allSettled(menu.getAnimations().map(a=>a.finished));
                    menu.remove();
                }
            });
            menu.showPopover();
            const rect=entry.getBoundingClientRect(),pointer=event.type==='contextmenu';
            const x=pointer?event.clientX:rect.left,y=pointer?event.clientY:rect.bottom;
            menu.style.left=Math.max(8,Math.min(x,innerWidth-menu.offsetWidth-8))+'px';
            menu.style.top=Math.max(8,y+menu.offsetHeight+8<=innerHeight?y:(pointer?y:rect.top)-menu.offsetHeight)+'px';
            buttons[0].focus({preventScroll:true});
        }
        entry.setAttribute('aria-haspopup','menu');
        entry.oncontextmenu=openMenu;
        entry.onkeydown=e=>{if(e.key==='ContextMenu'||(e.shiftKey&&e.key==='F10'))openMenu(e);};
        if(removeButton)removeButton.onclick=()=>edit(true);
    }
    function previewPending(pending) {
        const shelf=document.querySelector('.stage-shelf');
        if(!shelf)return;
        shelf.setAttribute('aria-busy',String(pending));
        shelf.querySelector('[type=submit]').disabled=pending||profileSelectionLocked();
        for(const slider of document.querySelectorAll('[data-model-joint]')){
            const percent=value=>Math.max(0,Math.min(100,(value-slider.min)/(slider.max-slider.min)*100))+'%';
            slider.style.setProperty('--start',percent(Math.min(0,slider.valueAsNumber)));
            slider.style.setProperty('--end',percent(Math.max(0,slider.valueAsNumber)));
        }
    }
    function applyPreviewPositions(positions){
        const names=state.modelData.native.config.joint_names;
        state.modelPositions=positions.slice();
        positions.forEach((q,i)=>{
            const value=q*jointDisplaySpec(names[i]).factor;
            $('model-joint-range-'+i).value=value;
            $('model-joint-number-'+i).value=value.toFixed(3);
            $('joint-value-'+i).textContent=jointDisplayValue(q,names[i]);
        });
    }
    function bindShelf(grid) {
        const shelf=grid.querySelector('.stage-shelf');
        if(!shelf)return;
        const config=state.modelData.native.config;
        const input=shelf.querySelector('input'), list=shelf.querySelector('.stage-poses');
        const same=(a,b)=>a.length===b.length&&a.every((n,i)=>Math.abs(b[i]-n)<1e-8);
        const populate=()=>{
            const {items}=poses(config);
            list.replaceChildren();
            shelf.querySelector('output').textContent=items.length;
            for(const [index,item] of items.entries()){
                const entry=document.createElement('button');
                entry.type='button';entry.disabled=profileSelectionLocked();
                entry.title=item.name;
                entry.innerHTML=`<small>${String(index+1).padStart(2,'0')}</small><span>${esc(item.name)}</span>`;
                if(/^data:image\/webp;base64,[A-Za-z0-9+/=]+$/.test(item.preview)){
                    const image=document.createElement('img');image.src=item.preview;image.alt='';entry.append(image);
                }
                entry.setAttribute('aria-pressed',String(same(item.q,state.modelPositions)));
                entry.onclick=()=>{
                    if(profileSelectionLocked())return;
                    const fields=[...grid.querySelectorAll('[data-model-joint]')];
                    const values=config.joint_names.map((name,i)=>item.q[i]*jointDisplaySpec(name).factor);
                    if(fields.length!==values.length||values.some((v,i)=>v<+fields[i].min-1e-6||v>+fields[i].max+1e-6)){
                        toast(text('这个姿态超出了当前模型的预览范围','Saved pose is outside the model limits'),true);return;
                    }
                    applyPreviewPositions(item.q);
                    for(const b of list.children)b.setAttribute('aria-pressed',String(b===entry));
                    queuePreview();
                };
                bindPoseActions(entry,config,index,item,next=>{
                    populate();
                    (list.children[next]||input).focus();
                });
                list.append(entry);
            }
            list.hidden=!items.length;
        };
        let saving=false;
        shelf.onsubmit=async event=>{
            event.preventDefault();
            const name=input.value.trim(), q=state.modelPositions.slice();
            if(saving||!name||profileSelectionLocked()||shelf.getAttribute('aria-busy')==='true')return;
            if(!same(q,state.modelData.native.state.positions)||!modelView?.drawable()||modelView.container!==$('model-viewport')){
                toast(text('模型预览完成后才能保存姿态','Wait for the model preview to finish'));return;
            }
            saving=true;
            try {
                const canvas=document.createElement('canvas');
                canvas.width=168;canvas.height=120;
                const scale=Math.min(168/modelView.canvas.width,120/modelView.canvas.height);
                const width=scale*modelView.canvas.width,height=scale*modelView.canvas.height;
                if(!modelView.renderOnce())return;
                canvas.getContext('2d').drawImage(modelView.canvas,(168-width)/2,(120-height)/2,width,height);
                const preview=canvas.toDataURL('image/webp',.86);
                if(!await savePose(poses(config),{name,q,preview})||!shelf.isConnected)return;
                if(input.value.trim()===name)input.value='';
                populate();
            } catch(error){toast(error,true);}
            finally { saving=false; }
        };
        grid.addEventListener('input',event=>{
            if(event.target.matches('[data-model-number],[data-model-joint]'))list.querySelector('[aria-pressed=true]')?.setAttribute('aria-pressed','false');
        });
        $('model-zero')?.addEventListener('click',()=>list.querySelector('[aria-pressed=true]')?.setAttribute('aria-pressed','false'));
        populate();
        previewPending(false);
    }
    function html(empty, action) {
        const data=state.modelData, spec=data?.native.config;
        const name=stationTargetLabel() || state.config.profile || '—';
        const chain=spec ? esc(spec.base_frame)+wbIcon('arrow-right')+esc(spec.tool_frame) : '';
        const labels=views();
        const axes=['X','Y','Z'].map((axis,i)=>`<g><line x1="31" y1="31"></line><circle r="3"></circle><circle r="9"></circle><text dy=".35em">${axis}</text></g>`).join('');
        return `<section class="model-review">
        <div class="model-workspace">
            <aside class="model-tree" aria-label="${text('模型对象','Model objects')}"><div class="stage-parts">${modelTreeHtml()}</div></aside>
            <section class="model-center"><div class="stage-surface">
                <div id="model-viewport">${empty}</div>
                <div class="stage-identity">
                    <strong title="${esc(name)}">${esc(name)}</strong>
                    ${spec?`<small>${spec.joint_names.length} DOF</small><div>${chain}</div>`:''}
                </div>
                <div class="model-tools stage-float">
                    <details class="stage-views"><summary>${wbIcon('box')}<span>${labels.isometric}</span>${wbIcon('chevron-down')}</summary>
                    <div>${Object.entries(labels).map(([key,label])=>tool('view-'+key,'',label,label)).join('')}</div></details>
                    ${options()}${stationTreeHtml()}
                    ${tool('focus','maximize',text('专注视图','Focus view'))}
                </div>
                <div class="stage-edit stage-float">
                    ${tool('rotate','rotate-3d',text('旋转视角','Orbit'))}
                    ${tool('pan','hand',text('平移视图','Pan'))}
                    ${spec&&standalone()?tool('tcp','',text('拖动画布调整 TCP，仅预览','Drag anywhere to adjust TCP in preview'),'TCP'):''}
                    ${spec&&standalone()?window.serialArmReference.gimbalButton():''}
                    ${spec?tool('joints','sliders-horizontal',text('调整关节角度','Adjust joints')):''}
                    ${tool('fit','scan',text('适应视图','Fit model'))}
                    ${tool('camera','camera',text('导出模型图片','Save model image'))}
                </div>
                <svg class="stage-axis" viewBox="0 0 62 62" aria-hidden="true">${axes}</svg>
                <div class="stage-point" hidden><span>TCP</span></div>
                <div class="ref-warning" role="status" hidden>${text('已到预览边界，请往回拖','Preview limit reached, drag back to continue')}</div>
                <div class="stage-coordinates stage-float" title="${text('基座坐标系','Base frame')}">
                    ${wbIcon('crosshair')}<b>TCP</b>
                    ${['X','Y','Z'].map(axis=>`<span>${axis}<output>—</output></span>`).join('')}<small>mm</small>
                </div>
                <div class="stage-zoom stage-float">${tool('out','minus',text('缩小','Zoom out'))}${tool('reset','',text('重置缩放','Reset zoom'),'100%')}${tool('in','plus',text('放大','Zoom in'))}</div>
            </div>
            ${spec?`<form class="stage-shelf"><div>
                <strong>${text('姿态库','Pose library')}</strong><output></output>
                <input maxlength="40" required aria-label="${text('姿态名称','Pose name')}" placeholder="${text('姿态名称','Pose name')}">
                <button type="submit" class="button" ${profileSelectionLocked()?'disabled':''}>${wbIcon('bookmark-plus')}${text('保存姿态','Save pose')}</button>
            </div><div class="stage-poses"></div></form>`:''}
            </section>
            <aside class="model-inspector" aria-label="${text('检视器','Inspector')}">
                ${tool('dismiss','x',text('关闭检视器','Close inspector'))}
                <div class="stage-structure">
                    <header><strong>${text('模型结构','Model structure')}</strong>
                        <button id="model-show-all" title="${t('showAllObjects')}">${wbIcon('eye')}${text('全部显示','Show all')}</button>
                        <button id="model-hide-all" title="${t('hideAllObjects')}" aria-label="${t('hideAllObjects')}">${wbIcon('eye-off')}</button></header>
                    <div class="stage-body">
                        <div class="stage-tree-slot"></div>
                        <div class="stage-object">${objectInfo()}</div>
                        <div class="stage-inspector-slot">${layers()}</div>
                        <div class="stage-reload">${action}</div>
                    </div>
                </div>
                <details class="joint-preview model-pose-controls" id="model-pose-preview">
                    <summary class="joint-preview-head">${wbIcon('sliders-horizontal')}<b>${text('调整关节','Adjust joints')}</b></summary>
                    <div class="model-pose-body"><p class="hint">${text('仅用于模型预览','Model preview only')}</p>${modelPoseActions()}<div class="model-pose-joints">${modelJointHtml()}</div></div>
                </details>
            </aside>
        </div></section>`;
    }

    // Move the original controls so selections, keyboard focus and layer states remain shared
    function layout(grid) {
        const tree=grid.querySelector(':scope > .model-tree'), slot=grid.querySelector('.stage-tree-slot');
        if (!slot) return;
        const parts=grid.querySelector('.stage-parts'), detached=grid.dataset.layoutTree==='true';
        const target=detached?tree:slot;
        if (parts.parentElement!==target) target.append(parts);
        slot.classList.toggle('model-tree',!detached);
        for(const [name,glyph] of [['tree','panel-left'],['inspector','panel-right']]){
            const b=grid.querySelector(`[data-layout-action="${name}"]`);
            if(!b||b.querySelector('svg'))continue;
            b.title=b.textContent;b.setAttribute('aria-label',b.title);b.innerHTML=wbIcon(glyph);
        }
    }
    function bind() {
        const grid=document.querySelector('.model-workspace'), panel=$('model-pose-preview');
        if(!grid||!panel)return;
        bindShelf(grid);
        for(const input of grid.querySelectorAll('[data-model-number]')){
            const i=Number(input.dataset.modelNumber);
            const name=state.modelData.native.config.joint_names[i];
            const stage=text('预览','Preview')+' J'+(i+1);
            const nudge=(sign,icon)=>{
                const button=document.createElement('button');
                button.type='button';button.className='stage-step';button.innerHTML=wbIcon(icon);
                button.title=stage+' '+name+' '+(sign>0?'+':'−')+'1'+jointDisplaySpec(name).unit;
                button.setAttribute('aria-label',button.title);
                button.onclick=()=>{
                    input.value=Number(input.value)+sign;
                    input.dispatchEvent(new Event('input',{bubbles:true}));
                    input.dispatchEvent(new Event('change',{bubbles:true}));
                };
                return button;
            };
            input.before(nudge(-1,'minus'));
            input.parentElement.append(nudge(1,'plus'));
            const tag=document.createElement('span');tag.textContent='J'+(i+1);
            tag.className='stage-joint-tag';$('model-joint-label-'+i).prepend(tag);
        }
        const dismiss=grid.querySelector('[data-stage=dismiss]');
        dismiss.onclick=()=>grid.querySelector('[data-layout-action=inspector]')?.click();
        const options=grid.querySelector('.stage-layers');
        const toolbar=grid.querySelector('.model-toolbar');
        // Keep the real controls mounted through a visible, inert exit
        function placeToolbar() {
            if (!options.open && options.dataset.studioDisclosureAnimating) return;
            const slot=grid.querySelector(options.open?'.stage-layer-slot':'.stage-inspector-slot');
            if (slot && toolbar && toolbar.parentElement!==slot) slot.append(toolbar);
        }
        options.addEventListener('studio-disclosure-closed',placeToolbar);
        const summaries=[...grid.querySelectorAll('.model-tools details')];
        for(const item of summaries)item.addEventListener('toggle',()=>{
            if(item.open)for(const other of summaries)if(other!==item)other.open=false;
            if(item===options)placeToolbar();
        });
        grid.addEventListener('click',e=>{
            for(const item of summaries)if(!item.contains(e.target))item.open=false;
        });
        grid.addEventListener('keydown',e=>{
            if(e.key!=='Escape')return;
            const open=summaries.find(item=>item.open);
            if(open){open.open=false;open.querySelector('summary').focus();}
            else if(grid.hasAttribute('data-focus'))grid.querySelector('[data-stage=focus]').click();
            else if(grid.dataset.layoutCompact==='true'&&grid.dataset.layoutInspector==='true')dismiss.click();
        });
        const adjust=grid.querySelector('[data-stage=joints]');
        if(adjust){
            adjust.setAttribute('aria-controls',panel.id);
            adjust.onclick=()=>editPose();
        }
        panel.addEventListener('toggle',()=>{
            panel.querySelector('b').textContent=panel.open?text('返回模型结构','Model structure'):text('调整关节','Adjust joints');
        });
    }
    function attach(view) {
        const host=view.container, grid=host.closest('.model-workspace');
        if(!grid)return;
        const root=host.parentElement, data=state.modelData, cfg=data.native.config, query=selector=>root.querySelector(selector);
        const coords=root.querySelectorAll('.stage-coordinates output'), marker=query('.stage-point');
        const axes=[...root.querySelectorAll('.stage-axis g')];
        const controls=view.controls, camera=view.camera;
        const controller=new AbortController(), {signal}=controller;
        const names=cfg.joint_names, selection=stationSelection, allowTcp=standalone();
        // Keep the probe snapshot authoritative for saved poses. Single-arm
        // inspection can redraw the latest input while a previous request runs.
        const project=allowTcp?view.createTargetProjector(data):null;
        const base=data.native.state.frames.find(frame=>frame.name===cfg.base_frame);
        let prediction=null,stepFrame=0;
        const mounted=()=>!signal.aborted&&stationSelection===selection&&state.page==='model'&&
            state.modelData===data&&modelView===view&&view.container===host&&host.isConnected;
        function predict(q,continuingDrag){
            if(!project||!mounted()||q.length!==names.length||!q.every(Number.isFinite))return false;
            prediction=project(q);
            if(base)prediction.state.frames.push(base);
            view.updatePose(prediction);
            if(continuingDrag&&!stepFrame){
                stepFrame=requestAnimationFrame(()=>{
                    stepFrame=0;
                    if(mounted()&&prediction)tcpDrag.step();
                });
            }
            return true;
        }
        function finishPrediction(){
            prediction=null;
            view.requestRender();
        }
        const tcpDrag=window.serialArmReference.bindTcpDrag({
            view,host,marker,button:query('[data-tcp-gimbal]'),names,tool:cfg.tool_frame,signal,notice:query('.ref-warning'),
            joints:names.map(name=>data.model.joints.find(j=>j.name===name)),
            read:()=>prediction||data.native,
            enabled:()=>allowTcp&&mounted(),
            busy:()=>project?!!stepFrame:previewInFlight||previewDirty||!!previewFrame,
            submit:positions=>{
                applyPreviewPositions(positions);
                grid.querySelector('.stage-poses [aria-pressed=true]')?.setAttribute('aria-pressed','false');
                queuePreview(true);
            }
        });
        const initialDistance=camera.position.distanceTo(controls.target);
        const initialButton=controls.mouseButtons.LEFT;
        const tcpButton=query('[data-stage=tcp]');
        function setTool(action){
            tcpDrag.cancel();
            controls.mouseButtons.LEFT=action==='pan'?controls.mouseButtons.RIGHT:initialButton;
            for (const key of ['rotate','pan','tcp'])
                query('[data-stage='+key+']')?.setAttribute('aria-pressed',String(action===key));
            host.classList.toggle('stage-pan',action==='pan');
            host.classList.toggle('stage-tcp',action==='tcp');
            tcpDrag.draw?.();
            if(action==='tcp'&&!document.querySelector('#model-pose-preview[open]')&&
                !grid.hasAttribute('data-focus')&&grid.dataset.layoutCompact!=='true')editPose();
        }
        setTool('rotate');
        // Let the marker own pointer capture, including an initial press on empty canvas
        view.canvas.addEventListener('pointerdown',event=>{
            if(!host.classList.contains('stage-tcp')||event.button!==0)return;
            event.stopImmediatePropagation();
            if(!marker.hidden)tcpDrag.start(event);
        },{signal,capture:true});
        grid.addEventListener('keydown',event=>{
            if(event.key==='Escape'&&host.classList.contains('stage-tcp'))setTool('rotate');
        },{signal,capture:true});
        const assign=(node,value)=>{if(node.textContent!==value)node.textContent=value;};
        const draw=()=>{
            const m=camera.matrixWorldInverse.elements;
            axes.forEach((group,i)=>{
                const [line,back,dot,label]=group.children,x=m[i*4]*21,y=-m[i*4+1]*21;
                line.setAttribute('x2',31+x);line.setAttribute('y2',31+y);
                for (const [item,sign] of [[back,-1],[dot,1]]) {item.setAttribute('cx',31+sign*x);item.setAttribute('cy',31+sign*y);}
                label.setAttribute('x',31+x);label.setAttribute('y',31+y);
            });
            const point=view.poseFrames?.get(cfg.tool_frame)?.position;
            const pos=point&&view.projectReference(point);
            marker.hidden=!pos;
            const draggable=!!pos&&tcpDrag.enabled();
            marker.classList.toggle('is-draggable',draggable);
            if(tcpButton&&tcpButton.disabled===draggable)tcpButton.disabled=!draggable;
            marker.title=draggable?text('拖动 TCP 试调关节，仅用于离线预览','Drag the TCP to adjust the offline preview'):'';
            if(pos){marker.style.left=pos[0]+'%';marker.style.top=pos[1]+'%';marker.classList.toggle('flip',pos[0]>78);marker.classList.toggle('below',pos[1]<17);}
            tcpDrag.draw?.();
            coords.forEach((node,i)=>assign(node,Number.isFinite(point?.[i])?(point[i]*1000).toFixed(1):'—'));
            assign(query('[data-stage=reset]'),Math.round(initialDistance*100/camera.position.distanceTo(controls.target))+'%');
        };
        const fit=()=>{
            view.resetView({immediate:reducedMotion()});
            assign(query('.stage-views summary span'),views().isometric);
        };
        // Keep the camera target stable and reserve space for the floating tools on narrow stages
        const frameStage=()=>{
            const width=host.clientWidth, height=host.clientHeight;
            if(!width||!height)return;
            const inset=Math.max(24, Math.min(68, (880-width)*.22));
            const scale=Math.min(width/height, Math.max(.56, 1-2*inset/height));
            camera.setViewOffset(width*scale,height*scale,width*(scale-1)/2,height*(scale-1)/2,width,height);
            view.requestRender();
        };
        const bounds=new ResizeObserver(frameStage);
        bounds.observe(host);
        frameStage();
        const gl=view.renderer;
        const save=()=>{
            const canvas=document.createElement('canvas');
            canvas.width=view.canvas.width;canvas.height=view.canvas.height;
            const ctx=canvas.getContext('2d');
            ctx.fillStyle=getComputedStyle(root).getPropertyValue('--sky');ctx.fillRect(0,0,canvas.width,canvas.height);
            view.renderOnce();ctx.drawImage(view.canvas,0,0);
            canvas.toBlob(blob=>{
                if(!blob)return;
                const url=URL.createObjectURL(blob), a=document.createElement('a');
                a.href=url;a.download=state.config.profile.replace(/[^a-z0-9_一-鿿-]+/gi,'_')+'-model.png';a.click();
                setTimeout(()=>URL.revokeObjectURL(url),5000);
            });
        };
        root.addEventListener('click',event=>{
            const button=event.target.closest('[data-stage]');
            if(!button)return;
            const action=button.dataset.stage;
            if(action.startsWith('view-')){
                const key=action.slice(5);
                view.setCameraView(key,null,{immediate:reducedMotion()});
                assign(query('.stage-views summary span'),views()[key]);
                query('.stage-views').open=false;
            }
            if(['rotate','pan','tcp'].includes(action))setTool(action==='tcp'&&host.classList.contains('stage-tcp')?'rotate':action);
            if(action==='fit')fit();
            if(action==='camera')save();
            if(['in','out','reset'].includes(action)){
                const dir=camera.position.clone().sub(controls.target);
                const goal=action==='reset'?initialDistance:dir.length()*(action==='in'?.8:1.25);
                view.smoothZoom.cancel();view.cameraTransition.move(dir,goal,controls.target,reducedMotion());view.requestRender();
            }
            if(action==='focus'){
                const focus=grid.toggleAttribute('data-focus');
                button.setAttribute('aria-pressed',String(focus));
                button.innerHTML=wbIcon(focus?'minimize':'maximize');
                view.resize();
            }
        },{signal});
        let down;
        view.canvas.addEventListener('pointerdown',e=>{down=e.button===0?[e.clientX,e.clientY]:null;},{signal});
        view.canvas.addEventListener('click',e=>{
            if (!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>4)return;
            const name=view.pickVisibleLink(e.clientX,e.clientY);
            const item=name&&grid.querySelector(`[data-model-select="${CSS.escape(name)}"]`);
            if(!item)return;
            if(!item.getClientRects().length&&grid.dataset.layoutInspector==='false'&&!grid.hasAttribute('data-focus'))grid.querySelector('[data-layout-action=inspector]')?.click();
            if(state.modelSelection!==name)item.click();
            item.scrollIntoView({block:'nearest',behavior:'instant'});
        },{signal});
        view.canvas.addEventListener('dblclick',fit,{signal});
        function detach(){
            cancelAnimationFrame(stepFrame);
            bounds.disconnect();camera.clearViewOffset();
            controller.abort();controls.mouseButtons.LEFT=initialButton;
            gl.setClearAlpha(1);
            host.classList.remove('stage-ready','stage-pan','stage-tcp');
            view.referenceDisplay=null;
        }
        view.referenceDisplay={draw,detach,tcpDrag,predict,finishPrediction,
            get predicting(){return !!prediction;}};
        gl.setClearAlpha(0);
        host.classList.add('stage-ready');
    }
    function editPose(){
        const grid=document.querySelector('.model-workspace');
        if(!grid || !$('model-pose-preview'))return;
        if(grid.hasAttribute('data-focus'))grid.querySelector('[data-stage=focus]').click();
        if(grid.dataset.layoutInspector==='false')grid.querySelector('[data-layout-action=inspector]')?.click();
        $('model-pose-preview').open=true;
        $('model-pose-preview').querySelector('.model-pose-body').scrollTop=0;
        $('model-joint-number-0')?.focus({preventScroll:true});
    }
    return {html,layout,objectInfo,bind,attach,loadPoses,poses,savePose,bindPoseActions,editPose,previewPending,applyPreviewPositions};
})();
