'use strict';

// The template's parameter sheets share the Profile editor's live fields and draft
const workbenchParameters = (() => {
    const sheets = {
        impedance: ['阻抗增益','Impedance gains',['core.control.controller.rigid','core.control.controller.compliant','core.control.controller.drag']],
        response: ['导纳响应','Admittance response',['core.capability.admittance.controller','core.capability.admittance.joint_enabled','core.capability.admittance.validation.velocity_tolerance']],
        actuators: ['执行器映射','Actuator assignments',['hardware.damiao.actuators']],
        offsets: ['方向与偏置','Direction and offsets',['core.calibration.joints']],
        recovery: ['故障恢复','Fault recovery',['core.safety_policy.fault_recovery']],
    };
    const headings = {
        motion:['执行路径','Execution path'], observation:['外力观测','External effort'],
        model:['模型与负载','Model and payload'], hardware:['驱动与总线','Driver and buses'],
        safety:['运动边界','Motion limits'], integration:['上层集成','Integration'],
    };
    function label(key) {
        const heading=sheets[key] || headings[key];
        return heading ? busyText(heading[0],heading[1]) : profileGroupTitle(key);
    }
    const scope = key => sheets[key]?.[2] || key;
    const belongs = (key,item) => sheets[key] ? scope(key).some(path=>item.id===path || item.id.startsWith(path+'.')) : key===item.group;
    function fieldSheet(field) {
        return Object.keys(sheets).find(key=>belongs(key,{id:field})) || profileGroupForField(field);
    }
    function groups(key,compact=false) {
        const categories = [
            [busyText('控制','Control'), ['motion','impedance','response','observation']],
            [busyText('机械臂','Robot'), ['model','hardware','actuators','offsets']],
            [busyText('运行','Operation'), ['safety','recovery','shutdown','integration']],
        ];
        const option = id => `<option value="${id}" ${key===id?'selected':''}>${esc(label(id))}</option>`;
        const entry = id => `<li><button type="button" class="parameter-group ${key===id?'active':''}" ${sheets[id]?'data-profile-sheet':'data-profile-group'}="${id}" ${key===id?'aria-current="page"':''}><span>${esc(label(id))}</span><small data-profile-group-count="${id}"></small></button></li>`;
        if(compact)return `<div class="setup-group-compact">
                <label for="profile-group-select">${busyText('参数分组','Configuration group')}</label>
                <select id="profile-group-select" data-profile-group-select>${categories.map(([name,ids])=>`<optgroup label="${name}">${ids.map(option).join('')}</optgroup>`).join('')}</select>
            </div>`;
        return `<aside class="setup-sidebar">
            <nav class="parameter-groups" aria-label="${busyText('参数分组','Configuration groups')}">${categories.map(([name,ids])=>`<section><h3>${name}</h3><ul class="profile-group-list">${ids.map(entry).join('')}</ul></section>`).join('')}</nav>
        </aside>`;
    }
    function gainColumns(editor) {
        const columns = [];
        for (const [key,title] of [['rigid',busyText('刚性','Rigid')], ['compliant',busyText('柔性','Compliant')], ['drag',busyText('拖拽','Drag')]]) {
            const values = editor.core.control?.controller?.[key];
            for (const term of ['kp','kd']) {
                if (!values?.[term] || (key==='drag' && term==='kp')) continue;
                columns.push({path:['core','control','controller',key,term],label:`${title} ${term==='kp'?'Kp':'Kd'}`});
            }
        }
        return columns;
    }
    function sheet(editor,key) {
        switch (key) {
            case 'impedance': {
                const columns = gainColumns(editor);
                if (!columns.length) return `<p class="hint">${busyText('当前控制链未配置 MIT 阻抗增益','No MIT impedance gains for this chain')}</p>`;
                return `<p class="hint">${busyText('伺服跟踪沿用刚性增益，拖拽模式的 Kp 固定为 0','Servo tracking shares rigid gains, drag uses zero Kp')}</p>${profileJointParametersHtml(editor,columns,'workbench-gains')}`;
            }
            case 'response': return profileAdmittanceHtml(editor);
            case 'actuators':
            case 'offsets': return profileHardwareBody(editor,key);
            case 'recovery': return profileRecoveryFields(editor);
            default: return profileCenterBody(editor,key);
        }
    }
    function aliases(path) {
        const names=state.profileEditor?.joint_names || [];
        const i=names.findIndex(name=>path.includes(name));
        const field=path.join('.');
        const key=Object.keys(sheets).find(id=>belongs(id,{id:field}));
        return [i>=0?`j${i+1} 关节${i+1}`:'', key?label(key):'', profileFieldTitle(path)].join(' ');
    }
    // Keep a single live input per field when switching between all joints and one
    let single = false;
    const widthObserver = new ResizeObserver(entries=>{
        for (const {target} of entries) {
            if (!target.isConnected) continue;
            if (target.matches('.setup-main')) mode(target);
            if (target===profileScrollport() || target.matches('.profile-control-table')) {
                const tables=target.matches('table')?[target]:target.querySelectorAll('.dv-sheet .profile-control-table');
                for (const table of tables) updateTableHeader(table);
            }
        }
        updateProfileEditorViewport();
    });
    function updateTableHeader(target) {
        const frame=target.closest('.dv-sheet');
        // A horizontal scroll container would capture a sticky header
        // Keep horizontal scrolling available whenever it is needed
        const height=target.tHead?.offsetHeight || 0;
        frame.classList.toggle('dv-sticky',height>0 && target.offsetWidth<=frame.clientWidth &&
            profileScrollport().clientHeight>height+165);
        frame.style.setProperty('--axis-header-height',height+'px');
    }
    const rowSelector = '[data-parameter-joint]';
    function selectJoint(name,notify) {
        if (!state.profileEditor?.joint_names.includes(name)) return;
        state.studioContextJoint=name;
        const root=document.querySelector('.profile-center .setup-main');
        if (!root) return;
        for (const row of root.querySelectorAll(rowSelector)) row.classList.toggle('dv-current',row.dataset.parameterJoint===name);
        for (const b of root.querySelectorAll('[data-axis-name]')) {
            const active=b.dataset.axisName===name;
            b.setAttribute('aria-pressed',String(active));
            const strip=b.closest('.dv-axis-strip');
            if(active && strip && strip.scrollWidth>strip.clientWidth) {
                const bounds=strip.getBoundingClientRect(), rect=b.getBoundingClientRect();
                strip.scrollLeft+=Math.min(0,rect.left-bounds.left)+Math.max(0,rect.right-bounds.right);
            }
        }
        if (notify) window.serialArmReference?.select(name);
    }
    document.addEventListener('studio-reference-joint',event=>{
        if (state.page==='profile_setup') selectJoint(event.detail.name,false);
    });
    function mode(root) {
        const compact=root.clientWidth>0 && root.clientWidth<620;
        const active=single||compact;
        root.classList.toggle('dv-single',active);
        root.querySelector('[data-axis-mode="all"]').disabled=compact;
        for(const b of root.querySelectorAll('[data-axis-mode]')) b.setAttribute('aria-pressed',String((b.dataset.axisMode==='single')===active));
    }
    function downloadSettings(config,{core,hardware,profile_entry}) {
        const profile=config.profile || 'Profile';
        const snapshot={profile,chain_id:config.chain_id || 'main',core,hardware,profile_entry};
        const url=URL.createObjectURL(new Blob([JSON.stringify(snapshot,null,2)],{type:'application/json'}));
        const link=document.createElement('a');
        link.download=profile.replace(/[^a-z0-9_一-鿿-]+/gi,'_')+'-settings.json';
        link.href=url;
        link.click();
        setTimeout(()=>URL.revokeObjectURL(url),1000);
    }
    function bind() {
        widthObserver.disconnect();
        const root=document.querySelector('.profile-center .setup-main');
        if (!root) return;
        widthObserver.observe(root);
        widthObserver.observe(profileScrollport());
        $('profile-export-settings').onclick=()=>downloadSettings(state.config,profileSavedValues());
        for(const button of document.querySelectorAll('[data-profile-sheet]')) button.onclick=()=>switchProfileGroup(button.dataset.profileSheet);
        const names=state.profileEditor.joint_names || [];
        const tables=[...root.querySelectorAll('.profile-control-table')].filter(table=>table.tBodies[0]?.rows.length===names.length && names.length);
        const hasModes=tables.some(table=>table.tHead.rows[0].cells.length>=5);
        const controls=root.querySelector('.dv-view-mode');
        controls.hidden=!hasModes;
        controls.querySelectorAll('button').forEach(b=>b.onclick=()=>{
            const next=b.dataset.axisMode==='single';
            if (next===single) return;
            single=next;
            const sheet=[...root.querySelectorAll('.dv-multi')].find(node=>node.getClientRects().length);
            if (!sheet) { mode(root); return; }
            // Keep the original fields mounted while the strip and table
            // trade height. The table remains measurable during clipping.
            const table=sheet.querySelector('table'),strip=sheet.querySelector('.dv-axis-strip');
            window.serialArmStudio.resizeContent(sheet,()=>mode(root),()=>
                table.getBoundingClientRect().height+strip.getBoundingClientRect().height);
        });
        for (const table of tables) {
            widthObserver.observe(table);
            if (table.dataset.axisReady) continue;
            table.dataset.axisReady='true';
            const columns=[...table.tHead.rows[0].cells];
            const frame=table.closest('.table-scroll');
            frame.classList.add('dv-sheet');
            if(table.classList.contains('workbench-gains') && frame.nextElementSibling?.matches('.profile-table-notes')) {
                const notes=frame.nextElementSibling;
                const limits=document.createElement('details');
                limits.className='profile-gain-limits';
                const heading=document.createElement('summary');
                heading.textContent=busyText('查看增益范围','Gain limits');
                notes.replaceWith(limits);
                limits.append(heading,notes);
            }
            if(columns.length>=5) {
                frame.classList.add('dv-multi');
                frame.insertAdjacentHTML('afterbegin',`<div class="dv-axis-strip" role="group" aria-label="${t('joint')}">${names.map((name,i)=>`<button type="button" data-axis-name="${esc(name)}" title="${esc(name)}">J${i+1}</button>`).join('')}</div>`);
            }
            [...table.tBodies[0].rows].forEach((row,i)=>{
                const name=names[i];
                row.dataset.parameterJoint=name;
                row.cells[0].innerHTML=`<button type="button" class="dv-axis-name" data-axis-name="${esc(name)}" title="${esc(name)}"><b>J${i+1}</b><span>${esc(name)}</span></button>`;
                for(const cell of [...row.cells].slice(1)) cell.dataset.axisLabel=[...columns[cell.cellIndex].childNodes].map(n=>n.textContent.trim()).join(' ');
                row.addEventListener('focusin',()=>selectJoint(name,true));
                row.addEventListener('input',()=>{if(state.studioContextJoint!==name)selectJoint(name,true);});
                row.addEventListener('click',event=>{if(!event.target.closest('button') && state.studioContextJoint!==name)selectJoint(name,true);});
            });
            for(const b of frame.querySelectorAll('[data-axis-name]')) b.onclick=()=>selectJoint(b.dataset.axisName,true);
        }
        mode(root);
        selectJoint(names.includes(state.studioContextJoint)?state.studioContextJoint:names[0],false);
    }
    function refresh(changes) {
        const key=canonicalProfileGroup(state.profileGroup);
        for (const node of document.querySelectorAll('[data-profile-group-count]')) node.textContent=changes.filter(item=>belongs(node.dataset.profileGroupCount,item)).length || '';
        const count=document.querySelector('[data-current-group-count]');
        if(count) count.textContent=changes.filter(item=>belongs(key,item)).length || '';
        for (const strip of document.querySelectorAll('.dv-axis-strip')) {
            const rows=strip.nextElementSibling.tBodies[0].rows;
            strip.querySelectorAll(':scope > button[data-axis-name]').forEach((button,i)=>{
                button.classList.toggle('dv-altered',!!rows[i].querySelector('.is-modified'));
                button.classList.toggle('dv-error',!!rows[i].querySelector('.invalid'));
            });
        }
    }
    function reveal(target) {
        const row=target.closest(rowSelector);
        if(row)selectJoint(row.dataset.parameterJoint,true);
    }
    return {downloadSettings,groups,label,sheet,fieldSheet,aliases,scope,bind,refresh,reveal};
})();
