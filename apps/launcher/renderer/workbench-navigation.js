'use strict';

// Workbench navigation always resolves through Studio's route and session guards
const workbenchNavigation = (() => {
    const glyphs = {
        library:'boxes', stations:'workflow', description:'plus', lifecycle:'list-checks', profile_setup:'sliders-horizontal',
        models:'box', model:'box', kinematics:'sigma', collision:'scan', geometry:'ruler',
        'geometry:fixed':'scan-line','geometry:repeat':'repeat','geometry:record':'archive',
        'calibration:teaching':'spline','calibration:gravity':'scale','calibration:dynamics':'chart-no-axes-combined',
        'calibration:gravity_consistency':'list-checks', motion:'move-3d','workbench:control':'move-3d',
        'workbench:replay':'spline',resources:'folder',curves:'chart-spline','workbench:tuning':'audio-waveform','calibration:gain':'sliders-horizontal',
        'calibration:gravity_verify':'scale','calibration:response':'activity',parking:'park',
        observation:'activity','workbench:monitor':'activity','calibration:observation':'gauge',events:'list',
        hardware:'cpu','hardware:driver':'cable','hardware:mapping':'workflow',diagnostics:'activity',
        integration:'cable',native:'code',rl:'workflow','run:terminal':'terminal','run:hardware':'network','run:moveit':'waypoints',
        delivery:'download',settings:'settings-2', about:'info'
    };
    const groups = [['library','lifecycle','profile_setup'],['models','motion','observation','hardware','integration']];
    const opened = new Set();
    let entries = [], cursor = -1, identity = '', treeKey = '', lastRoute = '';
    const label = key => key === 'library' ? busyText('机械臂管理','Robot management') : studioPageLabel(key);
    function allowed(key) {
        const csp = studioControlPath()==='CSP';
        return !!studioPages[key] && !(csp ? ['calibration:gain','calibration:gravity_verify'] :
            ['calibration:response','calibration:gravity_consistency']).includes(key);
    }
    const blocked = key => (!state.config.profile && !['library','settings','description','stations','about'].includes(key))
        || studioNavigationLocked(key) || (key==='description' && profileSelectionLocked());
    function children(key) {
        return Object.keys(studioPages).filter(route=>studioPages[route].parent===key && !studioPages[route].direct && allowed(route));
    }
    function titlebar(onboarding) {
        const profile = stationTargetLabel() || state.config.profile || busyText('选择机械臂','Choose robot');
        const tool = (id,text,glyph,extra='') => `<button type="button" id="${id}" class="title-button ${extra}" aria-label="${esc(text)}" title="${esc(text)}">${wbIcon(glyph)}</button>`;
        return `<header class="titlebar" id="bar">
            <div class="brand-mini" id="brand"><img src="brand/workbench.png" alt="" width="31" height="31"><span>SerialArm <b>Studio</b></span></div>
            ${onboarding?'':`<i class="rule"></i><button id="profile-picker-open" class="project-picker-trigger" aria-label="${t('manageProfiles')}" title="${esc(profile)}" aria-haspopup="dialog"><span>${esc(profile)}</span>${wbIcon('chevrons-up-down')}</button>`}
            <div class="title-actions tools">
                ${onboarding?'':`<button type="button" id="command" aria-haspopup="dialog" aria-keyshortcuts="Control+k Meta+k" title="${busyText('搜索功能','Search tools')}">${wbIcon('search')}<span>${busyText('搜索功能','Search tools')}</span><kbd>${navigator.platform.includes('Mac')?'⌘':'Ctrl'} K</kbd></button>
                <i class="rule"></i><button type="button" id="wb-status" popovertarget="wb-session" title="${busyText('连接状态与串口设置','Connection and serial settings')}">
                    <span id="title-connection"></span><span id="wb-runtime"></span><span id="wb-port-name"></span>${wbIcon('chevron-down')}
                </button>
                <button type="button" id="start-workbench">${t('startWorkbench')}</button>
                <button type="button" id="stop-workbench" hidden>${t('stopWorkbench')}</button>`}
                ${tool('theme-quick',t('appearance'),'moon')}${tool('settings-quick',t('settings'),'settings-2')}
                <div class="window-controls">
                    ${tool('win-min',busyText('最小化','Minimize'),'minus')}
                    ${tool('win-max',busyText('最大化或还原','Maximize or restore'),'maximize')}
                    ${tool('win-close',busyText('关闭窗口','Close window'),'x','close')}
                </div>
            </div>
        </header>
        <div popover id="wb-session" class="wb-connection-menu">
            <strong>${esc(profile)}</strong>
            ${onboarding?'':'<div id="wb-port-controls"></div>'}
            <span id="env-pill"></span><span id="session-pill"></span><span id="sidebar-runtime"></span>
        </div>
        <div popover id="wb-siblings" class="wb-menu"></div>
        <dialog id="wb-search" aria-label="${busyText('搜索功能','Search tools')}">
            <label>${wbIcon('search')}<input type="search" id="wb-query" autocomplete="off" placeholder="${busyText('搜索功能或任务','Search tools and tasks')}" aria-controls="wb-results"><kbd>Esc</kbd></label>
            <div id="wb-results"></div>
        </dialog>`;
    }
    function treeItem(key,depth=0) {
        const items=children(key), open=opened.has(key), text=esc(label(key));
        const more=esc(busyText('展开或收起','Toggle')+' '+label(key));
        return `<div class="tree-node ${open?'opened':''}" data-tree-key="${key}" style="--depth:${depth}">
          <div class="tree-line">
            <button class="tree-label nav-item" data-studio-route="${key}" ${depth||key==='library'?'':`data-studio-section="${key}"`} aria-controls="page" title="${text}" ${blocked(key)?'disabled':''}>
              ${depth?'':wbIcon(glyphs[key])}<span>${text}</span>
            </button>
            ${items.length?`<button class="tree-expander" aria-label="${more}" aria-expanded="${open}" aria-controls="tree-${key}">${wbIcon('chevron-right')}</button>`:''}
          </div>
          ${items.length?`<div class="tree-children" id="tree-${key}" ${open?'':'inert'}><div>${items.map(child=>treeItem(child,depth+1)).join('')}</div></div>`:''}
        </div>`;
    }
    function treeBody() {
        const headings = [busyText('设备','Device'),busyText('工作区','Workspaces')];
        return groups.map((items,i)=>`<nav aria-label="${headings[i]}"><div class="group">${headings[i]}</div>${items.map(key=>treeItem(key)).join('')}</nav>`).join('');
    }
    function tree() {
        treeKey = '';
        return `<section id="railbody" class="sidebar-nav-group">${treeBody()}</section>`;
    }
    function expand(node,open) {
        const branch=node.querySelector(':scope > .tree-children');
        if(!branch)return;
        const key=node.dataset.treeKey;
        if(open)opened.add(key);else opened.delete(key);
        node.classList.toggle('opened',open);
        branch.inert=!open;
        const arrow=node.querySelector('.tree-expander');
        arrow.setAttribute('aria-expanded',String(open));
        arrow.setAttribute('aria-label',(open ? busyText('折叠','Collapse') : busyText('展开','Expand'))+' '+label(key));
    }
    function reveal(item) {
        const group=$('railbody');
        if(!group || !item?.isConnected || item.closest('[inert]'))return;
        const box=group.getBoundingClientRect(), row=item.getBoundingClientRect();
        if(!row.height)return;
        const drift=row.top<box.top+6 ? row.top-box.top-6 : Math.max(0,row.bottom-box.bottom+8);
        if(drift)group.scrollTop+=drift;
    }
    function visit(key) {
        if(blocked(key))return;
        state.studioRouteReturn=null;
        return operation(async()=>{
            if(key==='description')return startIntent('description');
            if(key==='settings')return state.page==='settings' ? undefined : openSettings();
            return studioNavigate(key);
        });
    }
    function updateTree(route,parents) {
        const tree=$('railbody');
        if(!tree)return;
        const version=JSON.stringify([state.language,studioControlPath(),identity]);
        if(version!==treeKey){
            treeKey=version;
            tree.innerHTML=treeBody();
        }
        const section=parents[0]||route;
        let selected;
        for(const item of tree.querySelectorAll('[data-tree-key]')){
            const key=item.dataset.treeKey;
            const line=item.firstElementChild,button=line.firstElementChild;
            const current=key===route,ancestor=parents.includes(key);
            if(route!==lastRoute){
                if(ancestor||current)expand(item,true);
                else if(item.parentElement.matches('nav')&&key!==section)expand(item,false);
            }
            if(current)selected=line;
            const highlight=current;
            line.classList.toggle('active',highlight);
            line.classList.toggle('in-path',ancestor);
            button.classList.toggle('active',highlight);
            if(current||ancestor)button.setAttribute('aria-current',current?'page':'location');
            else button.removeAttribute('aria-current');
            button.disabled=blocked(key);
            const arrow=line.querySelector('.tree-expander');
            if(arrow){
                arrow.disabled=button.disabled;
                arrow.setAttribute('aria-disabled',String(arrow.disabled));
                arrow.setAttribute('aria-label',(arrow.getAttribute('aria-expanded')==='true' ? busyText('折叠','Collapse') : busyText('展开','Expand'))+' '+label(key));
            }
            button.onclick=()=>visit(key);
        }
        if(selected&&route!==lastRoute){
            const leaf=selected;
            requestAnimationFrame(()=>{if(route===lastRoute)reveal(leaf);});
            Promise.allSettled(tree.getAnimations({subtree:true}).filter(a=>a.transitionProperty==='grid-template-rows').map(a=>a.finished))
                .then(()=>{if(route===lastRoute)reveal(leaf);});
        }
        lastRoute=route;
    }
    function historyIndex(offset) {
        const current=entries[cursor];
        for(let i=cursor+offset;entries[i];i+=offset){
            const {key,record}=entries[i];
            // Keep path-specific history so switching back makes those tasks reachable again
            if(allowed(key)&&(key!==current.key||record!==current.record))return i;
        }
        return -1;
    }
    function location() {
        const key=studioRouteKey()==='start'?'library':studioRouteKey(), parents=studioAncestors(key);
        const historyButton=(offset,name,title)=>`<button class="history-key" data-history="${offset}" title="${title}" aria-label="${title}" ${historyIndex(offset)>=0?'':'disabled'}>${wbIcon(name)}</button>`;
        return `<span id="arrows">${historyButton(-1,'arrow-left',busyText('后退','Back')+' Alt + ←')}${historyButton(1,'arrow-right',busyText('前进','Forward')+' Alt + →')}</span>
          <i class="rule"></i><span id="crumbpath">${parents.map(p=>studioRouteButton(p,'studio-crumb crumb')+wbIcon('chevron-right')).join('')}
          <button class="current-crumb" aria-current="page" aria-haspopup="true">${esc(label(key))}${wbIcon('chevron-down')}</button></span>`;
    }
    function recent(section) {
        const prior=entries.slice(0,cursor+1).reverse().find(({key})=>studioAncestors(key).includes(section)&&allowed(key)&&!studioPages[key]?.direct);
        if(!prior)return '';
        const text=busyText('继续上次的','Resume ')+label(prior.key);
        return `<button class="wb-resume" data-studio-route="${prior.key}" ${blocked(prior.key)?'disabled':''}>${wbIcon('clock')}${esc(text)}</button>`;
    }
    function sync(){
        if(!$('breadcrumb'))return;
        const key=studioRouteKey()==='start'?'library':studioRouteKey();
        const target=JSON.stringify([profileWorkspaceIdentity(),stationSelection?.stationId,stationSelection?.groupId]);
        if(identity!==target){entries=[];cursor=-1;identity=target;lastRoute='';opened.clear();}
        const record=key==='geometry:record'?state.geometryRecordId:null;
        if(entries[cursor]?.key!==key||entries[cursor]?.record!==record){
            entries.splice(cursor+1);
            entries.push({key,record});
            if(entries.length>64)entries.shift();
            cursor=entries.length-1;
        }
        updateTree(key,studioAncestors(key));
        $('breadcrumb').innerHTML=location();
        const trail=$('crumbpath');
        if(trail)trail.scrollLeft=trail.scrollWidth;
        $('wb-siblings')?.hidePopover();
        $('wb-session')?.hidePopover();
        if(key==='kinematics')drawMatrices(state.modelData?.native);
    }
    async function traverse(offset) {
        const index=historyIndex(offset),item=entries[index];
        if(!item||blocked(item.key)||pendingNavigation)return;
        // The source can redraw while loading, so only move the cursor with the new view
        await studioNavigate(item.key,{record:item.record,prepareView:()=>{
            if(entries[index]===item)cursor=index;
        }});
    }
    function menuItem(key) {
        const context=studioAncestors(key).map(studioPageLabel).join(' › ');
        return `<button type="button" data-jump="${key}" ${blocked(key)?'disabled':''}>${wbIcon(glyphs[key])}<span>${esc(label(key))}</span><small>${esc(context)}</small></button>`;
    }
    function siblings(anchor){
        const menu=$('wb-siblings'),key=studioRouteKey();
        const list=children(key);
        const parent=studioPages[key]?.parent;
        const routes=list.length?list:parent?children(parent):groups.flat().concat('settings');
        menu.innerHTML=routes.map(menuItem).join('');
        const bounds=anchor.getBoundingClientRect();
        menu.style.left=Math.max(8,Math.min(bounds.left,innerWidth-360))+'px';
        menu.style.top=(bounds.bottom+5)+'px';
        window.serialArmStudio.anchorPopover(menu,anchor);
        menu.showPopover();
        menu.querySelector('button:enabled')?.focus();
    }
    function results(){
        const filter=$('wb-query').value.trim().toLocaleLowerCase().split(/\s+/);
        const rows=Object.keys(glyphs).filter(key=>allowed(key)&&!studioPages[key].direct&&
            filter.every(term=>[key,label(key),...studioAncestors(key),...studioAncestors(key).map(studioPageLabel),...studioPages[key].label,...(studioPages[key].aliases||[])].join(' ').toLocaleLowerCase().includes(term)));
        $('wb-results').innerHTML=rows.map(menuItem).join('')||`<p>${busyText('没有匹配的任务','No matching tasks')}</p>`;
        $('wb-results').scrollTop=0;
        highlight(0);
    }
    function highlight(delta){
        const rows=[...$('wb-results').querySelectorAll('button:enabled')];
        const i=Math.max(0,rows.findIndex(el=>el.classList.contains('selected')));
        rows.forEach(el=>el.classList.remove('selected'));
        const hit=rows[(i+delta+rows.length)%rows.length];
        hit?.classList.add('selected');
        hit?.scrollIntoView({block:'nearest'});
    }
    function search(){
        const modal=$('wb-search');
        if(!modal||!$('command')||modal.open)return;
        $('wb-query').value='';
        modal.showModal();
        window.serialArmStudio.enterSurface(modal);
        $('wb-query').focus();
        results();
    }
    function status(ready){
        const value=$('wb-runtime');
        if(!value)return;
        const connected=workbenchConnected(),robot=state.telemetry?.robot_state;
        const starting=state.runtimeStarting||state.connectingWorkbench;
        const simulation=connected&&(state.telemetry?.backend==='mock'||(state.telemetry?.write_enabled??state.info?.write_enabled)===false);
        const label=starting?busyText('连接中','Connecting'):state.session?.state==='stopping'?t('stopping')
            :simulation?busyText('离线模拟','Simulation'):connected?(robot||busyText('已连接','Connected'))
            :active()?t(state.session.state):!ready?t('unavailable'):busyText('离线','Offline');
        if(value.textContent!==label)value.textContent=label;
        value.classList.toggle('fault',robot==='FAULT'&&connected);
        const start=$('start-workbench'),stop=$('stop-workbench');
        const locked=profileSelectionLocked()||!ready;
        const stopping=!!starting||!!state.parkingBusy;
        if(start.hidden!==connected)start.hidden=connected;
        if(stop.hidden===connected)stop.hidden=!connected;
        if(start.disabled!==locked)start.disabled=locked;
        if(stop.disabled!==stopping)stop.disabled=stopping;
        start.title=start.disabled?(!ready?t('unavailable'):busyText('请先结束当前运行会话','End the current session first')):t('startWorkbench');
        stop.title=t('stopWorkbench')+' · '+(stationTargetLabel()||state.config.profile);
    }
    function bindShell(){
        if(!$('command'))return;
        window.serialArmStudio.anchorPopover($('wb-session'),$('wb-status'));
        $('start-workbench').onclick=()=>startWorkbench({requireHardware:!!$('commission-feedback-port')});
        $('stop-workbench').onclick=()=>{ if(workbenchConnected())confirmWorkbenchDisconnect(); };
        $('command').onclick=search;
        $('wb-query').oninput=results;
        $('wb-query').onkeydown=event=>{
            if(event.key==='ArrowDown'||event.key==='ArrowUp'){
                event.preventDefault();highlight(event.key==='ArrowDown'?1:-1);
            } else if(event.key==='Enter'&&!event.isComposing){
                event.preventDefault();$('wb-results').querySelector('.selected')?.click();
            }
        };
        for(const menu of [$('wb-search'),$('wb-siblings')]){
            menu.onclick=event=>{
                const button=event.target.closest('[data-jump]');
                if(!button)return;
                if(menu.open)menu.close();else menu.hidePopover();
                visit(button.dataset.jump);
            };
        }
        $('railbody').onclick=event=>{
            const arrow=event.target.closest('.tree-expander');
            if(arrow){
                const node=arrow.closest('[data-tree-key]'),open=!node.classList.contains('opened');
                if(open && node.parentElement.matches('nav')){
                    for(const peer of $('railbody').querySelectorAll('nav > .tree-node.opened'))if(peer!==node)expand(peer,false);
                }
                expand(node,open);
            }
        };
        $('breadcrumb').onclick=event=>{
            const button=event.target.closest('button');
            if(button?.dataset.studioRoute)visit(button.dataset.studioRoute);
            if(button?.dataset.history)operation(()=>traverse(Number(button.dataset.history)));
            if(button?.classList.contains('current-crumb'))siblings(button);
        };
    }
    document.addEventListener('keydown',event=>{
        if(event.defaultPrevented||!$('command')||event.isComposing||document.querySelector('dialog[open], #operation-overlay:not([hidden]), #model-calibration-overlay:not([hidden])'))return;
        if((event.ctrlKey||event.metaKey)&&event.key.toLowerCase()==='k'){event.preventDefault();search();return;}
        if(!event.altKey||event.target.closest?.('input,select,textarea,[contenteditable],.xterm'))return;
        if(['ArrowLeft','ArrowRight','ArrowUp'].includes(event.key)){
            event.preventDefault();
            if(event.key==='ArrowUp'){const parent=studioAncestors().at(-1);if(parent)visit(parent);}
            else operation(()=>traverse(event.key==='ArrowLeft'?-1:1));
        }
    });
    return {titlebar,tree,sync,recent,bindShell,status,location,children,glyphs};
})();

// Core provides the matrix rows for the same transient pose as the viewport
function markMatrixAxis(index) {
    const mount=document.querySelector('.wb-matrix');
    if(!mount)return;
    mount.dataset.axis=String(index);
    mount.querySelectorAll('[data-matrix-axis]').forEach(node=>{
        const selected=Number(node.dataset.matrixAxis)===index;
        node.classList.toggle('active',selected);
        if(node.tagName==='BUTTON')node.setAttribute('aria-pressed',String(selected));
    });
}
function drawMatrices(native) {
    const mount=document.querySelector('.wb-matrix');
    if(!mount)return;
    const names=native?.config?.joint_names;
    if(!names?.length){
        mount.textContent=busyText('模型数据暂不可用','Model data unavailable');
        return;
    }
    const matrix=(title,matrix,axes,unit)=>{
        const valid=Array.isArray(matrix)&&matrix.length===axes.length&&matrix.every(row=>Array.isArray(row)&&row.length===names.length&&row.every(Number.isFinite));
        const heading=`<h2>${title} <small>${unit}</small></h2>`;
        if(!valid)return `<section class="wb-matrix-item">${heading}<p>${busyText('当前模型未提供此数据','Unavailable for this model')}</p></section>`;
        const labels=names.map((name,i)=>`<th scope="col" data-matrix-axis="${i}"><button data-matrix-axis="${i}" title="${esc(name)}">J${i+1}</button></th>`).join('');
        const rows=matrix.map((row,r)=>`<tr><th scope="row">${esc(axes[r])}</th>${row.map((value,i)=>`<td data-matrix-axis="${i}" title="${value}">${Math.abs(value)<0.00005?'0.0000':value.toFixed(4)}</td>`).join('')}</tr>`).join('');
        return `<section class="wb-matrix-item">${heading}<div><table aria-label="${title}"><thead><tr><th></th>${labels}</tr></thead><tbody>${rows}</tbody></table></div></section>`;
    };
    const data=native.state||{};
    const titles=names.map((_,i)=>'J'+(i+1));
    const scroll=[...mount.querySelectorAll('.wb-matrix-item > div')].map(node=>node.scrollLeft);
    const focus=mount.contains(document.activeElement)?document.activeElement:null;
    const units=names.some(name=>state.modelData?.model?.joints?.find(j=>j.name===name)?.type==='prismatic');
    mount.innerHTML=matrix(busyText('几何雅可比','Geometric Jacobian'),data.tool_jacobian,['v_x','v_y','v_z','ω_x','ω_y','ω_z'],busyText('模型姿态','Model pose')+' · '+esc(native.config.base_frame)+' · '+names.length+' DOF')
        +matrix(busyText('质量矩阵','Mass matrix'),data.mass_matrix,titles,units?'SI':'kg·m²')
        +matrix(busyText('重力项','Gravity vector'),[data.gravity],['g(q)'],units?'N / N·m':'N·m');
    mount.querySelectorAll('.wb-matrix-item > div').forEach((node,i)=>node.scrollLeft=scroll[i]||0);
    mount.onclick=event=>{
        const hit=event.target.closest('[data-matrix-axis]');
        if(!hit)return;
        const index=Number(hit.dataset.matrixAxis);
        markMatrixAxis(index);
        window.serialArmReference?.select(names[index]);
    };
    markMatrixAxis(Number(mount.dataset.axis||0));
    if(focus?.dataset.matrixAxis)mount.querySelector(`button[data-matrix-axis="${focus.dataset.matrixAxis}"]`)?.focus({preventScroll:true});
}
window.addEventListener('studio-reference-pose',event=>drawMatrices(event.detail));
document.addEventListener('studio-reference-joint',event=>markMatrixAxis(event.detail.index));

function workbenchAbout() {
    const versions=window.serialArm.versions || {};
    const rows=[
        [busyText('软件版本','Studio version'),versions.studio],
        ['Electron',versions.electron],['Chromium',versions.chromium],
        [busyText('三维渲染','3D rendering'),graphicsModeLabel(graphicsState.effectiveMode)],
        [busyText('许可证','License'),'GPL-3.0-only']
    ];
    const tools=state.config.profile?['model','workbench:control','resources','curves','integration']:['library','stations','description'];
    return `<section class="wb-about">
        <div><h2>SerialArm Studio</h2>
            <dl>${rows.filter(([,value])=>value).map(([key,value])=>`<div><dt>${key}</dt><dd>${esc(value)}</dd></div>`).join('')}</dl>
            ${studioRouteButton('settings')}
        </div>
        <div><h2>${busyText('常用功能','Quick access')}</h2>
            ${tools.map(key=>`<button data-studio-route="${key}">${wbIcon(workbenchNavigation.glyphs[key])}<span>${esc(studioPageLabel(key))}</span>${wbIcon('arrow-right')}</button>`).join('')}
        </div>
    </section>`;
}
