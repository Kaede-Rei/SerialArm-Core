'use strict';

const studioModelHardwareTools = {
    model: ['model', '检查连杆、坐标系与质量属性', 'Inspect layers, joint limits, and inertia, and preview poses offline'],
    geometry: ['geometry', '标定工具尖端，复核重复到位情况', 'Calibrate the tool tip or test repeat positioning'],
    'geometry:fixed': ['geometry', '以多组姿态接触同一固定点，拟合针尖偏移并独立验证', 'Fit the tip offset from multiple poses at a fixed point, then validate on independent poses'],
    'geometry:repeat': ['workbench', '录制撤离轨迹，检查重复返回触点的表现', 'Record a withdrawal and check repeat returns to contact'],
    'calibration:teaching': ['calibration', '从示教轨迹采集标定数据', 'Record a trajectory for use across calibration tools'],
    'calibration:gravity': ['model', '拟合并比较重力参数', 'Fit, review, and export a gravity model candidate'],
    'calibration:dynamics': ['parameters', '以采样轨迹比较动力学候选模型', 'Identify dynamics from recorded samples and compare candidates'],
    'calibration:gravity_consistency': ['model', '核对 CSP 路径上的重力模型一致性', 'Check gravity model consistency on the CSP path'],
    'hardware:driver': ['hardware', '选择驱动，查看总线和执行路径参数', 'Select a driver and inspect buses and execution settings'],
    'hardware:mapping': ['geometry', '逐关节核对执行器地址、方向、比例与零位', 'Check actuator address, direction, ratios, and zero by joint'],
    diagnostics: ['diagnostics', '检查资源和连接状态，查看当前会话反馈', 'Check resources and connection status, and inspect session feedback'],
};

function studioModelHardwareDirectoryHtml(route, children) {
    if (!['models','geometry','hardware'].includes(route)) return '';
    const routes = children.map(([key]) => key);
    const entry = (key, featured = false) => {
        const [symbol, zh, en] = studioModelHardwareTools[key];
        return `<button type="button" class="studio-directory-link studio-catalog-entry ${featured ? 'studio-catalog-featured' : ''}" data-studio-route="${key}" ${studioNavigationLocked(key) ? 'disabled' : ''}>
            <span class="studio-catalog-icon">${wbIcon(workbenchNavigation.glyphs[key])}</span><span class="studio-catalog-label"><strong>${esc(studioPageLabel(key))}</strong><small>${esc(busyText(zh,en))}</small></span>${wbIcon('arrow-right')}
        </button>`;
    };
    let body;
    if (route === 'models') {
        const tools = routes.filter(key => key.startsWith('calibration:'));
        body = `<div class="studio-catalog-explore"><h2>${busyText('模型检查','Model inspection')}</h2>${entry('model',true)}${entry('geometry')}</div>
            <section class="studio-catalog-workflows"><h2>${busyText('标定与辨识','Calibration and identification')}</h2><div class="studio-catalog-grid">${tools.map(key => entry(key)).join('')}</div></section>`;
    } else {
        body = `<div class="${route === 'hardware' ? 'studio-catalog-grid' : 'studio-catalog-explore'}">${routes.map(key => entry(key)).join('')}</div>`;
    }
    return `<section class="studio-catalog" data-studio-catalog="${route}">${body}</section>`;
}

function studioHardwareObjects(editor) {
    const driver={key:'driver',label:busyText('驱动与执行','Driver & execution'),kind:'driver'};
    if (state.studioHardwareSection==='mapping') {
        const actuators=profileUsesDamiao(editor) ? editor.hardware?.damiao?.actuators : undefined;
        const joints=editor.core?.calibration?.joints;
        const names=new Set([...Object.keys(actuators || {}),...Object.keys(joints || {})]);
        return names.size ? [...names].map(name=>({key:'joint:'+name,label:name,kind:'joint',name})) : [driver];
    }
    return [driver,...Object.keys(editor.hardware?.buses || {}).map(name=>({key:'bus:'+name,label:name,kind:'bus',name}))];
}
function studioHardwarePage() {
    const editor=state.profileEditor;
    if(!editor)return pageHead(studioPageLabel(),'')+`<div class="empty-state">${busyText('参数尚未加载','Parameters are not loaded')}</div>`;
    const objects=studioHardwareObjects(editor),selected=objects.find(item=>item.key===state.studioHardwareObject)||objects[0];
    state.studioHardwareObject=selected.key;
    let fields='';
    if(selected.kind==='bus'){
        fields=`<section class="studio-device-fields"><h3>${busyText('通信参数','Communication settings')}</h3>${profileTree(editor.hardware.buses[selected.name],['hardware','buses',selected.name])}</section>`;
    } else if(selected.kind==='joint'){
        const actuators=profileUsesDamiao(editor) ? editor.hardware?.damiao?.actuators?.[selected.name] : undefined;
        const joint=editor.core?.calibration?.joints?.[selected.name];
        const assignments=actuators ? `<section class="studio-device-fields"><header class="profile-hardware-section-head"><h3>${busyText('执行器地址与类型','Actuator address and type')}</h3>${actuatorIdRadixControlHtml()}</header>${profileTree(actuators,['hardware','damiao','actuators',selected.name])}</section>` : '';
        fields=assignments+`<section class="studio-device-fields"><h3>${busyText('方向、比例与零位','Direction, ratios and zero offsets')}</h3>${joint?profileTree(joint,['core','calibration','joints',selected.name]):`<p class="hint">${busyText('当前关节尚未配置映射','No mapping is configured for this joint')}</p>`}</section>`;
    } else {
        const driver=structuredClone(editor.hardware || {});
        delete driver.buses;
        if (profileUsesDamiao(editor) && driver.damiao) delete driver.damiao.actuators;
        const driverSettings=Object.keys(driver).length ? profileTree(driver,['hardware']) : '';
        const driverField=profileField(['profile_entry','hardware','plugin'],editor.profile_entry?.hardware?.plugin||'');
        fields=`<section class="studio-device-fields">${profileHardwareToolsHtml(editor,driverField)}${driverSettings}</section>${profileExecutionHtml(editor)}`;
    }
    const fieldTemplate=document.createElement('template');fieldTemplate.innerHTML=fields;
    const scope=[...fieldTemplate.content.querySelectorAll('[data-profile-field]')].map(field=>JSON.parse(field.dataset.profileField).join('.'));
    const content=`<div class="studio-device-layout studio-device-workspace"><nav class="studio-device-directory" aria-label="${busyText('硬件对象','Hardware objects')}">${objects.map(item=>`<button type="button" class="button ${item.key===selected.key?'selected':''}" data-studio-hardware-object="${esc(item.key)}" aria-pressed="${item.key===selected.key}">${icon(item.kind==='joint'?'geometry':item.kind==='bus'?'plug':'hardware')}<span>${esc(item.label)}</span></button>`).join('')}</nav><section class="studio-device-editor"><header class="studio-device-current"><h2 class="studio-device-name">${esc(selected.label)}</h2><button class="button" data-studio-review-scope="${esc(JSON.stringify(scope))}">${busyText('审阅此对象改动','Review this object')}</button></header>${fields}</section></div>`;
    return pageHead(studioPageLabel(),'',workspaceSessionActionHtml())+studioContextWorkspaceHtml(content,'hardware');
}
