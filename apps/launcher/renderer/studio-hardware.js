'use strict';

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
        fields=profileTree(editor.hardware.buses[selected.name],['hardware','buses',selected.name]);
    } else if(selected.kind==='joint'){
        const actuators=profileUsesDamiao(editor) ? editor.hardware?.damiao?.actuators?.[selected.name] : undefined;
        const joint=editor.core?.calibration?.joints?.[selected.name];
        const assignments=actuators ? `<section class="studio-device-fields"><h3>${busyText('执行器地址与类型','Actuator address and type')}</h3>${profileTree(actuators,['hardware','damiao','actuators',selected.name])}</section>` : '';
        fields=assignments+`<section class="studio-device-fields"><h3>${busyText('方向、比例与零位','Direction, ratios and zero offsets')}</h3>${joint?profileTree(joint,['core','calibration','joints',selected.name]):`<p class="hint">${busyText('当前关节尚未配置映射','No mapping is configured for this joint')}</p>`}</section>`;
    } else {
        const driver=structuredClone(editor.hardware || {});
        delete driver.buses;
        if (profileUsesDamiao(editor) && driver.damiao) delete driver.damiao.actuators;
        fields=`<section class="studio-device-fields"><h3>${busyText('硬件驱动','Hardware driver')}</h3><div class="parameter-fields">${profileField(['profile_entry','hardware','plugin'],editor.profile_entry?.hardware?.plugin||'')}</div>${profileHardwareToolsHtml(editor)}${profileTree(driver,['hardware'])}</section>${profileExecutionHtml(editor)}`;
    }
    const fieldTemplate=document.createElement('template');fieldTemplate.innerHTML=fields;
    const scope=[...fieldTemplate.content.querySelectorAll('[data-profile-field]')].map(field=>JSON.parse(field.dataset.profileField).join('.'));
    const content=`<header class="studio-task-heading"><div><h2>${studioPageLabel()}</h2></div><button class="button" data-studio-review-scope="${esc(JSON.stringify(scope))}">${busyText('审阅此对象改动','Review this object')}</button></header><div class="studio-device-layout"><nav class="studio-device-directory" aria-label="${busyText('硬件对象','Hardware objects')}">${objects.map(item=>`<button type="button" class="button ${item.key===selected.key?'selected':''}" data-studio-hardware-object="${esc(item.key)}" aria-pressed="${item.key===selected.key}">${icon(item.kind==='joint'?'geometry':'hardware')}<span>${esc(item.label)}</span></button>`).join('')}</nav><section class="studio-device-editor"><h3 class="studio-device-name">${esc(selected.label)}</h3>${fields}</section></div>`;
    return pageHead(studioPageLabel(),'',workspaceSessionActionHtml())+studioContextWorkspaceHtml(content,'hardware');
}
