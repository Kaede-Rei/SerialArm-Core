'use strict';

function studioIntegrationContent(route) {
    if(route==='native'){
        return `<p class="hint">${busyText('C++ 与 Python 使用当前 Core 配置创建机械臂实例','C++ and Python use the linked Core configuration')}</p>
            <div class="studio-native-interfaces"><code>serial_arm::load_robot_profile_core</code><code>serial_arm.RobotSession.from_profile</code></div>${studioDeliveryResources()}`;
    }
    if(route==='delivery'){
        return studioDeliveryResources()+`<div class="workspace-actions">${['geometry-fixed','calibration:gravity','calibration:dynamics','workbench:replay','lifecycle'].map(key=>studioRouteButton(key)).join('')}</div>`;
    }
    return '';
}
function studioIntegrationOverview() {
    const profile=state.config.profile || state.info?.profile || '—';
    return `<div class="studio-integration"><div class="integration-layout">
        <section class="integration-map" aria-labelledby="integration-map-title">
            <h2 id="integration-map-title">${busyText('接入通路','Integration paths')}</h2>
            <div class="integration-profile"><span class="integration-symbol">${icon('robot')}</span>
                <div><small>${busyText('当前机械臂 Profile','Current robot profile')}</small><strong>${esc(profile)}</strong></div>
            </div>
            <div class="integration-lanes">
                <div class="integration-lane">${studioIntegrationNode('terminal')}</div>
                <div class="integration-lane integration-ros-lane">
                    ${studioIntegrationNode('hardware')}
                    <span class="integration-dependency" title="${busyText('MoveIt 依赖 ROS2 接入','MoveIt requires ROS2 integration')}">${busyText('前置','Required')}${icon('arrow')}</span>
                    ${studioIntegrationNode('moveit')}
                </div>
            </div>
        </section>
        ${studioIntegrationFiles()}
    </div></div>`;
}
function studioIntegrationNode(mode) {
    const info=state.info || {},adapter=info.adapter_status?.[mode] || {};
    const native=mode==='terminal',ros=mode==='hardware';
    const route=native?'native':`run:${mode}`;
    const title=studioPageLabel(route);
    const blocked=info.available?.[mode]===false;
    let label=busyText('未检查','Unchecked'),tone='neutral';
    if(info.available?.[mode]===true){
        label=native?busyText('终端可启动','Terminal ready'):busyText('可启动','Ready to start');
        tone='ready';
    } else if(blocked){
        tone='warning';
        if(mode==='moveit' && info.available?.hardware===false)label=busyText('待完成 ROS2 接入','ROS2 setup required');
        else if(adapter.installed===false)label=busyText('未安装','Not installed');
        else if(adapter.configured===false)label=busyText('配置待完善','Setup incomplete');
        else label=busyText('启动条件未满足','Requirements unmet');
    }
    const description=native?busyText('C++ / Python 接口与终端','C++ / Python interfaces and terminal'):
        ros?busyText('通过 ros2_control 接入机械臂','Connect through ros2_control'):
            busyText('使用 MoveIt 进行规划与联调','Plan and commission with MoveIt');
    const action=native?busyText('查看接口','View interfaces'):
        blocked?busyText('查看启动条件','View requirements'):
            ros?busyText('打开接入','Open integration'):busyText('打开联调','Open commissioning');
    const actions=studioRouteButton(route,ros && blocked?'button primary':'button',action)+
        (native?studioRouteButton('run:terminal','button primary',busyText('打开终端','Open terminal')):'');
    const checkLabel=native?busyText('终端检查','Terminal checks'):busyText('状态详情','Status details');
    return `<article class="integration-node${native?' integration-node-native':''}">
        <header class="integration-node-head"><span class="integration-symbol">${icon(native?'adapter':ros?'plug':'moveit')}</span>
            <h3>${esc(title)}</h3><span class="integration-status" data-tone="${tone}">${esc(label)}</span>
        </header>
        <p>${description}</p>
        <div class="integration-actions">${actions}</div>
        <details class="integration-checks">
            <summary aria-label="${esc(`${title} ${checkLabel}`)}">${checkLabel}</summary>
            ${studioAdapterChecks(mode)}
        </details>
    </article>`;
}
function studioResourceEntries() {
    const editor=state.profileEditor||state.capabilityProfile||{},info=state.info||{};
    const correction=editor.core?.model?.gravity_correction_path;
    const extra=[
        [busyText('控制器配置','Controller configuration'),info.resources?.controllers],
        [busyText('ROS2 控制描述','ROS2 control description'),info.resources?.ros2_control],
    ].filter(([,path])=>path);
    return [
        ['Profile',info.profile_file || state.config.profile_file],
        ['Core',editor.core_path || info.resources?.core],
        ['Hardware',editor.hardware_path || info.resources?.hardware],
        [busyText('模型','Model'),editor.urdf_path || state.modelData?.urdf || info.model_identity?.urdf_path],
        [busyText('重力校正','Gravity correction'),correction],
        ...extra,
    ];
}
function studioIntegrationFiles(destination = 'delivery') {
    const files=studioResourceEntries().map(([name,path])=>{
        if(!path)return `<div class="integration-file"><dt>${esc(name)}</dt><dd class="integration-unlinked">${busyText('未关联','Not linked')}</dd></div>`;
        const filename=String(path).split(/[\\/]/).filter(Boolean).at(-1)||path;
        const reveal=busyText(`在文件管理器中显示 ${filename}`,`Reveal ${filename} in file manager`);
        return `<div class="integration-file"><dt>${esc(name)}</dt><dd>
            <details class="integration-file-path"><summary title="${esc(filename)}"><span>${esc(filename)}</span></summary><code>${esc(path)}</code></details>
            <button type="button" class="button icon-button" data-studio-reveal="${esc(path)}" title="${esc(reveal)}" aria-label="${esc(reveal)}">${icon('folder')}</button>
        </dd></div>`;
    });
    return `<section class="integration-files" aria-labelledby="integration-files-title">
        <header><span class="integration-symbol">${icon('folder')}</span><h2 id="integration-files-title">${busyText('机械臂资源','Robot resources')}</h2></header>
        <dl>${files.join('')}</dl>
        ${studioRouteButton(destination)}
    </section>`;
}
function studioDeliveryResources() {
    return `<section class="studio-resources"><h2>${busyText('当前机械臂资源','Current robot resources')}</h2><dl>${studioResourceEntries().map(([name,path])=>`<div><dt>${esc(name)}</dt><dd>${path?`<button type="button" class="studio-path" data-studio-reveal="${esc(path)}" title="${esc(path)}">${esc(path)}</button>`:esc(busyText('未关联','Not linked'))}</dd></div>`).join('')}</dl></section>`;
}
function studioAdapterStatus(mode = null) {
    const modes=mode?[mode]:['terminal','hardware','moveit'];
    return `<dl class="studio-adapter-status">${modes.map(key=>`<div><dt>${esc(studioPageLabel('run:'+key))}</dt><dd>${studioAdapterChecks(key)}</dd></div>`).join('')}</dl>`;
}
function studioAdapterChecks(mode) {
    const info=state.info || {},session=state.session || {};
    const running=session.mode===mode && ['starting','running','stopping'].includes(session.state);
    const adapter=info.adapter_status?.[mode]||{},unread=busyText('未读取','Not read');
    const status=(value,yes,no)=>value===true?yes:value===false?no:unread;
    const specs=[
        [busyText('组件','Component'),status(adapter.installed,busyText('已安装','Installed'),busyText('未安装','Unavailable'))],
        [busyText('配置','Configuration'),status(adapter.configured,busyText('已关联','Linked'),busyText('待完善','Incomplete'))],
        [busyText('启动检查','Launch check'),info.available?.[mode]?busyText('通过','Passed'):info.unavailable_reasons?.[mode]||busyText('条件未满足','Unavailable')],
        [busyText('进程','Process'),running?t(session.state):busyText('未运行','Not running')],
        [busyText('设备连接','Device connection'),running?busyText('查看进程输出','See process output'):unread],
        [busyText('联调验证','Integration check'),unread],
    ];
    return `<dl>${specs.map(([label,value])=>`<div><dt>${esc(label)}</dt><dd>${esc(value)}</dd></div>`).join('')}</dl>`;
}
