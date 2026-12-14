'use strict';

function studioFileName(file) {
    return String(file).split(/[\\/]/).filter(Boolean).at(-1) || String(file);
}
function studioIsAbsolutePath(file) {
    return /^(?:\/|[A-Za-z]:[\\/]|\\\\)/.test(file);
}
function studioFilePathHtml(file, label = '', revealable = true) {
    if(!file)return '';
    const filename=studioFileName(file);
    const reveal=busyText(`在文件管理器中显示 ${filename}`,`Reveal ${filename} in file manager`);
    const folder=revealable && studioIsAbsolutePath(file)
        ? `<button type="button" class="button icon-button" data-studio-reveal="${esc(file)}" title="${esc(reveal)}" aria-label="${esc(reveal)}">${icon('folder')}</button>`
        : '';
    return `<div class="studio-file-reference">${label?`<small class="studio-file-label">${esc(label)}</small>`:''}
        <div class="studio-file-row"><details class="studio-file-path" data-studio-file-path="${esc(file)}"><summary title="${esc(filename)}"><span>${esc(filename)}</span></summary><code>${esc(file)}</code></details>${folder}</div>
    </div>`;
}
function studioRevealFromClick(event) {
    const button=event.target.closest?.('button[data-studio-reveal]');
    if(button)return operation(()=>api.revealFile(button.dataset.studioReveal));
}
document.addEventListener('click',studioRevealFromClick);

function studioRlStatus() {
    const adapter=state.info?.adapter_status?.rl;
    if (state.info?.available?.rl) {
        if (profileSelectionLocked()) return [busyText('会话占用','Session active'),'neutral'];
        return [busyText('可离线对照','Ready for offline comparison'),'ready'];
    }
    if (adapter?.installed===false) return [busyText('未安装','Not installed'),'warning'];
    if (adapter?.configured===false) return [busyText('模型待配置','Model required'),'warning'];
    return [busyText('未就绪','Not ready'),'neutral'];
}
function studioRlAdvice(info) {
    return info.adapter_status?.rl?.installed===false?
        busyText('安装时选择 Robotics Library 组件或添加 --with-rl，然后重新打开 Studio','Select Robotics Library during installation or add --with-rl, then reopen Studio'):
        !info.available?.rl?busyText('请检查当前控制链的 Core 配置和 URDF','Check the Core configuration and URDF for the selected chain'):
        profileSelectionLocked()?busyText('请先结束运行会话，再开始离线对照','End the active session before comparing offline'):
        busyText('离线比较 Core 和 RL 算出的工具位姿与雅可比矩阵，无需连接设备','Compare Core and RL tool poses and Jacobians offline');
}
function studioRlPose() {
    return state.modelData && state.modelPositions.length ? busyText('当前预览','Current preview') : busyText('模型零位','Model zero');
}
function refreshRlComparison() {
    const button=$('model-rl-check'), [label,tone]=studioRlStatus();
    button.disabled=button.hasAttribute('aria-busy') || tone!=='ready';
    const panel=button.closest('.rl-comparison');
    if (!panel) return;
    const badge=panel.querySelector('.integration-status');
    if (badge.dataset.tone!==tone || badge.textContent!==label) {
        badge.dataset.tone=tone;
        badge.textContent=label;
        panel.querySelector('.hint').textContent=studioRlAdvice(state.info || {});
    }
    const pose=panel.querySelector('[data-rl-pose]');
    if (pose.textContent!==studioRlPose()) {
        pose.textContent=studioRlPose();
        $('model-rl-result').replaceChildren();
    }
}
function studioRlContent() {
    const [label,tone]=studioRlStatus(), info=state.info||{}, model=info.model_identity || {};
    const rows=items=>`<dl class="integration-native-interfaces">${items.map(([name,value,pose])=>
        `<div><dt>${esc(name)}</dt><dd><code${pose?' data-rl-pose':''}>${esc(value || '—').replaceAll('::','::<wbr>')}</code></dd></div>`).join('')}</dl>`;
    return `<div class="studio-integration studio-integration-child"><div class="integration-child-grid">
        <section class="integration-child-surface rl-comparison">
            <header><span class="integration-symbol">${icon('model')}</span><h2>Robotics Library</h2>
                <span class="integration-status" data-tone="${tone}">${esc(label)}</span></header>
            <p class="hint">${esc(studioRlAdvice(info))}</p>
            ${rows([['Profile',info.profile || state.config.profile],
                [busyText('控制链','Chain'),[model.base_frame,model.tool_frame].filter(Boolean).join(' → ')],
                [busyText('关节顺序','Joint order'),Array.isArray(model.joint_names)?model.joint_names.join(' · '):''],
                [busyText('对照姿态','Pose'),studioRlPose(),true]])}
            <div class="integration-child-actions">
                <button type="button" id="model-rl-check" class="button primary" aria-controls="model-rl-result" ${tone==='ready'?'':'disabled'}>${busyText('RL 离线对照','Offline RL check')}</button>
                ${studioRouteButton('model','button',busyText('模型预览','Model preview'))}
            </div>
            <div id="model-rl-result" role="status"></div>
        </section>
        <section class="integration-child-surface">
            <header><span class="integration-symbol">${icon('adapter')}</span><h2>${busyText('C++ 适配接口','C++ adapter')}</h2></header>
            ${rows([['CMake','find_package(serial_arm_rl CONFIG REQUIRED)'],
                [busyText('链接目标','Link target'),'serial_arm::rl'],
                [busyText('运动学','Kinematics'),'serial_arm::robotics_library::Kinematics'],
                ['RL HAL','serial_arm::robotics_library::JointDevice']])}
            <p class="hint">${busyText('HAL 默认只读，位置参考需由控制循环显式接入','HAL is read-only by default. The control loop must explicitly accept position references')}</p>
            <div class="integration-child-actions">${studioRouteButton('native')}${studioRouteButton('delivery')}</div>
        </section>
    </div></div>`;
}
function studioIntegrationContent(route) {
    if(route==='rl')return studioRlContent();
    if(route==='native'){
        const interfaces=[
            ['C++','serial_arm::load_robot_profile_core'],
            ['Python','serial_arm.RobotSession.from_profile'],
        ];
        return `<div class="studio-integration studio-integration-child"><div class="integration-child-grid">
            <section class="integration-child-surface">
                <header><span class="integration-symbol">${icon('adapter')}</span><h2>${busyText('使用当前机械臂配置','Use the current robot configuration')}</h2></header>
                <dl class="integration-native-interfaces">${interfaces.map(([name,identifier])=>`<div><dt>${name}</dt><dd><code>${identifier}</code></dd></div>`).join('')}</dl>
                <div class="integration-child-actions">${studioRouteButton('run:terminal','button primary',busyText('打开终端','Open terminal'))}</div>
            </section>
            ${studioIntegrationFiles()}
        </div></div>`;
    }
    if(route==='delivery'){
        const records=['geometry:fixed','calibration:gravity','calibration:dynamics','workbench:replay','lifecycle'];
        return `<div class="studio-integration studio-integration-child"><div class="integration-child-grid">
            ${studioIntegrationFiles(null)}
            <section class="integration-child-surface">
                <header><span class="integration-symbol">${icon('readiness')}</span><h2>${busyText('实验与接入记录','Experiments and commissioning')}</h2></header>
                <ul class="integration-record-links">${records.map(key=>`<li>${studioRouteButton(key,'button integration-record-link')}${icon('arrow')}</li>`).join('')}</ul>
            </section>
        </div></div>`;
    }
    return '';
}
function studioIntegrationRunHtml(mode) {
    return `<div class="studio-integration studio-integration-child"><div class="integration-child-grid">
        <div class="integration-run-main">
            <section class="integration-child-surface">
                <header><span class="integration-symbol">${icon(mode==='terminal'?'adapter':mode==='moveit'?'moveit':'plug')}</span><h2>${busyText('启动条件与进程','Launch requirements and process')}</h2></header>
                <p class="hint">${esc(t(mode+'Desc'))}</p>
                <div id="studio-run-status">${studioAdapterStatus(mode)}</div>
            </section>
            <div class="integration-runtime-host"></div>
        </div>
        ${studioIntegrationFiles()}
    </div></div>`;
}
function studioIntegrationOverview() {
    const links=studioCatalog('integration',[
        [busyText('调用与联调','Interfaces and integration'),['terminal','rl','hardware','moveit'].map(studioIntegrationNode)],
        [busyText('导出','Export'),[studioCatalogEntry('delivery',busyText('配置文件、实验结果和接入记录','Configuration, experiments and commissioning records'))]]
    ],'studio-integration');
    return links+`<details class="wb-adapters"><summary>${busyText('接入状态与配置文件','Adapter status and configuration')}</summary>
        ${studioAdapterStatus()}${studioIntegrationFiles(null)}</details>`;
}
function studioIntegrationNode(mode) {
    if(mode==='rl'){
        const [label,tone]=studioRlStatus();
        return studioCatalogEntry('rl',busyText('Robotics Library 运动学对照与 C++ 接口','Kinematics comparison and C++ adapter'),
            `<span class="integration-status" data-tone="${tone}">${esc(label)}</span>`);
    }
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
            busyText('用 MoveIt 规划轨迹并联调','Plan and commission with MoveIt');
    return studioCatalogEntry(route,description,`<span class="integration-status" data-tone="${tone}">${esc(label)}</span>`);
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
        return `<div class="integration-file"><dt>${esc(name)}</dt><dd>${studioFilePathHtml(path)}</dd></div>`;
    });
    return `<section class="integration-files" aria-labelledby="integration-files-title">
        <header><span class="integration-symbol">${icon('folder')}</span><h2 id="integration-files-title">${busyText('机械臂资源','Robot resources')}</h2></header>
        <dl>${files.join('')}</dl>
        ${destination ? studioRouteButton(destination) : ''}
    </section>`;
}
function studioAdapterStatus(mode = null) {
    const modes=mode?[mode]:['terminal','rl','hardware','moveit'];
    return `<dl class="studio-adapter-status">${modes.map(key=>`<div><dt>${esc(studioPageLabel(key==='rl'?'rl':'run:'+key))}</dt><dd>${studioAdapterChecks(key)}</dd></div>`).join('')}</dl>`;
}
function studioAdapterChecks(mode) {
    const info=state.info || {},session=state.session || {};
    const running=session.mode===mode && ['starting','running','stopping'].includes(session.state);
    const adapter=info.adapter_status?.[mode]||{},unread=busyText('未读取','Not read');
    const status=(value,yes,no)=>value===true?yes:value===false?no:unread;
    const specs=[
        [busyText('组件','Component'),status(adapter.installed,busyText('已安装','Installed'),busyText('未安装','Unavailable'))],
        [busyText('配置','Configuration'),status(adapter.configured,busyText('已关联','Linked'),busyText('待完善','Incomplete'))],
    ];
    if(mode==='rl')specs.push([busyText('离线对照','Offline comparison'),studioRlStatus()[0]]);
    else specs.push(
        [busyText('启动检查','Launch check'),info.available?.[mode]?busyText('通过','Passed'):info.unavailable_reasons?.[mode]||busyText('条件未满足','Unavailable')],
        [busyText('进程','Process'),running?t(session.state):busyText('未运行','Not running')],
        [busyText('设备连接','Device connection'),running?busyText('查看进程输出','See process output'):unread],
        [busyText('联调验证','Integration check'),unread]
    );
    return `<dl>${specs.map(([label,value])=>`<div><dt>${esc(label)}</dt><dd>${esc(value)}</dd></div>`).join('')}</dl>`;
}
