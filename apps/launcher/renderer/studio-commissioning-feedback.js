'use strict';

function commissioningFeedbackState(step) {
    const readiness = state.readiness;
    const connection = readiness?.connection_readiness || {};
    const snapshot = state.telemetry || {};
    const configuredJoints = readiness?.configuration_summary?.joint_names;
    const expected = configuredJoints?.length ? configuredJoints : state.info?.model_identity?.joint_names || [];
    const offline = snapshot.write_enabled === false || snapshot.backend === 'mock' ||
        (snapshot.write_enabled == null && connection.write_enabled === false);
    const error = state.commissioningFeedbackError || '';
    const runtime = state.profileEditor?.core?.control?.runtime;
    const saved = state.profileEditor?.saved_values?.core?.control?.runtime;
    const draftOnly = runtime?.write_enabled === true && saved?.write_enabled === false;
    const blockers = (connection.feedback_blockers || []).map(item =>
        item.id === 'hardware_access' && draftOnly ? { ...item,
            message: '硬件命令写入仅在草稿中开启，请先审阅并保存这项改动',
            message_en: 'Hardware writes are enabled only in the draft. Review and save this change first'
        } : item);
    const status = (tone, label, description, action = '', actionLabel = '', details = {}) => ({
        tone, label, description, action, actionLabel, blockers, error, ...details
    });

    if (step.forced === true) {
        return status('warning', busyText('已强制完成连接检查', 'Connection check force-completed'),
            busyText('本步骤已解锁，可继续接入', 'This step is unlocked. You can continue commissioning'),
            'next', busyText('前往下一任务', 'Go to next task'), { blockers:[], error:'' });
    }
    if (connection.feedback_verified === true) {
        const receipt = connection.feedback_receipt;
        const savedJoints = receipt?.joint_names || expected;
        const description = step.completed
            ? busyText(`已记录 ${savedJoints.length} 个关节在失能时的真机反馈`,
                `Recorded hardware feedback for ${savedJoints.length} joints while disabled`)
            : busyText(`已记录 ${savedJoints.length} 个关节在失能时的真机反馈，还需完成下方模型核对`,
                `Recorded hardware feedback for ${savedJoints.length} joints while disabled. Review the remaining model checks below`);
        return status('ready', busyText('真机反馈已保存', 'Hardware feedback saved'), description,
            step.completed ? 'next' : 'save-model',
            step.completed ? busyText('前往下一任务', 'Go to next task') : busyText('保存模型核对', 'Save model checks'),
            { blockers:[], error:'' });
    }
    if (step.completed === true && step.completion_kind === 'confirmation') {
        return status('ready', busyText('操作员已确认关节反馈', 'Joint feedback confirmed by operator'),
            busyText('确认来自现场核对，尚无工作台采样记录', 'Field inspection confirmed, no workbench sample saved'),
            'next', busyText('前往下一任务', 'Go to next task'), { blockers:[], error:'' });
    }
    if (step.completed === true) {
        return status('ready', busyText('连接检查已完成', 'Connection check complete'), '',
            'next', busyText('前往下一任务', 'Go to next task'), { blockers:[], error:'' });
    }
    if (state.connectingWorkbench || state.runtimeStarting || state.session?.state === 'stopping') {
        return status('pending', busyText('正在更新连接状态', 'Updating connection'),
            busyText('正在确认连接状态', 'The next step appears once the connection state is confirmed'));
    }
    if (workbenchConnected() && workbenchRecoveryRequired()) {
        return status('warning', busyText('会话需要恢复', 'Session needs recovery'),
            busyText('请先在诊断中检查当前会话', 'Check the current session in Diagnostics first'),
            'diagnostics', busyText('检查会话状态', 'Inspect session'));
    }
    if (workbenchConnected() && offline) {
        return status('pending', busyText('离线模拟正在运行', 'Offline simulation running'),
            busyText('请先断开离线会话，再检查真机反馈', 'Hardware feedback has not started. Disconnect the offline session to continue'),
            'disconnect', busyText('断开离线会话并继续', 'Disconnect offline session'));
    }
    if (workbenchConnected() && (snapshot.robot_state === 'ACTIVE' || snapshot.robot_state === 'FAULT')) {
        return status('warning', busyText('请先确认机械臂失能', 'Confirm the robot is disabled'),
            busyText('反馈检查需要机械臂处于 INACTIVE 状态', 'Feedback inspection requires the robot to be INACTIVE'),
            'diagnostics', busyText('查看机械臂状态', 'Inspect robot state'));
    }
    if (workbenchConnected()) {
        if (state.modelReloadPending) {
            return status('pending', busyText('配置已保存，需要重新连接', 'Configuration saved; reconnect required'),
                busyText('重新连接后才能按新配置核对反馈', 'Reconnect to inspect feedback using the new settings'),
                'disconnect', busyText('断开当前会话并继续', 'Disconnect and continue'));
        }
        if (snapshot.write_enabled !== true || snapshot.hardware_connected !== true || snapshot.robot_state !== 'INACTIVE') {
            return status('warning', busyText('尚未确认真机失能连接', 'Disabled hardware connection unconfirmed'),
                busyText('请在诊断页查看本次连接结果', 'See the current session connection result in Diagnostics'),
                'diagnostics', busyText('检查会话状态', 'Inspect session'));
        }

        if (!expected.length) {
            return status('warning', busyText('尚未读取当前控制链的关节清单', 'The current chain joint list is unavailable'),
                busyText('查看设备和控制链配置，再继续反馈检查', 'Inspect the device and chain settings before continuing'),
                'diagnostics', busyText('查看当前设备配置', 'Inspect device settings'));
        }
        const matching = snapshot.joint_names?.length === expected.length &&
            expected.every((name, index) => name === snapshot.joint_names[index]);
        if (snapshot.joint_names?.length && !matching) {
            return status('warning', busyText('关节反馈与当前控制链不一致', 'Feedback does not match the current chain'),
                busyText('检查设备与关节映射，再读取反馈', 'Check the device and joint mapping, then read feedback again'),
                'diagnostics', busyText('查看反馈和关节映射', 'Inspect feedback and mapping'));
        }
        const rows = commissioningFeedbackRows(matching ? snapshot : {}, expected, connection.feedback_timeout_ms);
        const ready = rows.filter(row => row.ready).length;
        if (ready === expected.length && snapshot.valid === true) {
            return status('ready', busyText('全部关节反馈可用', 'Feedback available on all joints'),
                busyText('已读取失能状态下的位置、速度和力矩反馈', 'Position, velocity and effort feedback received while disabled'),
                'record', busyText('保存真机反馈检查', 'Save hardware feedback check'), { rows });
        }
        return status('warning', busyText(`${ready} / ${expected.length} 个关节有有效反馈`, `Valid feedback on ${ready} of ${expected.length} joints`),
            ready === expected.length
                ? busyText('已收到各关节读数，整帧数据仍待验证', 'Joint readings are present, but the workspace has not confirmed the complete snapshot')
                : busyText('按下表核对缺失或超时的关节', 'Use the table to identify missing or overdue feedback'),
            'retry', busyText('重新读取反馈', 'Read feedback again'), { rows });
    }

    if (active()) {
        return status('warning', busyText('当前运行会话需要处理', 'Another session is running'),
            busyText('结束当前运行会话后再连接工作台', 'End the current runtime session before connecting the workspace'),
            'diagnostics', busyText('查看当前会话', 'Inspect current session'));
    }
    if (blockers.length) {
        const port = item => item.id === 'device' || item.action?.anchor === 'commission-feedback-port';
        const first = blockers[0], target = port(first) ? null : first.action;
        return status('warning', busyText('连接条件尚未齐备', 'Hardware connection prerequisites are incomplete'),
            busyText('请先完成以下配置，再连接真机', 'Resolve these items before connecting the hardware'),
            target ? 'configure' : 'recheck',
            port(first) ? busyText('重新检查串口', 'Recheck serial port') :
                target ? busyText(target.label || '配置缺项', target.label_en || 'Configure missing item') :
                    busyText('重新检查连接条件', 'Recheck connection prerequisites'),
            { target, showPort:blockers.some(port) });
    }
    if (connection.write_enabled !== true || connection.hardware_connectable !== true) {
        return status('pending', busyText('尚未确认真机连接条件', 'Hardware connection prerequisites are unverified'),
            busyText('重新读取当前设备和控制链的配置', 'Refresh the settings for this device and control chain'),
            'recheck', busyText('重新检查连接条件', 'Recheck connection prerequisites'));
    }
    return status(error ? 'warning' : 'ready',
        error ? busyText('真机连接失败', 'Hardware connection failed') : busyText('可以连接真机', 'Ready to connect hardware'),
        busyText('连接后保持失能，检查各关节的反馈', 'After connecting, keep the robot disabled and inspect feedback on each joint'),
        'connect', error ? busyText('重试连接真机', 'Retry hardware connection') :
            busyText('连接真机并检查反馈', 'Connect hardware and inspect feedback'));
}

function commissioningFeedbackRows(snapshot, names, timeoutMs) {
    // The native console samples at the configured hardware limit and streams
    // snapshots every 100 ms. Check each age at sampling and expiration of
    // the renderer stream separately so actions don't toggle between frames.
    const streamFresh = state.telemetryReceivedAt > 0 &&
        Date.now() - state.telemetryReceivedAt <= 250;
    const timeout = timeoutMs > 0 ? timeoutMs : 250;
    const precise = Array.isArray(snapshot.actuator?.feedback_age_ms);
    return names.map((name, index) => {
        const rawAge = precise ? snapshot.actuator.feedback_age_ms[index] : snapshot.feedback_age_ms;
        const ageKnown = Number.isFinite(rawAge) && rawAge >= 0;
        const online = snapshot.actuator?.online?.[index], enabled = snapshot.actuator?.enabled?.[index];
        const values = ['pos', 'vel', 'tor'].map(key => snapshot.joint?.[key]?.[index]);
        let problem = '';
        if (online === false || online === 0) problem = busyText('执行器未报在线', 'Actuator offline');
        else if (enabled === true || enabled === 1) problem = busyText('执行器仍使能', 'Actuator still enabled');
        else if ((online !== true && online !== 1) || (enabled !== false && enabled !== 0) ||
                !values.every(Number.isFinite) || !ageKnown) {
            problem = busyText('未收到完整反馈', 'Feedback incomplete');
        } else if (!streamFresh || rawAge > timeout) {
            problem = !streamFresh ? busyText('反馈流已超时', 'Feedback stream timed out') :
                precise ? busyText('关节反馈已超时', 'Joint feedback overdue') :
                    busyText('控制链反馈超时，无法确定具体关节', 'Chain feedback overdue; this build cannot identify the axis');
        }
        const code = snapshot.actuator?.err_code?.[index];
        const fault = code != null && code !== 0 && code !== '0';
        const status = problem || (fault ? busyText(`收到反馈 · 驱动故障码 ${code}`, `Received · drive fault ${code}`) :
            busyText('收到有效反馈', 'Valid feedback'));
        return { name, ready:!problem, tone:problem || fault ? 'warning' : 'ready', status, values,
            age:precise && ageKnown ? `${rawAge.toFixed(0)} ms` : '—' };
    });
}

function commissioningFeedbackJointHtml(rows = []) {
    return rows.map(row => `<tr><th scope="row">${esc(row.name)}</th>
        <td><span class="commission-feedback-reading" data-tone="${row.tone}">${esc(row.status)}</span></td>
        ${row.values.map((value, index) => `<td>${row.ready ? esc(jointDisplayValue(value, row.name, ['position', 'velocity', 'effort'][index])) : '—'}</td>`).join('')}
        <td>${row.age}</td></tr>`).join('');
}

function commissioningFeedbackBlockersHtml(blockers) {
    return blockers.map(item => `<li>${esc(busyText(item.message, item.message_en || item.message))}</li>`).join('');
}

function commissioningFeedbackHtml(step, path) {
    if (step.view_only) return '';
    const card = commissioningFeedbackState(step);
    const group = currentStationGroup(), model = activeStation()?.models.find(item => item.id === group?.model);
    const device = model?.label || state.config.profile || '—';
    const chains = state.info?.chains || [];
    const configuredChain = chains.length === 1 ? chains[0] : chains.find(chain => chain.id === state.config.chain_id);
    const chain = group?.chainName || configuredChain?.name;
    const identity = chain ? `${device} / ${chain}` : device;
    return `<section class="commission-feedback" data-commissioning-feedback data-feedback-path="${esc(path)}">
        <header><h4>${busyText('真机反馈检查', 'Hardware feedback check')}</h4><span>${esc(identity)}</span></header>
        <div class="commission-feedback-status" aria-live="polite" aria-atomic="true">
            <strong data-feedback-status data-tone="${card.tone}">${esc(card.label)}</strong>
            <p class="hint" data-feedback-description>${esc(card.description)}</p>
        </div>
        <p class="commission-feedback-error" data-feedback-error role="alert" ${card.error ? '' : 'hidden'}>${esc(card.error)}</p>
        <div class="commission-feedback-missing" ${card.blockers.length ? '' : 'hidden'}>
            <strong>${busyText('还缺这些连接条件', 'Connection prerequisites to resolve')}</strong>
            <ul data-feedback-blockers>${commissioningFeedbackBlockersHtml(card.blockers)}</ul>
        </div>
        <div id="commission-feedback-port" ${card.showPort ? '' : 'hidden'}><button class="button" type="button" popovertarget="wb-session">${busyText('设置串口与总线','Serial and bus settings')}</button></div>
        <div class="table-scroll" data-feedback-table ${card.rows?.length ? '' : 'hidden'}>
            <table class="workspace-table">
                <thead><tr><th scope="col">${busyText('关节', 'Joint')}</th><th scope="col">${busyText('反馈状态', 'Feedback status')}</th>
                    <th scope="col">${busyText('位置', 'Position')}</th><th scope="col">${busyText('速度', 'Velocity')}</th>
                    <th scope="col">${busyText('力矩 / 力', 'Torque / force')}</th><th scope="col">${busyText('反馈时延', 'Feedback age')}</th></tr></thead>
                <tbody data-feedback-joints>${commissioningFeedbackJointHtml(card.rows)}</tbody>
            </table>
        </div>
        <div class="actions commission-feedback-actions" ${card.action ? '' : 'hidden'}>
            <button type="button" class="button ${card.action==='disconnect'?'danger':'primary'}" data-feedback-action="${esc(card.action)}"
                data-feedback-target="${esc(JSON.stringify(card.target || null))}">${esc(card.actionLabel)}</button>
        </div>
    </section>`;
}

function refreshCommissioningFeedback() {
    const root = document.querySelector('[data-commissioning-feedback]');
    if (!root) return;
    const step = commissioningTask('model_connection', root.dataset.feedbackPath);
    if (!step) return;
    const card = commissioningFeedbackState(step);
    const updateText = (node, text) => { if (node.textContent !== text) node.textContent = text; };
    const updateHtml = (node, html) => {
        if (node.dataset.renderedContent !== html) {
            node.innerHTML = html;
            node.dataset.renderedContent = html;
        }
    };
    const status = root.querySelector('[data-feedback-status]');
    updateText(status, card.label);
    if (status.dataset.tone !== card.tone) status.dataset.tone = card.tone;
    updateText(root.querySelector('[data-feedback-description]'), card.description);
    const error = root.querySelector('[data-feedback-error]');
    updateText(error, card.error);
    error.hidden = !card.error;
    const blockers = root.querySelector('[data-feedback-blockers]');
    blockers.parentElement.hidden = !card.blockers.length;
    updateHtml(blockers, commissioningFeedbackBlockersHtml(card.blockers));
    root.querySelector('#commission-feedback-port').hidden = !card.showPort;
    const table = root.querySelector('[data-feedback-table]');
    table.hidden = !card.rows?.length;
    updateHtml(table.querySelector('[data-feedback-joints]'), commissioningFeedbackJointHtml(card.rows));
    const button = root.querySelector('[data-feedback-action]');
    button.parentElement.hidden = !card.action;
    button.classList.toggle('danger',card.action==='disconnect');
    button.classList.toggle('primary',card.action!=='disconnect');
    const target = JSON.stringify(card.target || null);
    if (button.dataset.feedbackAction !== card.action) button.dataset.feedbackAction = card.action;
    if (button.dataset.feedbackTarget !== target) button.dataset.feedbackTarget = target;
    updateText(button, card.actionLabel);
}
