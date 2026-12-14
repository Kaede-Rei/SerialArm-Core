'use strict';

// The active scope uses the existing Studio pages. Other scopes retain their
// own session, feedback and task state while the operator changes focus.
let stationSelection = null;
let standaloneWorkspaceState = null;
const stationScopes = new Map();
const stationAppFields = [
    'language', 'theme', 'fontLigatures', 'library', 'libraryPath', 'libraryQuery',
    'blockingBusy', 'previousPage'
];

function activeStation() {
    return stationSelection ? window.serialArmStations.get(stationSelection.stationId) : null;
}

function currentStationGroup() {
    return activeStation()?.groups.find(group => group.id === stationSelection.groupId);
}

function stationTargetLabel(group = currentStationGroup(), station = activeStation()) {
    if (!group || !station) return '';
    const model = station.models.find(item => item.id === group.model);
    const hasSeveralChains = station.groups.some(item => item.id !== group.id && item.model === group.model);
    if (hasSeveralChains) return [model?.label, group.chainName || group.label].filter(Boolean).join(' / ');
    return model?.label || group.label;
}

async function focusProfileDevice(config, chains, page, { created = false, legacyDefault = false } = {}) {
    const stations = window.serialArmStations;
    const device = stations.ensureDevice(config, chains, { legacyDefault });
    const station = stations.get(device.id);
    const group = station?.groups.find(item => item.chainId === config.chain_id) || station?.groups[0];
    await focusStationGroup(device.id, group?.id, page, { created });
}

function stationContext(groupId) {
    if (!stationScopes.has(groupId)) stationScopes.set(groupId, { session: { state: 'idle' } });
    return stationScopes.get(groupId);
}

function stationGroupRunning(groupId) {
    const scope = stationScopes.get(groupId);
    return ['running', 'stopping'].includes(scope?.session.state) || scope?.state?.runtimeStarting === true;
}

function stationMayEdit(stationId, groupId) {
    if (state.blockingBusy) return false;
    const station = window.serialArmStations.get(stationId);
    return !station?.groups.some(group => (!groupId || group.id === groupId) && stationGroupRunning(group.id));
}

function stationMayAlign(stationId, groupId) {
    const station = window.serialArmStations.get(stationId);
    const selected = station?.groups.find(group => group.id === groupId);
    return !!selected && !station.groups.some(group => group.model === selected.model && stationGroupRunning(group.id));
}

function requestInCurrentScope(method, params) {
    const selection = stationSelection;
    if (!selection) return window.serialArm.request(method, params);
    const session = ['workbench_request', 'workbench_stop', 'stop', 'input', 'resize'].includes(method)
        ? state.session?.session_id : null;
    return window.serialArm.request(method, {
        ...params, workspace_group: selection.groupId, ...(session ? { workspace_session_id: session } : {})
    });
}

function recordScopedEvent(event) {
    const id = event.workspace_group;
    if (!id) {
        if (stationSelection && event.event === 'session') {
            if (standaloneWorkspaceState) standaloneWorkspaceState.session = event;
            return false;
        }
        return true;
    }

    const scope = stationContext(id);
    if (event.event === 'session') {
        if (event.state === 'exited' && scope.session.session_id && event.session_id !== scope.session.session_id)
            return false;
        if (scope.session.session_id !== event.session_id) {
            scope.telemetry = null;
            scope.receivedAt = null;
        }
        scope.session = event;
        scope.backendLost = event.workspace_backend_unavailable === true;
    } else if (event.event === 'telemetry') {
        if (!stationGroupRunning(id) || event.session_id !== scope.session.session_id || !event.data) return false;
        const previous = scope.telemetry;
        if (!previous || previous.sequence !== event.data.sequence || previous.monotonic_ns !== event.data.monotonic_ns)
            scope.receivedAt = Date.now();
        scope.telemetry = event.data;
        if (event.data.write_enabled === true && event.data.hardware_connected === true) scope.wasLive = true;
    } else if (event.workspace_backend_unavailable === true) {
        scope.backendLost = true;
        scope.session = { ...scope.session, recovery_required: true, recovery_reason: 'backend' };
        if (stationSelection?.groupId === id && state.session.session_id === scope.session.session_id)
            state.session = scope.session;
    }
    if (activeStation()?.groups.some(group => group.id === id)) queueStationPose();
    return stationSelection?.groupId === id;
}

function syncStationSession(session) {
    if (stationSelection && session?.session_id) {
        const scope = stationContext(stationSelection.groupId);
        if (!(scope.session.state === 'exited' && scope.session.session_id === session.session_id &&
            session.state === 'running')) scope.session = { ...scope.session, ...session };
        return synchronizeWorkbenchSession(scope.session);
    }
    return synchronizeWorkbenchSession(session);
}

function saveCurrentStationConfig() {
    if (currentStationGroup()) window.serialArmStations.saveGroupConfig(stationSelection.stationId,
        stationSelection.groupId, state.config);
}

function stationMembershipChanged(stationId, removedGroupIds = []) {
    invalidateStationScene();
    for (const groupId of removedGroupIds) stationScopes.delete(groupId);
    if (stationSelection?.stationId !== stationId || currentStationGroup()) return;
    leaveStationScope();
    renderedPage = '';
    shell();
}

function stationHasUnsavedChanges() {
    return standaloneWorkspaceState?.profileDirty === true ||
        [...stationScopes.values()].some(scope => scope.state !== state && scope.state?.profileDirty === true);
}

function updateWorkspaceState(target, source, page) {
    for (const key of stationAppFields) target[key] = source[key];
    const previousEpoch = target.workbenchEpoch;
    target.workbenchEpoch = Math.max(previousEpoch || 0, source.workbenchEpoch || 0) + 1;
    if (target.workbenchTargetEpoch === previousEpoch) target.workbenchTargetEpoch = target.workbenchEpoch;
    target.page = page;
    target.busy = false;
    target.ghostRequestKey = '';
}

function leaveStationScope() {
    if (!stationSelection) return;
    saveCurrentStationConfig();
    const previous = state;
    state = standaloneWorkspaceState || structuredClone(profileWorkspaceDefaults);
    updateWorkspaceState(state, previous, previous.page);
    stationSelection = null;
    standaloneWorkspaceState = null;
    invalidateStationScene();
    outputBuffer = '';
}

async function focusStationGroup(stationId, groupId, page, { created = false, reload = false } = {}) {
    const station = window.serialArmStations.get(stationId);
    const group = station?.groups.find(item => item.id === groupId);
    if (!group) throw new Error(busyText('找不到此操作对象', 'Control target not found'));
    if (!stationSelection && profileSelectionLocked())
        throw new Error(busyText('请先断开当前单臂会话', 'Disconnect the current standalone session first'));
    if (state.runtimeStarting || state.motionSubmitting || state.parkingBusy) return;
    if (!reload && stationSelection?.groupId === groupId && !stationScopes.get(groupId)?.backendLost) {
        const changedScene = stationSelection.stationId !== stationId;
        let modelError;
        if (changedScene) {
            stationSelection = { stationId, groupId };
            invalidateStationScene();
            renderedPage = '';
            modelError = await preloadAvailableProfileModel();
        }
        if (page !== state.page) {
            const fromStart = state.page === 'start';
            await navigate(page);
            if (fromStart && state.page === page) shell();
        } else if (changedScene) shell();
        if (modelError) toast(modelError,true);
        return;
    }

    const previous = state, previousSelection = stationSelection;
    const scope = stationContext(groupId);
    const config = { ...group.config };
    if (!stationSelection) standaloneWorkspaceState = state;
    else saveCurrentStationConfig();
    if (state.page === 'profile_setup') profileHasUnsavedChanges();
    studioRememberTaskScroll();
    suspendModelPreview();
    ++navigationGeneration;
    ++profileLoadGeneration;
    ++modelLoadGeneration;
    ++ghostGeneration;
    workspaceMount = null;
    pageModelMount = null;

    stationSelection = { stationId, groupId };
    if (reload) {
        scope.state = null;
        scope.telemetry = null;
        scope.receivedAt = null;
        scope.wasLive = false;
    }
    scope.state ||= structuredClone(profileWorkspaceDefaults);
    state = scope.state;
    updateWorkspaceState(state, previous, previous.page);
    state.config = config;
    if (created) {
        state.createdProfileWizard = true;
        state.descriptionStep = 4;
        state.profileGroup = 'hardware';
    }
    state.source = config.profile_file ? 'external' : 'builtin';
    state.activeLibraryId = state.library.find(entry => entry.profile === config.profile &&
        (entry.source === 'builtin' ? !config.profile_file : entry.profile_file === config.profile_file))?.id || '';
    if (page === 'workbench') state.workbenchTab = 'control';
    try {
        if (scope.session.mode === 'workbench') synchronizeWorkbenchSession(scope.session);
        else state.session = scope.session;
        const [listing, info, readiness, status, logs] = await Promise.all([
            api.request('profiles', config),
            api.request('inspect', config),
            scope.backendLost ? state.readiness : api.request('readiness', { config }),
            scope.backendLost ? state.status : api.request('status'),
            scope.backendLost ? '' : api.request('logs')
        ]);
        state.profiles = listing.profiles || [];
        state.status = status;
        adoptInspectionInfo(info);
        state.readiness = readiness;
        outputBuffer = logs || '';
        if (page === 'workbench' || page === 'profile_setup') {
            try {
                const editor = await api.request('profile_editor_load', { config });
                syncProfileEditor(editor);
            } catch (error) {
                if (page === 'profile_setup') throw error;
                state.capabilityProfileError = error.message;
            }
        }
        if (workbenchConnected()) {
            if (scope.telemetry) {
                acceptTelemetrySnapshot(scope.telemetry);
                state.telemetryReceivedAt = scope.receivedAt;
            }
            if (!state.admittance && !workbenchRecoveryRequired()) await loadAdmittance().catch(error => toast(error, true));
        }
        const modelError = await preloadAvailableProfileModel();
        state.page = page;
        renderedPage = '';
        shell();
        if (modelError) toast(modelError,true);
    } catch (error) {
        state = previous;
        stationSelection = previousSelection;
        if (!previousSelection) standaloneWorkspaceState = null;
        renderedPage = '';
        shell();
        throw error;
    }
}

const stationPreview = { record: null, wanted: false, pump: null, targetTimer: null };

function usesStationPreview() {
    return !!stationSelection && state.page === 'workbench' && state.workbenchTab === 'control';
}

function invalidateStationScene() {
    clearTimeout(stationPreview.targetTimer);
    stationPreview.targetTimer = null;
    stationPreview.record = null;
    graphicsState.ghostKey = '';
}

function stationModelsConfig(station) {
    return {
        models: station.models.map(({ id, config }) => ({ id, config })),
        groups: station.groups.map(({ id, model, config }) => ({ id, model, config }))
    };
}

function ensureStationScene(station) {
    const config = stationModelsConfig(station);
    const key = JSON.stringify([station.id, config]);
    if (stationPreview.record?.key === key) return stationPreview.record.promise;
    const record = { key, stationId: station.id };
    stationPreview.record = record;
    record.promise = api.request('scene_configure', config).then(scene => {
        record.scene = scene;
        return record;
    }).catch(error => {
        if (stationPreview.record === record) stationPreview.record = null;
        throw error;
    });
    return record.promise;
}

function stationSceneState(record, q = null) {
    const station = window.serialArmStations.get(record.stationId);
    const realOnline = record.scene.groups.some(group =>
        group.write_enabled !== false && stationGroupRunning(group.id));
    const groups = {};
    for (const group of record.scene.groups) {
        const scope = stationScopes.get(group.id);
        const sample = scope?.telemetry;
        const matches = group.joints.every((joint, index) => sample?.joint_names?.[index] === joint.name);
        const measured = matches && Array.isArray(sample.joint?.pos) && sample.joint.pos.length === group.joints.length
            && sample.joint.pos.every(Number.isFinite);
        const mountedPos = scope?.state?.modelPositions;
        const neutral = group.joints.map((joint, index) =>
            Number.isFinite(mountedPos?.[index]) ? mountedPos[index] :
                Math.min(Math.max(0, joint.limit?.lower ?? -Infinity), joint.limit?.upper ?? Infinity));
        const real = group.write_enabled !== false;
        const running = stationGroupRunning(group.id);
        const live = real && (running || scope?.wasLive === true || scope?.backendLost === true);
        const stamp = measured && sample.feedback_receive_ns > 0 ? sample.feedback_receive_ns / 1e6 : undefined;
        const knownLive = running && !scope?.backendLost && measured &&
            sample.valid === true && Number.isFinite(stamp) && Number.isFinite(sample.feedback_age_ms) &&
            sample.feedback_age_ms + Math.max(0, Date.now() - scope.receivedAt) <= 500 &&
            (sample.feedback_skew_ms ?? 0) <= 150;
        groups[group.id] = {
            positions: (live || running) && measured ? sample.joint.pos : neutral,
            known: live ? knownLive : !real || !realOnline,
            live, stamp: live ? stamp : undefined
        };
    }
    return {
        revision: record.scene.revision,
        models: Object.fromEntries((station?.models || []).map(model => [model.id, { mount: model.mount }])),
        groups,
        target: q ? { group: stationSelection.groupId, positions: q, known: true } : null
    };
}

function stationCombinedModel(scene, startingFrames, {source, modelId, mount} = {}) {
    const links = [], joints = [];
    for (const entry of scene.models) {
        const active = entry.id === modelId;
        const model = active && source ? source.model : entry.model;
        const name = raw => active ? raw : entry.id + ':' + raw;
        for (const link of model.links) links.push({
            ...link, display_name: link.name, name: name(link.name), instance: entry.id,
            visuals: link.visuals.length ? link.visuals : link.collisions.filter(item => item.geometry)
        });
        for (const joint of model.joints) joints.push({
            ...joint, name: name(joint.name), parent: name(joint.parent), child: name(joint.child)
        });
    }
    return {
        ...source, model: {...source?.model, links, joints}, activeModel: modelId, activeMount: mount,
        native: stationReferenceNative(source?.native, startingFrames, modelId)
    };
}

function stationReferenceNative(native, frames, modelId) {
    const named = frames.map(frame => {
        const name = stationLinkName(frame.name, modelId);
        return name === frame.name ? frame : {...frame, name};
    });
    return {...native, state: {...native?.state, frames: named}};
}

function stationLinkName(name, modelId) {
    const prefix = modelId ? modelId + ':' : '';
    return prefix && name.startsWith(prefix) ? name.slice(prefix.length) : name;
}

function stationReferenceInput(reference, positions = null) {
    const input = stationSceneState(reference.record);
    if (positions?.length && input.groups[reference.groupId]) {
        input.groups[reference.groupId] = {positions, known: true, live: false};
    }
    return input;
}

// A standalone arm uses its own URDF at the origin. Its geometry is known
// before the collision scene is built, unlike a composed station
function standalonePreviewPayload(station, source) {
    if (!station?.standalone || station.models.length !== 1 || station.groups.length !== 1 ||
        stationPreview.record?.stationId === station.id) return null;
    const model = station.models[0];
    return stationCombinedModel(station, source.native.state.frames, {source, modelId:model.id, mount:model.mount});
}

async function stationDetailedPreview(station, selection, source, slot, initialPayload = null) {
    const record = await ensureStationScene(station);
    const group = station.groups.find(item => item.id === selection.groupId);
    const existing = record[slot];
    if (existing && existing.source === source && existing.groupId === group.id) return existing.ready;
    // The renderer and meshes belong to the selected model. Each surface only
    // needs its own pose, such as an edited pose in the model inspector.
    const other = record[slot === 'viewer' ? 'comparison' : 'viewer'];
    const shared = other && other.source === source && other.groupId === group.id
        ? other.shared : {payload:initialPayload};
    const index = station.models.findIndex(item => item.id === group.model);
    const reference = {record, shared, source, groupId: group.id, modelId: group.model,
        mount: station.models[index].mount || {xyz: [0.6 * index, 0, 0], rpy: [0, 0, 0]}};
    const input = stationReferenceInput(reference, slot === 'viewer' ? source?.native?.state?.positions : null);
    reference.inputKey = JSON.stringify(input);
    const sample = other?.shared === shared && other.inputKey === reference.inputKey && !other.sampleFailed
        ? other.ready.then(() => other.frames)
        : api.request('scene_sample', input).then(result => result.current.frames);
    record[slot] = reference;
    reference.ready = sample.then(frames => {
        reference.frames = frames;
        reference.native = stationReferenceNative(source?.native, frames, reference.modelId);
        reference.payload = shared.payload ||= stationCombinedModel(record.scene, frames, reference);
        if (initialPayload && reference.payload === initialPayload) initialPayload.native = reference.native;
        return reference;
    }).catch(error => {
        if (record[slot] === reference) delete record[slot];
        throw error;
    });
    return reference.ready;
}

const stationViewerHidden = new Map();

function applyStationViewerVisibility(view, station, reference) {
    const hidden = stationViewerHidden.get(station.id) || new Set();
    const models = [], links = new Set();
    for (const model of station.models) {
        const groups = reference.record.scene.groups.filter(group => group.model === model.id);
        const shown = groups.filter(group => !hidden.has(group.id));
        if (!shown.length) models.push(model.id);
        else if (shown.length !== groups.length) {
            const shared = new Set(shown.flatMap(group => group.affected_links));
            for (const group of groups.filter(group => hidden.has(group.id))) {
                for (const link of group.affected_links) {
                    if (!shared.has(link)) links.add(model.id === reference.modelId ? link : model.id + ':' + link);
                }
            }
        }
    }
    view.setStationVisibility(models, links);
}

function stationTreeHtml() {
    const station = activeStation();
    if (!station?.models.length || (station.standalone && station.groups.length < 2)) return '';
    const hidden = stationViewerHidden.get(station.id) || new Set();
    const shown = station.groups.filter(group => !hidden.has(group.id)).length;
    return `<details class="model-display-options model-combination-tree">
        <summary>${station.standalone ? busyText('控制链树', 'Control chain tree') : busyText('组合树', 'Group tree')}<span data-station-tree-count>${shown}/${station.groups.length}</span></summary>
        <div class="model-display-options-body">
            <strong>${esc(station.name)}</strong>
            <ul>${station.models.map(model => {
                const members = station.groups.filter(group => group.model === model.id);
                const shared = members.length > 1;
                return `<li><label><input type="checkbox" data-viewer-model="${esc(model.id)}">
                    <span>${esc(model.label)}</span></label>
                    ${shared ? `<ul>${members.map(group => `<li><label><input type="checkbox" data-viewer-member="${esc(group.id)}">
                        <span>${esc(group.label)}</span></label></li>`).join('')}</ul>` : ''}
                    </li>`;
            }).join('')}</ul>
        </div>
    </details>`;
}

function bindStationTree() {
    const tree = document.querySelector('.model-combination-tree'), station = activeStation();
    if (!tree || !station) return;
    const hidden = stationViewerHidden.get(station.id) || new Set();
    const models = [...tree.querySelectorAll('[data-viewer-model]')];
    const members = [...tree.querySelectorAll('[data-viewer-member]')];
    const inspected = currentStationGroup();
    const sync = () => {
        for (const choice of models) {
            const groups = station.groups.filter(group => group.model === choice.dataset.viewerModel);
            const shown = groups.filter(group => !hidden.has(group.id)).length;
            choice.checked = shown === groups.length;
            choice.indeterminate = shown > 0 && shown < groups.length;
        }
        for (const choice of members) choice.checked = !hidden.has(choice.dataset.viewerMember);
        tree.querySelector('[data-station-tree-count]').textContent = `${station.groups.filter(group => !hidden.has(group.id)).length}/${station.groups.length}`;
        if (inspected) {
            const suffix = ' · ' + inspected.label + (hidden.has(inspected.id) ? ' · ' + busyText('未显示', 'Hidden') : '');
            document.querySelector('.model-inspector')?.setAttribute('aria-label', busyText('检视器', 'Inspector') + suffix);
            document.querySelector('.model-tree')?.setAttribute('aria-label', busyText('模型对象', 'Model objects') + suffix);
        }
    };
    sync();
    tree.onchange = event => {
        const choice = event.target;
        const groupIds = choice.dataset.viewerMember ? [choice.dataset.viewerMember] :
            station.groups.filter(group => group.model === choice.dataset.viewerModel).map(group => group.id);
        for (const id of groupIds) if (choice.checked) hidden.delete(id); else hidden.add(id);
        stationViewerHidden.set(station.id, hidden);
        sync();
        const reference = stationPreview.record?.viewer;
        if (reference?.payload && modelView?.container === $('model-viewport') && modelView.payload === reference.payload)
            applyStationViewerVisibility(modelView, station, reference);
    };
    const display = document.querySelector('.model-display-options:not(.model-combination-tree)');
    tree.ontoggle = () => { if (tree.open && display) display.open = false; };
    if (display) display.ontoggle = () => { if (display.open) tree.open = false; };
}

function refreshStationComparisonPose(view) {
    const reference = stationPreview.record?.comparison;
    if (!reference?.payload || view?.payload !== reference.payload || view.paused || reference.sampling) return;
    const input = stationReferenceInput(reference), key = JSON.stringify(input);
    if (reference.inputKey === key && !reference.sampleFailed) return;
    reference.sampling = true;
    const current = () => view === modelView && !view.paused && !usesStationPreview()
        && view.container === $('workbench-viewport') && reference === stationPreview.record?.comparison;
    const setFailed = failed => {
        if (failed === reference.sampleFailed) return;
        reference.sampleFailed = failed;
        const note = document.querySelector('.workbench-model-note');
        if (note) note.innerHTML = workspaceModelNoteHtml();
        refreshGraphicsDependentActions();
    };
    return api.request('scene_sample', input).then(result => {
        if (!current()) return;
        reference.inputKey = key;
        reference.frames = result.current.frames;
        reference.native = stationReferenceNative(reference.source?.native, reference.frames, reference.modelId);
        view.updatePose(reference.native);
        setFailed(false);
        updateModelCalibrationComparison();
    }).catch(() => {
        if (current()) setFailed(true);
    }).finally(() => { reference.sampling = false; });
}

function stationModelNoteHtml() {
    const station=activeStation();
    const name=station?.standalone ? '' : `<span>${esc(station?.name || '')}</span>`;
    return `${name}<span class="teach-ghost-legend" hidden>${busyText('目标草稿 · 紫色叠影', 'Target draft · Purple overlay')}</span>`;
}

function stationResultsHtml() {
    return `<div class="studio-station-results"><div class="studio-station-legend">${stationModelNoteHtml()}</div>
        <div id="station-interference-results" aria-live="polite"></div></div>`;
}

function stationResultRow(title, result) {
    const station = activeStation();
    const pairName = qualified => {
        const split = qualified.indexOf(':');
        const label = station?.models.find(model => model.id === qualified.slice(0, split))?.label;
        return esc(label ? label + ' / ' + qualified.slice(split + 1) : qualified);
    };
    const neutral = result.neutral_gripper;
    if (neutral) {
        const contact = result.contacts.length || neutral.contacts.length;
        const status = result.contacts.length ? busyText('主臂检测到干涉', 'Arm interference detected')
            : neutral.contacts.length ? busyText('夹指中立位检测到干涉', 'Interference with neutral fingers')
            : busyText('主臂未检测到干涉', 'No arm interference detected');
        const details = [...result.contacts, ...neutral.contacts].map(pair => pair.map(pairName).join(' ↔ '));
        const counts = busyText(`主臂检查 ${result.checked} 对，夹指按中立位补查 ${neutral.checked} 对`,
            `${result.checked} arm pairs checked, ${neutral.checked} more with neutral fingers`);
        return { tone: contact ? 'collision' : 'modeled', html: `<strong>${title} · ${status}</strong>
            <details><summary>${busyText('未收到夹爪开度，预览使用中立位', 'Opening unknown, neutral gripper preview')}</summary>
            <ul>${[counts, ...details].map(item => '<li>' + item + '</li>').join('')}</ul></details>` };
    }
    const incomplete = result.unavailable.length || result.missing.length || !result.checked;
    const status = result.contacts.length ? busyText('检测到干涉', 'Interference detected')
        : incomplete ? busyText('检查不完整', 'Check incomplete') : busyText('未检测到干涉', 'No interference detected');
    const [first, ...details] = result.contacts.map(pair => pair.map(pairName).join(' ↔ '));
    if (result.unavailable.length) details.push(busyText('未检查配对', 'Unchecked pairs') + ' ' + result.unavailable.length);
    if (result.missing.length) details.push(busyText('缺少碰撞几何', 'Missing collision geometry') + ' · ' + result.missing.map(pairName).join('、'));
    const tone = result.contacts.length ? 'collision' : incomplete ? 'incomplete' : 'clear';
    return { tone, html: `<strong>${title} · ${status}</strong>
        ${first ? '<p>' + first + '</p>' : ''}${details.length ?
        '<details><summary>' + busyText('检查详情', 'Check details') + '</summary><ul>' +
        details.map(item => '<li>' + item + '</li>').join('') + '</ul></details>' : ''}` };
}

function markPreviousTarget(node, pending) {
    const label = node?.querySelector('[data-target-label]');
    if (!label) return;
    const title = pending ? busyText('上次目标', 'Last target') : busyText('目标姿态', 'Target pose');
    if (label.textContent !== title) label.textContent = title;
}

function showUncheckedTarget(node) {
    const row = node?.querySelector('[data-scene-target]');
    if (!row) return;
    const legend = node.parentElement.querySelector('.teach-ghost-legend');
    if (legend?.hidden) legend.hidden = false;
    const message = busyText('目标仅供预览，未检查干涉 · 拖动 TCP 可修正越界关节',
        'Preview only, interference unchecked · drag TCP to correct out-of-range joints');
    if (row.textContent === message && !row.hidden) return;
    delete row.dataset.content;
    row.dataset.interference = 'incomplete';
    row.hidden = false;
    row.textContent = message;
}

function showStationResults(result, input, pending = false, previewOnly = false) {
    const node = $('station-interference-results');
    if (!node) return;
    // A changing target must not unmount the live result or its disclosure.
    if (!node.querySelector('[data-scene-current]')) {
        node.innerHTML = '<div data-scene-notes></div><div class="studio-station-result" data-scene-current></div>' +
            '<div class="studio-station-result" data-scene-target hidden></div>';
    }
    const update = (row, title, sample) => {
        if (row.hidden !== !sample) row.hidden = !sample;
        if (!sample) return;
        const {tone, html} = stationResultRow(title, sample);
        if (row.dataset.content === html && row.dataset.interference === tone) return;
        row.dataset.interference = tone;
        const details = row.querySelector('details');
        const next = document.createElement('template');
        next.innerHTML = html;
        const replacement = next.content.querySelector('details');
        if (details && replacement && details.querySelector('summary').textContent === replacement.querySelector('summary').textContent) {
            // Keep focus, open state and any running spring when contacts change.
            row.querySelector('strong').replaceWith(next.content.querySelector('strong'));
            details.querySelector('ul').replaceWith(replacement.querySelector('ul'));
            row.querySelector('p')?.remove();
            const pair = next.content.querySelector('p');
            if (pair) details.before(pair);
        } else row.replaceChildren(next.content);
        row.dataset.content = html;
    };
    const legend = node.parentElement.querySelector('.teach-ghost-legend');
    const hideLegend = !pending && !previewOnly && !result.target;
    if (legend && legend.hidden !== hideLegend) legend.hidden = hideLegend;
    const station = activeStation();
    const unknownMount = (station?.models || []).filter(model => !model.mount).map(model => esc(model.label));
    const offline = station?.groups.filter(group => !input.groups[group.id]?.live).map(group => esc(stationTargetLabel(group, station))) || [];
    const notes = node.querySelector('[data-scene-notes]');
    const html = (offline.length ? '<p class="hint">' + busyText('离线姿态', 'Offline pose') + ' · ' + offline.join('、') + '</p>' : '') +
        (unknownMount.length ? '<p class="hint">' + busyText('安装位姿待确认', 'Mount pose unconfirmed') + ' · ' + unknownMount.join('、') + '</p>' : '');
    if (notes.dataset.content !== html) { notes.innerHTML = html; notes.dataset.content = html; }
    update(node.querySelector('[data-scene-current]'), busyText('当前场景', 'Current scene'), result.current);
    if (previewOnly) showUncheckedTarget(node);
    else if (!pending) update(node.querySelector('[data-scene-target]'),
        '<span data-target-label>' + busyText('目标姿态', 'Target pose') + '</span>', result.target);
    markPreviousTarget(node, pending);
}

function queueStationPose(editing = false) {
    const reference = stationPreview.record?.comparison;
    if (!usesStationPreview() || !workspacePreviewVisible() || !reference?.payload ||
        modelView?.payload !== reference.payload || modelView.paused || modelView.container !== $('workbench-viewport')) return;
    const display = modelView.referenceDisplay;
    // Keep the local overlay separate from the exact key authorized by Core.
    // Never submit an out-of-range target even as part of a scene sample.
    const draft = display && workbenchTargetFeedbackReady() && !workbenchTargetProblem({previewOnly:true})
        ? state.workbenchTargets : null;
    const valid = state.workbenchTargetEpoch === state.workbenchEpoch && !workbenchTargetProblem();
    const poseKey = valid || draft ? `station:${stationSelection.groupId}:${state.workbenchEpoch}:${JSON.stringify(state.workbenchTargets)}` : '';
    const key = valid ? poseKey : '';
    const localKey = draft ? poseKey : '';
    if (state.ghostRequestKey !== key || (display && display.targetKey !== localKey)) {
        state.ghostRequestKey = key;
        graphicsState.ghostKey = '';
        const predicted = display?.previewTarget?.(draft);
        if (display && display.matches?.()) display.targetKey = localKey;
        const results = $('station-interference-results');
        if (predicted && !valid) showUncheckedTarget(results);
        else markPreviousTarget(results, true);
        stationPreview.record.lastPaint = null;
        clearTimeout(stationPreview.targetTimer);
        stationPreview.targetTimer = null;
        // The current scene still updates on telemetry. Moving a local-only
        // ghost does not require another check of the same measured pose.
        if (editing && predicted && !valid) return;
        if (editing && predicted) {
            // The ghost is local. Keep checking incoming live frames, but only
            // ask Core to validate the latest draft once input settles.
            stationPreview.targetTimer = setTimeout(() => {
                stationPreview.targetTimer = null;
                if (state.ghostRequestKey === key) queueStationPose();
            }, 90);
            return;
        }
    }
    stationPreview.wanted = true;
    if (stationPreview.pump) return stationPreview.pump;
    stationPreview.pump = (async () => {
        while (stationPreview.wanted) {
            stationPreview.wanted = false;
            const current = stationPreview.record, comparison = current?.comparison, view = modelView, focus = stationSelection;
            if (!usesStationPreview() || !workspacePreviewVisible() || !comparison?.payload ||
                view?.payload !== comparison.payload || view.paused || view.container !== $('workbench-viewport')) continue;
            const target = state.workbenchTargetEpoch === state.workbenchEpoch && !workbenchTargetProblem()
                ? state.workbenchTargets.slice() : null;
            const draftKey = target ? `station:${focus.groupId}:${state.workbenchEpoch}:${JSON.stringify(target)}` : '';
            const epoch = state.workbenchEpoch;
            const pending = !!target && stationPreview.targetTimer !== null;
            const input = stationSceneState(current, pending ? null : target);
            const resultsNode = $('station-interference-results');
            const inputKey = JSON.stringify(input);
            if (current.lastPaint?.input === inputKey && current.lastPaint.node === resultsNode &&
                current.lastPaint.view === view && graphicsState.ghostKey === (pending ? '' : draftKey)) continue;
            const stillMounted = () => usesStationPreview() && state.workbenchEpoch === epoch && view === modelView &&
                stationSelection === focus && stationPreview.record === current && current.comparison === comparison &&
                !view.paused && workspacePreviewVisible() && view.container === $('workbench-viewport');
            const sameDraft = () => state.ghostRequestKey === draftKey && (!target ||
                (pending === (stationPreview.targetTimer !== null) && !workbenchTargetProblem() &&
                 target.every((v,i) => v === state.workbenchTargets[i])));
            try {
                const result = await api.request('scene_sample', input);
                if (!stillMounted()) continue;
                const sceneInputKey = JSON.stringify({...input, target:null});
                comparison.inputKey = sceneInputKey;
                comparison.frames = result.current.frames;
                comparison.native = stationReferenceNative(comparison.source?.native, comparison.frames, comparison.modelId);
                comparison.sampleFailed = false;
                view.updatePose(comparison.native);
                // Incoming feedback can still refresh the real arm while the
                // user has already moved the predicted overlay to another pose
                if (!sameDraft()) continue;
                const localNames = pose => [...(pose?.contacts || []), ...(pose?.neutral_gripper?.contacts || [])]
                    .flat().map(name => stationLinkName(name, comparison.modelId));
                const localOnly = !target && view.referenceDisplay?.hasTarget;
                if (pending || localOnly) {
                    view.setInterferenceLinks(localNames(result.current), []);
                    showStationResults(result, input, pending, localOnly);
                    current.lastPaint = {input: inputKey, node: resultsNode, view};
                    continue;
                }
                const group = current.scene.groups.find(item => item.id === focus.groupId);
                const affected = new Set((group?.affected_links || []).map(name => group.model + ':' + name));
                const ghost = result.target?.frames.filter(frame => affected.has(frame.name)) || [];
                view.setGhostPose(stationReferenceNative(null, ghost, comparison.modelId));
                view.setInterferenceLinks(localNames(result.current), localNames(result.target));
                graphicsState.ghostKey = draftKey && ghost.length && view.renderOnce() ? draftKey : '';
                showStationResults(result, input);
                current.lastPaint = {input: inputKey, node: resultsNode, view};
                refreshGraphicsDependentActions();
            } catch (error) {
                if (!stillMounted() || !sameDraft()) continue;
                const result = $('station-interference-results');
                if (result) result.textContent = localizedError(error);
                graphicsState.ghostKey = '';
                current.lastPaint = null;
                if (!view.referenceDisplay?.hasTarget) view.clearGhostPose();
                refreshGraphicsDependentActions();
            }
        }
    })().finally(() => { stationPreview.pump = null; });
    return stationPreview.pump;
}

async function checkStationConnection() {
    const station = activeStation();
    if (!station || state.info?.write_enabled === false) return;
    const record = await ensureStationScene(station);
    const binding = record.scene.groups.find(group => group.id === stationSelection?.groupId);
    if (!binding || binding.connection_error) throw new Error(binding?.connection_error ||
        busyText('找不到此组合的操作对象', 'The control target was not found in this robot group'));
}

// Use the same scene and feedback validity rules as joint control, with the
// optional offline preview as a separate target, never as measured feedback
function stationInspectionHtml() {
    return `<section class="card wb-inspection">
        <div class="card-head"><h2 class="section-title">${busyText('碰撞网格检查','Collision mesh check')}</h2>
        <button type="button" class="button primary" id="wb-scene-sample">${busyText('检查姿态','Check pose')}</button></div>
        <div class="card-body">
            <p>${busyText('检查当前场景及离线编辑姿态，仅计算单个位姿的网格相交情况','Check mesh intersections at a single scene pose and any offline preview')}</p>
            <p class="hint" id="wb-scene-status" role="status"></p>
            <div id="station-interference-results" aria-live="polite"></div>
        </div></section>`;
}

function bindStationInspection() {
    const button = $('wb-scene-sample'), status = $('wb-scene-status'), results = $('station-interference-results');
    const station = activeStation(), selection = stationSelection;
    if (!station) {
        button.disabled = true;
        status.textContent = busyText('请先选择机械臂或组合', 'Select a robot or group first');
        return;
    }
    let version = 0;
    const clear = () => {
        version++;
        results.replaceChildren();
        status.textContent = busyText('姿态已更新，请重新检查', 'Pose changed, check again');
        button.disabled = false;
    };
    results.addEventListener('invalidate', clear);
    button.onclick = async () => {
        clear();
        const request = version;
        const valid = () => button.isConnected && request === version && selection === stationSelection;
        button.disabled = true;
        status.textContent = busyText('正在检查', 'Checking');
        try {
            const record = await ensureStationScene(station);
            if (!valid()) return;
            const target = window.serialArmReference.previewPose();
            const input = stationSceneState(record, target);
            const sampled = new Date().toLocaleTimeString();
            const sample = await api.request('scene_sample', input);
            if (!valid()) return;
            showStationResults(sample, input);
            status.textContent = busyText('场景快照', 'Scene snapshot') + ' · ' + sampled;
        } catch (error) {
            if (valid()) status.textContent = error.message || String(error);
        } finally {
            if (valid()) button.disabled = false;
        }
    };
}

function invalidateStationInspection() {
    document.querySelector('.wb-inspection #station-interference-results')?.dispatchEvent(new Event('invalidate'));
}
window.addEventListener('studio-reference-pending', invalidateStationInspection);
window.addEventListener('studio-reference-pose', invalidateStationInspection);
