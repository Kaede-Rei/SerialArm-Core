'use strict';

(() => {
    const storageKey = 'serialarm.robot-workspaces.v2';
    const legacyKey = 'serialarm.robot-stations.v1';
    const openStations = new Set();
    const tr = (zh, en) => document.documentElement.lang === 'en' ? en : zh;
    const escape = value => String(value ?? '').replace(/[&<>"']/g, symbol =>
        ({ '&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;' })[symbol]);
    const normalizedName = name => name.trim().toLocaleLowerCase();
    const origin = () => ({ xyz:[0, 0, 0], rpy:[0, 0, 0] });

    const connectionKeys = ['serial_port', 'baudrate', 'bus'];
    const connection = config => Object.fromEntries(connectionKeys.map(key => [key, config[key] || '']));
    const profileRef = config => ({
        profile: config.profile,
        profile_file: config.profile_file || '',
        resource_paths: config.resource_paths || ''
    });
    const sameProfile = (a, b) => a.profile === b.profile && a.profile_file === (b.profile_file || '');

    function read(key) {
        try { return JSON.parse(localStorage.getItem(key)); }
        catch { return null; }
    }

    function registry() {
        const saved = read(storageKey);
        if (Array.isArray(saved?.devices) && Array.isArray(saved.combinations)) return saved;
        const data = { devices: [], combinations: [] };
        const legacy = read(legacyKey);
        for (const station of Array.isArray(legacy) ? legacy : []) {
            const members = [];
            for (const model of station.models) {
                const chains = station.groups.filter(group => group.model === model.id).map(group => ({
                    id: group.id, name: group.label, runtimeId: group.id,
                    connection: connection(group.config), legacyConfig: profileRef(group.config)
                }));
                if (!chains.length) continue;
                data.devices.push({
                    id: model.id, label: model.label, config: { ...profileRef(model.config), ...connection(model.config) }, chains, legacy: true
                });
                members.push({ device: model.id, mount: model.mount });
            }
            data.combinations.push({ id: station.id, name: station.name, members });
        }
        return data;
    }

    function save(data) {
        localStorage.setItem(storageKey, JSON.stringify(data));
    }

    function chainConfig(device, chain) {
        if (device.legacy) return { ...chain.legacyConfig, ...chain.connection };
        const scope = device.legacyDefault ? { legacy_default: true } : { device_id: device.id };
        return { ...device.config, ...chain.connection, ...scope, chain_id: chain.id };
    }

    function project(station, data, standalone = false) {
        const models = [], groups = [];
        for (const member of station.members) {
            const device = data.devices.find(item => item.id === member.device);
            if (!device?.chains.length) continue;
            const config = device.legacy ? device.config : chainConfig(device, device.chains[0]);
            models.push({ id: device.id, label: device.label, config, mount: member.mount, legacy: !!device.legacy });
            for (const chain of device.chains) groups.push({
                id: chain.runtimeId, label: chain.name, model: device.id, deviceId: device.id,
                chainId: chain.id, chainName: chain.name, config: chainConfig(device, chain)
            });
        }
        return { id: station.id, name: station.name, standalone, models, groups };
    }

    function list() {
        const data = registry();
        return data.combinations.map(station => project(station, data));
    }

    function devices() {
        return registry().devices;
    }

    function get(id, data = registry()) {
        const station = data.combinations.find(item => item.id === id);
        if (station) return project(station, data);
        const device = data.devices.find(item => item.id === id);
        return device ? project({ id, name: device.label, members: [{ device: id, mount: origin() }] }, data, true) : null;
    }

    function validateName(name, stations = registry().combinations) {
        if (!name) throw new Error(tr('请输入组合名称', 'Enter a robot group name'));
        if (stations.some(station => normalizedName(station.name) === normalizedName(name)))
            throw new Error(tr('组合名称已存在', 'This robot group name is already in use'));
    }

    function create(name) {
        const data = registry();
        validateName(name, data.combinations);
        const station = { id: crypto.randomUUID(), name, members: [] };
        data.combinations.push(station);
        save(data);
        openStations.add(station.id);
        return station.id;
    }

    function change(stationId, edit) {
        const data = registry();
        const station = data.combinations.find(item => item.id === stationId);
        if (!station) throw new Error(tr('机械臂组合已移除', 'This robot group was removed'));
        const result = edit(station, data);
        save(data);
        return result;
    }

    function saveGroupConfig(stationId, groupId, config) {
        const data = registry();
        const group = get(stationId, data)?.groups.find(item => item.id === groupId);
        if (!group) throw new Error(tr('操作对象已移除', 'This control target was removed'));
        const target = data.devices.find(item => item.id === group.deviceId).chains.find(chain => chain.runtimeId === groupId);
        const values = connection({ ...target.connection, ...config });
        if (connectionKeys.some(key => values[key] !== target.connection[key])) {
            target.connection = values;
            save(data);
        }
    }

    function profileConfig(item) {
        return profileRef({ ...item, profile_file: item.source === 'builtin' ? '' : item.profile_file });
    }

    function availableLabel(name, items) {
        const labels = new Set(items.map(item => normalizedName(item.label)));
        if (!labels.has(normalizedName(name))) return name;
        let suffix = 2;
        while (labels.has(normalizedName(name + ' ' + suffix))) suffix++;
        return name + ' ' + suffix;
    }

    function chainDefinitions(chains) {
        if (!Array.isArray(chains) || !chains.length) throw new Error(tr('此 Profile 没有可用的控制链', 'This Profile has no available control chains'));
        return chains.map(({ id, name }) => {
            if (!id) throw new Error(tr('此 Profile 的控制链缺少标识', 'A control chain in this Profile has no ID'));
            return { id, name: name || id };
        });
    }

    function newChain(chain, config = {}) {
        return { ...chain, runtimeId: crypto.randomUUID(), connection: connection(config) };
    }

    function syncProfileChains(data, config, definitions) {
        let changed = false;
        for (const device of data.devices) {
            if (device.legacy || !sameProfile(device.config, config)) continue;
            const next = definitions.map(chain => {
                const existing = device.chains.find(item => item.id === chain.id);
                return existing ? { ...existing, name: chain.name } : newChain(chain);
            });
            if (JSON.stringify(device.chains) !== JSON.stringify(next)) {
                device.chains = next;
                changed = true;
            }
        }
        return changed;
    }

    function updateProfileChains(config, chains) {
        const data = registry();
        if (syncProfileChains(data, config, chainDefinitions(chains))) save(data);
    }

    function addDevice(data, config, definitions, name) {
        const label = name || availableLabel(config.profile, data.devices);
        if (data.devices.some(item => normalizedName(item.label) === normalizedName(label)))
            throw new Error(tr('设备名称已存在', 'This device name is already in use'));
        const device = {
            id: crypto.randomUUID(), label, config: profileRef(config),
            chains: definitions.map(chain => newChain(chain, definitions.length === 1 || config.chain_id === chain.id ? config : {}))
        };
        data.devices.push(device);
        return device;
    }

    function ensureDevice(config, chains, { legacyDefault = false } = {}) {
        const definitions = chainDefinitions(chains);
        const data = registry();
        const changed = syncProfileChains(data, config, definitions);
        const device = data.devices.find(item => !item.legacy && sameProfile(item.config, config) &&
            (!legacyDefault || item.legacyDefault));
        if (device) {
            if (changed) save(data);
            return device;
        }
        const fresh = addDevice(data, config, definitions);
        if (legacyDefault) fresh.legacyDefault = true;
        save(data);
        return fresh;
    }

    function splitProfiles(groups) {
        const manifest = groups[0]?.config.profile_file;
        return groups.length > 1 && manifest && groups.every(group => group.config.profile_file === manifest) &&
            new Set(groups.map(group => group.config.profile)).size === groups.length;
    }

    function convertDevice(stationId, modelId, config, chains, originalProfiles) {
        const definitions = chainDefinitions(chains);
        const groups = get(stationId)?.groups.filter(group => group.model === modelId);
        if (!groups || !splitProfiles(groups) || originalProfiles.length !== definitions.length ||
            groups.length !== new Set(originalProfiles).size)
            throw new Error(tr('设备与原有 Profile 的对应关系已更改', 'The device no longer matches its original Profiles'));
        return change(stationId, (station, data) => {
            const device = data.devices.find(item => item.id === modelId && item.legacy);
            if (!device || !station.members.some(member => member.device === modelId))
                throw new Error(tr('原有设备已变更', 'The original device has changed'));
            device.chains = definitions.map((definition, index) => {
                const previous = device.chains.find(chain => chain.legacyConfig.profile === originalProfiles[index]);
                if (!previous) throw new Error(tr('无法匹配原有控制链', 'The original control chain could not be matched'));
                return { ...definition, runtimeId: previous.runtimeId, connection: previous.connection };
            });
            delete device.legacy;
            device.config = profileRef(config);
            return device.id;
        });
    }

    function addMember(station, deviceId) {
        if (station.members.some(member => member.device === deviceId))
            throw new Error(tr('此设备已在组合中', 'This device is already in the robot group'));
        station.members.push({ device: deviceId, mount: station.members.length ? null : origin() });
    }

    function modelRows(station, { picker, activeGroupId, activeStationId, icon, onMerge }) {
        return station.models.map(model => {
            const groups = station.groups.filter(group => group.model === model.id);
            const selected = station.id === activeStationId && groups.find(group => group.id === activeGroupId);
            const group = selected || groups[0];
            const canExpand = picker && groups.length > 1;
            const chainListId = `station-chains-${escape(station.id)}-${escape(model.id)}`;
            const count = tr(`${groups.length} 条控制链`, `${groups.length} control chains`);
            const action = canExpand
                ? `data-station-device-toggle="${escape(model.id)}" data-studio-disclosure-target="${chainListId}" aria-controls="${chainListId}" aria-expanded="false" ${selected ? 'data-current-device' : ''}`
                : `data-station-open="${escape(group.id)}" ${selected ? 'aria-current="true"' : ''}`;
            const placement = model.mount ? tr('安装位姿', 'Mounting pose') : tr('设置安装位姿', 'Set mounting pose');
            const profile = model.config.profile;
            const detail = canExpand ? selected?.chainName : groups.map(item => item.chainName).join(' · ');
            const subtitle = [model.label === profile ? '' : profile, detail === model.label || detail === profile ? '' : detail].filter(Boolean).join(' / ');
            return `<li class="studio-station-member${canExpand ? ' has-device-chains' : ''}">
                <button type="button" class="button studio-station-member-open" ${action}>
                    <span class="studio-station-member-label">
                        <strong>${escape(model.label)}</strong>
                        ${subtitle ? `<small title="${escape(subtitle)}">${escape(subtitle)}</small>` : ''}
                    </span>
                    ${canExpand ? `<span class="robot-switch-label">${count}${icon('arrow')}</span>`
                        : selected ? `<small>${tr('当前', 'Current')}</small>` : ''}
                </button>
                ${canExpand ? `<details class="robot-chain-disclosure" id="${chainListId}"><summary hidden></summary>
                <ul class="robot-chain-entries" aria-label="${tr('控制链', 'Control chains')}">
                    ${groups.map(chain => {
                        const current = chain === selected;
                        return `<li><button type="button" class="button robot-chain-open" data-station-open="${escape(chain.id)}"
                            ${current ? 'aria-current="true"' : ''}>
                            <span>${escape(chain.chainName)}</span>${current ? `<small>${tr('当前', 'Current')}</small>` : ''}${icon('arrow')}
                        </button></li>`;
                    }).join('')}
                </ul></details>` : ''}
                ${picker ? '' : `
                    ${onMerge && model.legacy && splitProfiles(groups) ? `<button type="button" class="button studio-station-row-action"
                        data-station-merge-device="${escape(model.id)}">${tr('合并为一个 Profile', 'Merge into one Profile')}</button>` : ''}
                    <button type="button" class="button studio-station-row-action" data-station-mount-open="${escape(group.id)}"
                        aria-label="${escape(model.label + ' / ' + placement)}">${placement}</button>
                    <button type="button" class="button studio-station-row-action" data-station-remove-device="${escape(model.id)}"
                        aria-label="${escape(tr('从组合移除 ', 'Remove from group ') + model.label)}">${tr('移除', 'Remove')}</button>`}
            </li>`;
        }).join('');
    }

    function addMemberForm(station, allDevices, library, icon) {
        const inGroup = new Set(station.models.map(model => model.id));
        const available = allDevices.filter(device => !inGroup.has(device.id));
        const profiles = library.map(item => `<option value="${escape(item.id)}">${escape(item.profile)}</option>`).join('');
        const id = `station-add-panel-${escape(station.id)}`;
        return `<div class="studio-station-add">
            <button type="button" class="button studio-station-row-action studio-station-add-toggle" data-station-add-toggle aria-expanded="false" aria-controls="${id}">
                ${icon('plus')}${tr('添加设备', 'Add device')}</button>
            <div class="studio-station-add-panel" id="${id}" data-station-add-panel hidden>
                ${available.length ? `<form class="studio-station-member-form" data-station-add-existing>
                    <label class="field"><span>${tr('已登记设备', 'Registered device')}</span><select name="device" required>
                        <option value="">${tr('选择设备', 'Select a device')}</option>
                        ${available.map(device => `<option value="${escape(device.id)}">${escape(device.label + (device.config.profile === device.label ? '' : ' / ' + device.config.profile))}</option>`).join('')}
                    </select></label>
                    <button type="submit" class="button primary">${tr('添加到组合', 'Add to robot group')}</button>
                </form>` : `<p class="hint">${tr('暂无可添加的已登记设备', 'No registered devices available to add')}</p>`}
                ${profiles ? `<button type="button" class="button studio-station-row-action studio-station-register-toggle"
                    data-station-register-toggle aria-expanded="false" aria-controls="${id}-register">${tr('登记新设备', 'Register a device')}</button>
                <form class="studio-station-member-form studio-station-register-form" data-station-register id="${id}-register" hidden>
                    <label class="field"><span>Profile</span><select name="profile" aria-label="Profile" required>
                        <option value="">${tr('选择 Profile', 'Select a Profile')}</option>${profiles}
                    </select></label>
                    <label class="field"><span>${tr('设备名称', 'Device name')}</span>
                        <input name="label" maxlength="80" placeholder="${tr('默认使用 Profile 名称', 'Defaults to the Profile name')}">
                    </label>
                    <p class="hint">${tr('设备将包含所选 Profile 的全部控制链', 'The device will include all control chains in the selected Profile')}</p>
                    <button type="submit" class="button primary">${tr('登记并添加', 'Register and add')}</button>
                </form>` : ''}
            </div>
        </div>`;
    }

    function libraryHtml(library, { picker = false, activeGroupId, activeStationId, icon, onMerge } = {}) {
        const data = registry();
        const stations = data.combinations.map(station => project(station, data)).filter(station => !picker || station.models.length);
        if (picker && !stations.length) return '';
        return `<section class="studio-station-library" data-station-library${picker ? ' data-station-picker' : ''} aria-label="${tr('机械臂组合', 'Robot groups')}">
            ${picker ? `<h2>${tr('机械臂组合', 'Robot groups')}</h2>` : `<header class="studio-station-library-heading">
                <h1>${tr('机械臂组合', 'Robot groups')}</h1>
                <div class="studio-station-page-actions">
                    <button type="button" class="button" data-station-back>${tr('返回机械臂列表', 'Back to robots')}</button>
                    <button type="button" class="button primary" data-station-new aria-expanded="false">${icon('plus')}${tr('新建组合', 'New robot group')}</button>
                </div>
            </header>`}
            ${picker ? '' : `<form class="studio-station-new-form" data-station-create hidden>
                <label class="field"><span>${tr('组合名称', 'Robot group name')}</span><input name="name" required maxlength="80"></label>
                <button type="submit" class="button primary">${tr('创建组合', 'Create robot group')}</button>
            </form>`}
            <p class="hint studio-station-error" data-station-error hidden role="alert"></p>
            ${stations.length ? '' : `<div class="studio-station-empty">${tr('暂无机械臂组合', 'No robot groups yet')}</div>`}
            ${stations.map(station => {
                const current = station.id === activeStationId;
                const open = current || (!picker && openStations.has(station.id));
                const deviceCount = tr(station.models.length + ' 台设备',
                    station.models.length + (station.models.length === 1 ? ' device' : ' devices'));
                return `<article class="studio-station-card">
                    <details class="studio-station-record" data-station-record="${escape(station.id)}" ${open ? 'open' : ''}>
                        <summary><strong>${escape(station.name)}</strong><span>${deviceCount}</span></summary>
                        <div class="studio-station-record-body">
                            ${station.models.length ? `<ul class="studio-station-models">${modelRows(station, { picker, activeGroupId, activeStationId, icon, onMerge })}</ul>` : ''}
                            ${picker ? '' : addMemberForm(station, data.devices, library, icon)}
                        </div>
                    </details>
                    ${picker ? '' : `<button type="button" class="robot-row-more" data-station-menu="${escape(station.id)}"
                        aria-label="${escape(station.name + ' ' + tr('更多操作', 'More actions'))}" title="${tr('更多操作', 'More actions')}"
                        aria-haspopup="menu" aria-expanded="false">${icon('more')}</button>`}
                </article>`;
            }).join('')}
            ${picker ? '' : `<div id="station-menu" class="studio-popover robot-row-menu" popover="auto" role="menu">
                <button type="button" class="robot-menu-delete" role="menuitem">${icon('trash')}${tr('删除组合', 'Delete robot group')}</button>
            </div>`}
        </section>`;
    }

    function bindMemberForm(record, stationId, library, canEdit, submit) {
        const panelToggle = record.querySelector('[data-station-add-toggle]');
        const panel = record.querySelector('[data-station-add-panel]');
        const existing = record.querySelector('[data-station-add-existing]');
        const registerToggle = record.querySelector('[data-station-register-toggle]');
        const register = record.querySelector('[data-station-register]');
        panelToggle.disabled = !canEdit(stationId) || (!existing && !register);
        panelToggle.onclick = () => {
            panel.hidden = !panel.hidden;
            panelToggle.setAttribute('aria-expanded', String(!panel.hidden));
            if (!panel.hidden) (existing?.elements.device || registerToggle)?.focus();
        };
        let saving = false;
        const assertEditable = () => {
            if (!canEdit(stationId))
                throw new Error(tr('请先断开组合的所有运行会话', 'Disconnect all sessions for this robot group first'));
        };
        const bindSubmit = (form, action) => {
            if (!form) return;
            form.onsubmit = async event => {
                event.preventDefault();
                if (saving) return;
                saving = true;
                const button = event.submitter || form.querySelector('button[type="submit"]');
                button.disabled = true;
                try { await submit(action, stationId); }
                finally { saving = false; button.disabled = false; }
            };
        };
        bindSubmit(existing, () => {
            assertEditable();
            change(stationId, (station, data) => {
                const id = existing.elements.device.value;
                if (!data.devices.some(device => device.id === id))
                    throw new Error(tr('请选择已登记的设备', 'Select a registered device'));
                addMember(station, id);
            });
        });
        if (!register) return;
        registerToggle.onclick = () => {
            register.hidden = !register.hidden;
            registerToggle.setAttribute('aria-expanded', String(!register.hidden));
            if (!register.hidden) register.elements.profile.focus();
        };
        bindSubmit(register, async () => {
            assertEditable();
            const item = library.find(item => item.id === register.elements.profile.value);
            if (!item) throw new Error(tr('请选择已登记的 Profile', 'Select a registered Profile'));
            const config = profileConfig(item);
            const name = register.elements.label.value.trim();
            const info = await window.serialArm.request('inspect', config);
            if (!info.model_identity?.urdf_sha256)
                throw new Error(tr('此 Profile 缺少可读取的 URDF', 'This Profile has no readable URDF'));
            const definitions = chainDefinitions(info.chains);
            assertEditable();
            change(stationId, (station, data) => {
                const device = addDevice(data, config, definitions, name);
                addMember(station, device.id);
            });
        });
    }

    function bindLibrary(root, options) {
        const { library, picker = false, onOpen, onMount, onChange, onBack, bindMenu, confirmRemove, onMerge } = options;
        const canEdit = (stationId, groupId) => options.canEdit?.(stationId, groupId) !== false;
        const section = root?.matches?.('[data-station-library]') ? root : root?.querySelector('[data-station-library]');
        if (!section) return;
        const errors = section.querySelector('[data-station-error]');
        const back = section.querySelector('[data-station-back]');
        if (back) back.onclick = onBack;
        const submit = async (action, stationId = null, structural = true) => {
            errors.hidden = true;
            try {
                const result = await action();
                if (structural && section.isConnected) {
                    const wrapper = document.createElement('div');
                    wrapper.innerHTML = libraryHtml(library, options);
                    const replacement = wrapper.firstElementChild;
                    section.replaceWith(replacement);
                    bindLibrary(replacement, options);
                    window.serialArmStudio?.enhanceSelects();
                    if (result?.createdId)
                        replacement.querySelector(`[data-station-record="${result.createdId}"] > summary`)?.focus();
                }
                if (structural) onChange?.(result?.createdId || stationId);
            } catch (error) {
                errors.textContent = error.message || String(error);
                errors.hidden = false;
            }
        };
        const toggle = section.querySelector('[data-station-new]');
        const createForm = section.querySelector('[data-station-create]');
        if (toggle && createForm) {
            toggle.disabled = !canEdit();
            toggle.onclick = () => {
                createForm.hidden = !createForm.hidden;
                toggle.setAttribute('aria-expanded', String(!createForm.hidden));
                if (!createForm.hidden) createForm.elements.name.focus();
            };
            createForm.onsubmit = event => {
                event.preventDefault();
                return submit(() => {
                    if (!canEdit()) throw new Error(tr('当前无法新建组合', 'Cannot create a robot group now'));
                    return { createdId: create(createForm.elements.name.value.trim()) };
                });
            };
        }
        for (const record of section.querySelectorAll('[data-station-record]')) {
            const stationId = record.dataset.stationRecord;
            if (!picker) record.ontoggle = () => record.open ? openStations.add(stationId) : openStations.delete(stationId);
            record.querySelectorAll('[data-station-open]').forEach(button => {
                button.onclick = () => submit(() => onOpen?.(stationId, button.dataset.stationOpen), stationId, false);
            });
            if (picker) continue;
            record.querySelectorAll('[data-station-mount-open]').forEach(button => {
                button.onclick = () => submit(() => onMount?.(stationId, button.dataset.stationMountOpen), stationId, false);
            });
            bindMemberForm(record, stationId, library, canEdit, submit);
            const canEditDevice = deviceId => get(stationId)?.groups
                .filter(group => group.model === deviceId).every(group => canEdit(stationId, group.id));
            record.querySelectorAll('[data-station-merge-device]').forEach(button => {
                const deviceId = button.dataset.stationMergeDevice;
                button.disabled = !canEdit(stationId);
                button.onclick = () => {
                    if (canEdit(stationId)) return onMerge?.(stationId, deviceId);
                };
            });
            record.querySelectorAll('[data-station-remove-device]').forEach(button => {
                const deviceId = button.dataset.stationRemoveDevice;
                button.disabled = !canEditDevice(deviceId);
                button.onclick = () => submit(() => {
                    if (!canEditDevice(deviceId))
                        throw new Error(tr('请先断开此设备，再从组合移除', 'Disconnect the device before removing it from this robot group'));
                    change(stationId, station => {
                        station.members = station.members.filter(member => member.device !== deviceId);
                    });
                }, stationId);
            });
        }
        if (picker) return;
        bindMenu(section.querySelector('#station-menu'), section.querySelectorAll('[data-station-menu]'), {
            canRemove: button => canEdit(button.dataset.stationMenu),
            onRemove: async button => {
                const stationId = button.dataset.stationMenu;
                const station = get(stationId);
                if (!station || !canEdit(stationId)) return;
                if (station.models.length && !await confirmRemove(station)) return;
                return submit(() => {
                    if (!canEdit(stationId))
                        throw new Error(tr('请先断开组合的所有运行会话', 'Disconnect all sessions before deleting this robot group'));
                    const data = registry();
                    data.combinations = data.combinations.filter(item => item.id !== stationId);
                    save(data);
                    openStations.delete(stationId);
                }, stationId);
            }
        });
    }

    function groupModel(station, groupId) {
        const group = station?.groups.find(item => item.id === groupId);
        return group && station.models.find(item => item.id === group.model);
    }

    function mountHtml(station, groupId) {
        const model = groupModel(station, groupId);
        if (!model || station.standalone) return '';
        const mount = model.mount || origin();
        const axes = [
            ['x', 'X', mount.xyz[0]], ['y', 'Y', mount.xyz[1]], ['z', 'Z', mount.xyz[2]],
            ...['Roll', 'Pitch', 'Yaw'].map((label, i) => [label.toLowerCase(), label, mount.rpy[i] * (180 / Math.PI)])
        ];
        return `<section class="studio-station-mount workspace-section" data-station-mount>
            <div class="workspace-section-head">
                <h2 data-station-mount-title tabindex="-1">${tr('安装位姿', 'Mounting pose')}</h2>
                <span>${escape(station.name)} / ${escape(model.label)}</span>
            </div>
            <p class="hint">${tr('模型根坐标系相对组合原点的位姿，平移用米，转角用度', 'Model root pose in the robot group frame, using metres and degrees')}</p>
            <form data-station-mount-form>
                ${[tr('平移 / m', 'Translation / m'), tr('旋转 / °', 'Rotation / °')].map((unit, group) => `
                    <fieldset class="studio-mount-group"><legend>${unit}</legend>
                        <div class="studio-station-mount-fields">${axes.slice(group*3, group*3+3).map(([name, label, value]) => `
                            <label class="field"><span>${label}</span>
                                <input type="text" inputmode="decimal" name="${name}" required value="${escape(value)}">
                            </label>`).join('')}</div>
                    </fieldset>`).join('')}
                <div class="actions">
                    <button type="submit" class="button">${tr('保存安装位姿', 'Save mounting pose')}</button>
                    <p class="hint" data-station-mount-status role="status">${model.mount ? tr('已设置', 'Placement set') : tr('待设置', 'Placement pending')}</p>
                </div>
            </form>
        </section>`;
    }

    function mountForm(root) {
        return root?.matches?.('[data-station-mount-form]') ? root : root?.querySelector('[data-station-mount-form]');
    }

    function refreshMount(root, { stationId, groupId, canEdit }) {
        const form = mountForm(root);
        if (!form) return false;
        const station = get(stationId);
        const model = groupModel(station, groupId);
        const lock = !model || canEdit?.(stationId, groupId) === false;
        const mode = !model ? 'missing' : lock ? 'connected' : 'editable';
        const previous = form.dataset.stationMountMode;
        for (const field of form.querySelectorAll('input, button[type="submit"]')) {
            if (field.disabled !== lock) field.disabled = lock;
        }
        if (previous !== mode) {
            form.dataset.stationMountMode = mode;
            const status = form.querySelector('[data-station-mount-status]');
            if (!model) status.textContent = tr('模型已从组合中移除', 'The model was removed from the robot group');
            else if (lock) status.textContent = tr('请先断开此模型的所有运行会话', 'Disconnect all sessions for this model before changing its pose');
            else status.textContent = model.mount ? tr('已设置', 'Placement set') : tr('待设置', 'Placement pending');
        }
        return !lock;
    }

    function bindMount(root, options) {
        const { stationId, groupId, onChange } = options;
        const form = mountForm(root);
        if (!form) return;
        refreshMount(form, options);
        const status = form.querySelector('[data-station-mount-status]');
        form.onsubmit = event => {
            event.preventDefault();
            if (!refreshMount(form, options)) return;
            try {
                const values = ['x', 'y', 'z', 'roll', 'pitch', 'yaw'].map(name => {
                    const text = form.elements[name].value.trim();
                    return /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/.test(text) ? Number(text) : NaN;
                });
                if (!values.every(Number.isFinite))
                    throw new Error(tr('请填写六项有效数值', 'Enter six valid numbers'));
                change(stationId, (current, data) => {
                    const model = groupModel(get(stationId, data), groupId);
                    current.members.find(member => member.device === model.id).mount = {
                        xyz:values.slice(0, 3),
                        rpy:values.slice(3).map(value => value * (Math.PI / 180))
                    };
                });
                status.textContent = tr('位姿已保存', 'Mounting pose saved');
                onChange?.(stationId, groupId);
            } catch (error) {
                status.textContent = error.message || String(error);
            }
        };
    }

    window.serialArmStations = { list, get, devices, ensureDevice, updateProfileChains, convertDevice,
        validateName, create, libraryHtml, bindLibrary, mountHtml, bindMount, refreshMount, saveGroupConfig };
})();
