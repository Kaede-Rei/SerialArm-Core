'use strict';

(() => {
    const storageKey = 'serialarm.robot-stations.v1';
    const openStations = new Set();
    const tr = (zh, en) => document.documentElement.lang === 'en' ? en : zh;
    const escape = value => String(value ?? '').replace(/[&<>"']/g, symbol =>
        ({ '&':'&amp;', '<':'&lt;', '>':'&gt;', '"':'&quot;', "'":'&#39;' })[symbol]);
    const normalizedName = name => name.trim().toLocaleLowerCase();
    const origin = () => ({ xyz:[0, 0, 0], rpy:[0, 0, 0] });

    function list() {
        const saved = localStorage.getItem(storageKey);
        if (!saved) return [];
        try {
            const entries = JSON.parse(saved);
            return Array.isArray(entries) ? entries : [];
        } catch { return []; }
    }

    function get(id) {
        return list().find(station => station.id === id) || null;
    }

    function save(stations) {
        localStorage.setItem(storageKey, JSON.stringify(stations));
    }

    function change(stationId, edit) {
        const stations = list();
        const station = stations.find(item => item.id === stationId);
        if (!station) throw new Error(tr('机械臂组合已移除', 'This robot group was removed'));
        const result = edit(station);
        save(stations);
        return result;
    }

    function saveGroupConfig(stationId, groupId, config) {
        return change(stationId, station => {
            const group = station.groups.find(item => item.id === groupId);
            if (!group) throw new Error(tr('操作对象已移除', 'This control group was removed'));
            for (const key of ['serial_port', 'baudrate', 'bus']) {
                if (Object.hasOwn(config, key)) group.config[key] = config[key];
            }
            return group;
        });
    }

    function profileConfig(item) {
        return {
            profile:item.profile, profile_file:item.source === 'builtin' ? '' : item.profile_file,
            resource_paths:item.resource_paths || '', serial_port:'', baudrate:'', bus:''
        };
    }

    function availableLabel(name, items) {
        if (!items.some(item => normalizedName(item.label) === normalizedName(name))) return name;
        let suffix = 2;
        while (items.some(item => normalizedName(item.label) === normalizedName(name + ' ' + suffix))) suffix++;
        return name + ' ' + suffix;
    }

    async function modelIdentity(config) {
        const info = await window.serialArm.request('inspect', config);
        const identity = info.model_identity;
        if (!identity?.urdf_sha256)
            throw new Error(tr('此 Profile 缺少可读取的 URDF', 'This Profile has no readable URDF'));
        if (!Array.isArray(identity.joint_names) || !identity.joint_names.length)
            throw new Error(tr('请先在 Profile 中配置受控关节', 'Configure the controlled joints in the Profile first'));
        return identity;
    }

    async function sharingProblem(station, model, identity, inspect = modelIdentity) {
        const groups = station.groups.filter(group => group.model === model.id);
        const [modelInfo, ...groupInfo] = await Promise.all([
            inspect(model.config), ...groups.map(group => inspect(group.config))
        ]);
        if (identity.urdf_sha256 !== modelInfo.urdf_sha256)
            return tr('该 Profile 与所选模型使用的 URDF 不同', 'This Profile uses a different URDF from the selected model');
        const joints = new Set(identity.joint_names);
        if (groupInfo.some(other => other.joint_names.some(name => joints.has(name))))
            return tr('所选模型已有成员控制这些关节', 'Another member already controls these joints in this model');
        return '';
    }

    async function addMember(station, item, fields, canEdit) {
        const config = profileConfig(item);
        const target = fields.get('model');
        const shared = target && station.models.find(model => model.id === target);
        if (target && !shared) throw new Error(tr('共用模型已移除', 'The shared model was removed'));
        const identity = await modelIdentity(config);
        if (shared) {
            const problem = await sharingProblem(station, shared, identity);
            if (problem) throw new Error(problem);
        }
        if (!canEdit(station.id))
            throw new Error(tr('请先断开相关设备，再修改组合成员', 'Disconnect the affected devices before editing the robot group'));

        change(station.id, latest => {
            if (JSON.stringify(latest.groups) !== JSON.stringify(station.groups) ||
                JSON.stringify(latest.models) !== JSON.stringify(station.models))
                throw new Error(tr('组合已更新，请重新添加设备', 'The robot group changed, add the device again'));
            const authoredGroupLabel = fields.get('group-label').trim();
            const label = authoredGroupLabel || availableLabel(item.profile, latest.groups);
            if (latest.groups.some(group => normalizedName(group.label) === normalizedName(label)))
                throw new Error(tr('成员名称已存在', 'This member name is already in use'));
            let model = latest.models.find(entry => entry.id === shared?.id);
            if (model) {
                const modelLabel = fields.get('shared-label')?.trim() || model.label;
                if (latest.models.some(other => other.id !== model.id && normalizedName(other.label) === normalizedName(modelLabel)))
                    throw new Error(tr('共用模型名称已存在', 'This shared model name is already in use'));
                model.label = modelLabel;
            } else {
                model = {
                    id:crypto.randomUUID(), label:availableLabel(label, latest.models),
                    config, mount:latest.models.length ? null : origin()
                };
                latest.models.push(model);
            }
            latest.groups.push({ id:crypto.randomUUID(), label, model:model.id, config });
        });
    }

    function modelRows(station, { picker, activeGroupId }) {
        return station.models.map(model => {
            const groups = station.groups.filter(group => group.model === model.id);
            if (!groups.length) return '';
            const showModelName = groups.length !== 1 || model.label !== groups[0].label;
            const placementLabel = model.mount ? tr('安装位姿', 'Mounting pose') : tr('设置安装位姿', 'Set mounting pose');
            const placementGroup = groups.find(group => group.id === activeGroupId) || groups[0];
            const placementAction = picker ? '' : `<button type="button" class="button studio-station-row-action" data-station-mount-open="${escape(placementGroup.id)}"
                aria-label="${escape(model.label + ' / ' + placementLabel)}">${placementLabel}</button>`;
            return `<li class="studio-station-model">
                ${showModelName ? `<div class="studio-station-model-heading">
                    <strong>${escape(model.label)}</strong>${placementAction}
                </div>` : ''}
                <ul class="studio-station-members">${groups.map(group => {
                    const current = group.id === activeGroupId;
                    return `<li class="studio-station-member">
                    <button type="button" class="button studio-station-member-open" data-station-open="${escape(group.id)}" ${current ? 'aria-current="true"' : ''}>
                        <span class="studio-station-member-label">
                            <strong>${escape(group.label)}</strong>
                            <small>${escape(group.config.profile)}</small>
                        </span>${current ? `<small>${tr('当前', 'Current')}</small>` : ''}
                    </button>
                    ${showModelName ? '' : placementAction}
                    ${picker ? '' : `<button type="button" class="button studio-station-row-action" data-station-remove-group="${escape(group.id)}"
                        aria-label="${escape(tr('移除 ', 'Remove ') + group.label)}">${tr('移除', 'Remove')}</button>`}
                </li>`;
                }).join('')}</ul>
            </li>`;
        }).join('');
    }

    function addMemberForm(library, icon) {
        if (!library?.length) return `<p class="hint">${tr('导入 Profile 后即可添加组合成员', 'Import a Profile to add robot group members')}</p>`;
        const profiles = library.map(item => `<option value="${escape(item.id)}">${escape(item.profile)}</option>`).join('');
        return `<details class="studio-station-add-details">
            <summary>${icon('plus')}${tr('添加成员', 'Add member')}</summary>
            <form class="studio-station-member-form" data-station-add>
                <label class="field"><span>Profile</span><select name="profile" aria-label="Profile" required>
                    <option value="">${tr('选择 Profile', 'Select a Profile')}</option>${profiles}
                </select></label>
                <label class="field"><span>${tr('成员名称', 'Member name')}</span>
                    <input name="group-label" maxlength="80" placeholder="${tr('默认使用 Profile 名称', 'Defaults to the Profile name')}">
                </label>
                <details class="studio-station-sharing" data-station-sharing hidden>
                    <summary>${tr('共用已有模型', 'Use an existing model')}</summary>
                    <div class="studio-station-sharing-fields">
                        <label class="field"><span>${tr('共用模型', 'Shared model')}</span><select name="model" disabled></select></label>
                        <label class="field" data-station-model-name hidden><span>${tr('共用模型名称', 'Shared model name')}</span>
                            <input name="shared-label" maxlength="80" disabled>
                        </label>
                    </div>
                </details>
                <div class="studio-station-form-actions"><button type="submit" class="button primary">${tr('添加成员', 'Add member')}</button></div>
            </form>
        </details>`;
    }

    function libraryHtml(library, { picker = false, activeGroupId, icon } = {}) {
        const stations = list().filter(station => !picker || station.groups.length);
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
                const current = station.groups.some(group => group.id === activeGroupId);
                const open = current || (!picker && openStations.has(station.id));
                return `<article class="studio-station-card">
                    <details class="studio-station-record" data-station-record="${escape(station.id)}" ${open ? 'open' : ''}>
                        <summary><strong>${escape(station.name)}</strong><span>${tr(station.groups.length + ' 个成员', station.groups.length + (station.groups.length === 1 ? ' member' : ' members'))}</span></summary>
                        <div class="studio-station-record-body">
                            ${station.models.length ? `<ul class="studio-station-models">${modelRows(station, { picker, activeGroupId })}</ul>` : ''}
                            ${picker ? '' : addMemberForm(library, icon)}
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

    function bindModelChoices(form, stationId, library) {
        const sharing = form.querySelector('[data-station-sharing]');
        const model = form.elements.model;
        const modelName = form.elements['shared-label'];
        const nameField = form.querySelector('[data-station-model-name]');
        let candidates = [];
        let generation = 0;

        model.onchange = () => {
            const selected = candidates.find(item => item.id === model.value);
            nameField.hidden = model.disabled || !selected;
            modelName.disabled = nameField.hidden;
            modelName.value = selected?.label || '';
        };
        const updateSharing = () => {
            model.disabled = !sharing.open || sharing.hidden;
            model.required = !model.disabled;
            if (model.disabled) model.value = '';
            model.onchange();
        };
        sharing.ontoggle = updateSharing;

        const profile = form.elements.profile;
        profile.onchange = async () => {
            const request = ++generation;
            const station = get(stationId);
            const item = library.find(entry => entry.id === profile.value);
            candidates = [];
            sharing.hidden = true;
            sharing.open = false;
            model.replaceChildren();
            updateSharing();
            if (!station?.models.length || !item) return;

            const identities = new Map();
            const inspect = config => {
                const key = JSON.stringify(config);
                if (!identities.has(key)) identities.set(key, modelIdentity(config));
                return identities.get(key);
            };
            const identity = await inspect(profileConfig(item)).catch(() => null);
            if (!identity || request !== generation || !form.isConnected) return;
            const matches = await Promise.allSettled(station.models.map(async entry =>
                await sharingProblem(station, entry, identity, inspect) ? null : entry));
            if (request !== generation || !form.isConnected) return;
            candidates = matches.flatMap(result => result.status === 'fulfilled' && result.value ? [result.value] : []);
            if (!candidates.length) return;
            model.replaceChildren(new Option(tr('选择共用模型', 'Select a shared model'), ''),
                ...candidates.map(entry => new Option(entry.label, entry.id)));
            sharing.hidden = false;
        };
    }

    function bindLibrary(root, options) {
        const { library, picker = false, onOpen, onMount, onChange, onBack, bindMenu, confirmRemove } = options;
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
                if (structural) onChange?.(result?.createdId || stationId, result?.removedGroupIds);
            } catch (error) {
                errors.textContent = error.message || String(error);
                errors.hidden = false;
            }
        };
        const toggle = section.querySelector('[data-station-new]');
        const create = section.querySelector('[data-station-create]');
        if (toggle && create) {
            toggle.disabled = !canEdit();
            toggle.onclick = () => {
                create.hidden = !create.hidden;
                toggle.setAttribute('aria-expanded', String(!create.hidden));
                if (!create.hidden) create.elements.name.focus();
            };
            create.onsubmit = event => {
                event.preventDefault();
                return submit(() => {
                    if (!canEdit()) throw new Error(tr('当前无法新建组合', 'Cannot create a robot group now'));
                    const name = create.elements.name.value.trim();
                    if (!name) throw new Error(tr('请输入组合名称', 'Enter a robot group name'));
                    const stations = list();
                    if (stations.some(station => normalizedName(station.name) === normalizedName(name)))
                        throw new Error(tr('组合名称已存在', 'This robot group name is already in use'));
                    const station = { id:crypto.randomUUID(), name, models:[], groups:[] };
                    save([...stations, station]);
                    openStations.add(station.id);
                    return { createdId: station.id };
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
            const form = record.querySelector('[data-station-add]');
            if (form) {
                const saveButton = form.querySelector('button[type="submit"]');
                bindModelChoices(form, stationId, library);
                saveButton.disabled = !canEdit(stationId);
                form.onsubmit = async event => {
                    event.preventDefault();
                    if (saveButton.disabled) return;
                    saveButton.disabled = true;
                    try {
                        await submit(async () => {
                            const station = get(stationId);
                            if (!station || !canEdit(stationId))
                                throw new Error(tr('请先断开相关设备，再修改组合成员', 'Disconnect the affected devices before editing the robot group'));
                            const fields = new FormData(form);
                            const item = library.find(entry => entry.id === fields.get('profile'));
                            if (!item) throw new Error(tr('请选择已登记的 Profile', 'Select a registered Profile'));
                            await addMember(station, item, fields, canEdit);
                        }, stationId);
                    } finally { saveButton.disabled = !canEdit(stationId); }
                };
            }
            record.querySelectorAll('[data-station-remove-group]').forEach(button => {
                const groupId = button.dataset.stationRemoveGroup;
                button.disabled = !canEdit(stationId, groupId);
                button.onclick = () => submit(() => {
                    if (!canEdit(stationId, groupId))
                        throw new Error(tr('请先断开此设备，再移除操作对象', 'Disconnect this device before removing its control group'));
                    change(stationId, station => {
                        station.groups = station.groups.filter(group => group.id !== groupId);
                        station.models = station.models.filter(model => station.groups.some(group => group.model === model.id));
                    });
                    return { removedGroupIds: [groupId] };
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
                if (station.groups.length && !await confirmRemove(station)) return;
                return submit(() => {
                    if (!canEdit(stationId))
                        throw new Error(tr('请先断开组合的所有运行会话', 'Disconnect all sessions before deleting this robot group'));
                    const stations = list();
                    const current = stations.find(item => item.id === stationId);
                    if (!current) return;
                    save(stations.filter(item => item.id !== stationId));
                    openStations.delete(stationId);
                    return { removedGroupIds: current.groups.map(group => group.id) };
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
        if (!model) return '';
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
                <div class="studio-station-mount-fields">${axes.map(([name, label, value], i) => `<label class="field">
                    <span>${label} ${i < 3 ? '(m)' : '(°)'}</span>
                    <input type="text" inputmode="decimal" name="${name}" required value="${escape(value)}">
                </label>`).join('')}</div>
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
                change(stationId, current => {
                    const modelId = current.groups.find(group => group.id === groupId).model;
                    current.models.find(model => model.id === modelId).mount = {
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

    window.serialArmStations = { list, get, libraryHtml, bindLibrary, mountHtml, bindMount, refreshMount, saveGroupConfig };
})();
