'use strict';

const scopedMethods = /^(?:status$|logs$|start$|stop$|input$|resize$|workbench_|readiness(?:$|_)|geometry_|pose_library$|trajectory_|calibration_|model_calibration_)/;
const existingSessionMethods = new Set(['workbench_request', 'workbench_stop', 'input', 'resize', 'stop']);

function hasRuntimeSession(runtime) {
    return ['running', 'stopping'].includes(runtime.session.state);
}

class WorkspaceRuntimes {
    constructor(primary, create, emit) {
        this.primary = primary;
        this.create = create;
        this.emit = emit;
        this.workers = new Map();
    }

    all() {
        return [this.primary, ...this.workers.values()];
    }

    open(group) {
        const worker = this.create(group);
        this.workers.set(group, worker);
        worker.on('event', event => {
            if (event.event === 'backend_ready' || this.workers.get(group) !== worker) return;
            this.emit({ ...event, workspace_group: group, ...(worker.dead ? {
                session_id: worker.session.session_id, workspace_backend_unavailable: true
            } : {}) });
        });
        // An unready bridge has never received a runtime request. Release it
        // after startup failure so retrying a connection can start a fresh one.
        worker.ready.catch(async () => {
            try { await worker.forceClose(); }
            catch { return; }
            if (this.workers.get(group) === worker) this.workers.delete(group);
        });
        return worker;
    }

    async request(method, params, { allowNew = true } = {}) {
        const { workspace_group: group, workspace_session_id: sessionId, ...payload } = params;
        if (group == null || !scopedMethods.test(method)) {
            return method === 'logs' ? this.primary.output : this.primary.request(method, payload);
        }
        if (typeof group !== 'string' || !/^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$/.test(group)) {
            throw new Error('操作对象标识无效 / Invalid operation target');
        }

        let worker = this.workers.get(group);
        if (method === 'logs') return worker?.output || '';
        if (!worker && (sessionId != null || existingSessionMethods.has(method))) {
            throw new Error('此操作对象尚未连接，请重新连接 / Connect this operation target first');
        }
        if (!worker && !allowNew) throw new Error('应用正在退出 / Application shutdown is already in progress');
        worker ||= this.open(group);
        await worker.ready;
        if (sessionId != null && sessionId !== (worker.session.session_id || worker.session.pid)) {
            throw new Error('操作对象的会话已变更，请重试 / The operation target session has changed');
        }
        if (worker.dead && (method === 'workbench_stop' || method === 'stop') && payload.force === true) {
            await worker.forceClose();
            const exited = { ...worker.session, event: 'session', state: 'exited', force_stop_unverified: true };
            this.workers.delete(group);
            this.emit({ ...exited, workspace_group: group });
            return exited;
        }
        return worker.request(method, payload);
    }
}

module.exports = { WorkspaceRuntimes, hasRuntimeSession };
