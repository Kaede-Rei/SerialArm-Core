'use strict';
// Keep live views mounted while panels resize and change docks.
(() => {
    const storageKey = 'serialarm-studio-layout-v1';
    const navigationDrawerWidth = 1120;
    const defaults = {nav:208, tree:224, inspector:350, reference:420, referenceHeight:334};
    let saved = {};
    try { saved = JSON.parse(localStorage.getItem(storageKey) || '{}'); } catch { /* Use the standard layout when local preferences are unavailable. */ }
    const prefs = {widths:{...defaults,...saved?.widths}, focus:saved?.focus === true, workspaces:saved?.workspaces || {}, modelTreeDetached:saved?.modelTreeDetached === true, inspector:saved?.inspector !== false};
    for (const key of Object.keys(defaults)) if (!Number.isFinite(prefs.widths[key])) prefs.widths[key] = defaults[key];
    let options = {}, drag = null, compactPane = '', workspaceFocus = false, layoutKey = '', resizeFrame = 0, navigationDrawer = false;
    let previewScroll = 0;
    const actual = {}, ranges = {}, observed = new Set();
    const $ = selector => document.querySelector(selector);
    const text = (zh,en) => options.language === 'en' ? en : zh;
    const clamp = (value,min,max) => Math.max(min,Math.min(max,value));
    const remember = () => { try { localStorage.setItem(storageKey,JSON.stringify(prefs)); } catch { /* The current session remains adjustable without persistence. */ } };
    const notifyResize = () => options.resize?.();
    function workspacePrefs() {
        const key = options.key || 'workspace';
        return prefs.workspaces[key] ||= {dock:'side',open:options.previewDefault===true};
    }
    function separator(name,label) {
        const node = document.createElement('div');
        node.className = 'studio-layout-divider'; node.dataset.layoutSplit = name;
        node.setAttribute('role','separator'); node.tabIndex = 0;
        node.setAttribute('aria-label',label); node.setAttribute('aria-orientation','vertical');
        node.title = text('拖动调整；方向键微调，Shift 加速，Home 或双击复位，Esc 取消拖动','Drag to resize; arrow keys adjust, Shift speeds up, Home or double-click resets, Esc cancels dragging');
        return node;
    }
    function action(name,label) {
        const button = document.createElement('button'); button.type = 'button';
        button.className = 'button studio-layout-button'; button.dataset.layoutAction = name;
        button.textContent = label; return button;
    }
    function setRange(name,min,max) {
        ranges[name] = [min,Math.max(min,max)];
        actual[name] = clamp(prefs.widths[name],...ranges[name]);
        document.querySelectorAll(`[data-layout-split="${name}"]`).forEach(node => {
            node.setAttribute('aria-valuemin',String(Math.round(min)));
            node.setAttribute('aria-valuemax',String(Math.round(ranges[name][1])));
            node.setAttribute('aria-valuenow',String(Math.round(actual[name])));
            node.setAttribute('aria-valuetext',`${Math.round(actual[name])} px`);
        });
        return actual[name];
    }
    function ensureShell() {
        const sidebar = $('.studio-shell-sidebar'), body = sidebar?.parentElement;
        if (!sidebar || !body) return;
        sidebar.id = 'studio-navigation';
        if (!body.querySelector(':scope > [data-layout-split="nav"]')) sidebar.after(separator('nav',text('主导航宽度','Main navigation width')));
        const titlebar = $('.titlebar');
        if (titlebar && !titlebar.querySelector('[data-layout-action="focus"]')) {
            const button = document.createElement('button');
            button.type = 'button';
            button.className = 'studio-nav-toggle';
            button.dataset.layoutAction = 'focus';
            button.setAttribute('aria-controls',sidebar.id);
            button.innerHTML = wbIcon('panel-left');
            titlebar.prepend(button);
        }
        if (!body.querySelector(':scope > .studio-nav-backdrop')) {
            const backdrop = document.createElement('div');
            backdrop.className = 'studio-nav-backdrop';
            backdrop.setAttribute('aria-hidden','true');
            backdrop.hidden = true;
            backdrop.onclick = () => closeNavigationDrawer();
            sidebar.after(backdrop);
        }
        body.dataset.layoutShell = 'true';
        if (!observed.has(body)) { observer.observe(body); observed.add(body); }
    }
    function ensureModel() {
        const grid = $('.model-workspace'), tree = grid?.querySelector('.model-tree'), inspector = grid?.querySelector('.model-inspector');
        if (!grid || !tree || !inspector) return;
        if (!grid.querySelector('[data-layout-split="tree"]')) tree.after(separator('tree',text('模型对象树宽度','Model tree width')));
        if (!grid.querySelector('[data-layout-split="inspector"]')) inspector.before(separator('inspector',text('模型检视器宽度','Model inspector width')));
        const toolbar = $('.model-tools');
        if (toolbar && !toolbar.querySelector('.studio-layout-model-tools')) {
            const tools = document.createElement('div'); tools.className = 'studio-layout-tools studio-layout-model-tools';
            tools.append(action('tree',text('对象树','Objects')),action('inspector',text('检视器','Inspector')));
            tools.append(...toolbar.querySelectorAll('.model-display-options'));
            toolbar.append(tools);
        }
        grid.dataset.layoutModel = 'true';
        if (!observed.has(grid)) { observer.observe(grid); observed.add(grid); }
    }
    function ensureWorkspace(workspace,preview,task) {
        const layout = workspace?.querySelector('.studio-workspace-layout');
        if (!layout || !preview || !task) return null;
        if (preview.parentElement !== layout) layout.prepend(preview);
        if (!layout.querySelector(':scope > .studio-layout-divider')) {
            const split = separator('reference',text('模型对照宽度','Model reference width')); preview.after(split);
        }
        const summary = preview.querySelector(':scope > summary');
        if (summary && !summary.querySelector('.studio-layout-tools')) {
            const controls = document.createElement('span'); controls.className = 'studio-layout-tools';
            controls.append(action('dock',text('下方停靠','Dock below')),action('model-focus',text('放大','Expand')),action('preview-close',text('收起模型','Hide model'))); summary.append(controls);
        }
        if (!preview.dataset.layoutBound) {
            preview.dataset.layoutBound = 'true';
            preview.dataset.layoutPreviewManaged = '';
            layout.dataset.layoutPreviewManaged = '';
            summary.addEventListener('click', event => {
                if (event.target.closest('button,a,input,select,textarea')) return;
                event.preventDefault();
                toggleWorkspacePreview(preview);
            });
            preview.addEventListener('toggle', () => {
                if (!preview.isConnected || preview.dataset.layoutSync === 'true') return;
                if (workspacePrefs().open === preview.open) return;
                if (!preview.open) workspaceFocus = false;
                workspacePrefs().open = preview.open; remember(); sync(); options.onPreviewChange?.();
            });
        }
        const page = layout.closest('.studio-page'), header = page?.querySelector(':scope > .page-head');
        const slot = document.querySelector('[data-ref-toggle-slot]');
        const existing = page?.querySelector('[data-layout-action="preview-toggle"]') || slot?.querySelector('[data-layout-action="preview-toggle"]');
        if (slot && existing && !slot.contains(existing)) slot.replaceChildren(existing);
        if (slot && !existing) slot.append(action('preview-toggle',text('模型对照','Model reference')));
        if (header && !slot && !existing) {
            let actions = header.querySelector('.page-head-actions');
            if (!actions) {
                actions = document.createElement('div'); actions.className = 'page-head-actions';
                actions.setAttribute('role','group');
                actions.setAttribute('aria-label',text('页面操作','Page actions'));
                header.append(actions);
            }
            const button = action('preview-toggle',text('显示模型','Show model'));
            button.classList.remove('studio-layout-button');
            actions.append(button);
        }
        layout.dataset.layoutReady = 'true';
        for (const node of [workspace, layout.closest('.studio-page-body')]) {
            if (node && !observed.has(node)) { observer.observe(node); observed.add(node); }
        }
        return layout;
    }
    function clearNavigationPresentation(body) {
        window.serialArmStudio.clearGeometry(body);
        delete body.dataset.layoutNavMoving;
    }
    function syncShell(animate = false) {
        const body = $('[data-layout-shell]'), sidebar = body?.querySelector('.studio-shell-sidebar');
        if (!body || !sidebar) return;
        const narrow = body.clientWidth < navigationDrawerWidth;
        if (!narrow) navigationDrawer = false;
        const mode = narrow ? (navigationDrawer ? 'drawer' : 'rail') : (prefs.focus ? 'rail' : 'expanded');
        const variant = narrow ? 'drawer' : 'inline';
        const previousMode = body.dataset.layoutNav;
        const width = setRange('nav',176,Math.min(360,body.clientWidth - 520));
        const expandedWidth = `${width}px`;
        if (body.dataset.layoutNavMoving && (body.dataset.layoutNavMoving !== variant
            || body.style.getPropertyValue('--studio-nav-expanded-width') !== expandedWidth
            || !animate && previousMode !== mode)) clearNavigationPresentation(body);

        const motion = window.serialArmStudio;
        const separator = body.querySelector(':scope > [data-layout-split="nav"]');
        const spring = animate && previousMode && previousMode !== mode && !motion.motionReduced();
        const properties = spring ? [
            ['--studio-nav-width',sidebar.getBoundingClientRect().width,
                mode === 'rail' ? parseFloat(getComputedStyle(body).getPropertyValue('--studio-nav-rail')) : width],
        ] : [];
        if (spring && !narrow) properties.push([
            '--studio-nav-divider-width',separator.getBoundingClientRect().width,mode === 'expanded' ? 8 : 0,
        ]);
        if (spring) body.dataset.layoutNavMoving = variant;
        body.style.setProperty('--studio-nav-expanded-width',expandedWidth);
        body.dataset.layoutNav = mode;

        const backdrop = body.querySelector('.studio-nav-backdrop');
        backdrop.hidden = mode !== 'drawer' && body.dataset.layoutNavMoving !== 'drawer';
        backdrop.inert = mode !== 'drawer';
        separator.inert = mode !== 'expanded' || !!body.dataset.layoutNavMoving;
        body.querySelector('.content-wrap').inert = mode === 'drawer';
        const button = $('[data-layout-action="focus"]');
        const expanded = mode !== 'rail';
        const label = expanded ? text('收起导航','Collapse navigation') : text('展开导航','Expand navigation');
        button.title = label;
        button.setAttribute('aria-label',label);
        button.setAttribute('aria-expanded',String(expanded));
        if (spring) motion.springGeometry(body,properties,() => {
            clearNavigationPresentation(body);
            backdrop.hidden = mode !== 'drawer';
            separator.inert = mode !== 'expanded';
            notifyResize();
        });
    }
    function closeNavigationDrawer(restoreFocus = true) {
        if (!navigationDrawer) return;
        const button = $('[data-layout-action="focus"]');
        const sidebar = $('.studio-shell-sidebar');
        const focusWasInside = sidebar?.contains(document.activeElement);
        navigationDrawer = false;
        syncShell(true);
        if (restoreFocus || focusWasInside) button?.focus({preventScroll:true});
    }
    function syncModel() {
        const grid = $('[data-layout-model]'); if (!grid) return;
        const compact = grid.clientWidth < 790, width = grid.clientWidth;
        const canvasMin = 296, divider = 8;
        const tree = setRange('tree',168,compact ? Math.max(168,width - 72) : Math.min(360,width - (prefs.inspector ? 244 + divider : 0) - divider - canvasMin));
        const inspector = setRange('inspector',244,compact ? Math.max(244,width - 72) : Math.min(480,width - (prefs.modelTreeDetached ? tree + divider : 0) - divider - canvasMin));
        grid.dataset.layoutCompact = String(compact);
        grid.dataset.layoutTree = String(compact ? compactPane === 'tree' : prefs.modelTreeDetached);
        grid.dataset.layoutInspector = String(compact ? compactPane === 'inspector' : prefs.inspector);
        grid.style.setProperty('--layout-tree',`${tree}px`); grid.style.setProperty('--layout-inspector',`${inspector}px`);
        if (!compact) grid.style.gridTemplateColumns = `${prefs.modelTreeDetached?`${tree}px 8px`:'0 0'} minmax(0,1fr) ${prefs.inspector?`8px ${inspector}px`:'0 0'}`;
        else grid.style.gridTemplateColumns = 'minmax(0,1fr)';
        for (const name of ['tree','inspector']) {
            const button = $(`[data-layout-action="${name}"]`);
            const shown=grid.dataset[name === 'tree' ? 'layoutTree' : 'layoutInspector'];
            button?.setAttribute('aria-pressed',shown);
            const panel=grid.querySelector(':scope > .model-'+name);
            if (panel) panel.inert=shown==='false';
        }
        window.workbenchModel?.layout(grid);
    }
    function syncWorkspace(workspace,preview,task,nextOptions) {
        if (nextOptions) options = {...options,...nextOptions};
        const layout = ensureWorkspace(workspace,preview,task); if (!layout) return;
        const key = options.key || 'workspace';
        if (key !== layoutKey) {
            if (preview.hasAttribute('data-layout-preview-moving')) clearPreviewPresentation(preview);
            workspaceFocus = false; previewScroll = 0; layoutKey = key;
        }
        const setting = workspacePrefs(), width = layout.clientWidth;
        const taskMinimum = options.taskMinimum || 590;
        const paneSpacing = 20;
        const sideMinimum = Math.max(900,taskMinimum + 260 + paneSpacing);
        const dock = width < sideMinimum ? 'bottom' : setting.dock === 'bottom' ? 'bottom' : 'side';
        const compact = dock === 'bottom' && window.innerHeight < 820;
        workspace.dataset.layoutDensity = compact ? 'compact' : 'normal';
        if (preview.dataset.layoutKey !== key) {
            preview.dataset.layoutKey = key;
            preview.dataset.layoutSync = 'true'; preview.open = setting.open !== false;
            queueMicrotask(() => { delete preview.dataset.layoutSync; });
        }
        prefs.widths.reference=setting.reference ?? Math.round(width * .345);
        const reference=setRange('reference',Math.min(326, Math.max(260,width-taskMinimum-paneSpacing)),Math.min(640,width-taskMinimum-paneSpacing));
        layout.dataset.layoutPosition=options.position || 'left';
        layout.style.setProperty('--layout-reference',`${reference}px`);
        layout.closest('.studio-page')?.style.setProperty('--studio-dock-width', `${reference}px`);
        // The logical state changes immediately. The outgoing surface keeps its
        // footprint until the spring settles, including the original canvas size.
        const presented = preview.open || preview.dataset.layoutPreviewMoving === 'close';
        layout.dataset.layoutDock = dock;
        layout.dataset.layoutExpanded = String(workspaceFocus && presented);
        layout.dataset.layoutOpen = String(presented);
        preview.inert = !preview.open;
        const scroller = layout.closest('.studio-page-body');
        const padding = getComputedStyle(scroller);
        const scrollerTop = scroller.getBoundingClientRect().top;
        const available = Math.min(scroller.clientHeight,window.innerHeight - Math.max(0,scrollerTop));
        const paddingTop = parseFloat(padding.paddingTop), paddingBottom = parseFloat(padding.paddingBottom);
        layout.style.setProperty('--layout-preview-scroll-height',`${Math.max(0,available - paddingTop - paddingBottom)}px`);
        const layoutOffset = layout.getBoundingClientRect().top - scrollerTop + scroller.scrollTop;
        const height = available - Math.max(paddingTop,layoutOffset) - paddingBottom;
        layout.style.setProperty('--layout-preview-full-height',`${height}px`);
        const trigger = $('[data-layout-action="preview-toggle"]');
        if (trigger) {
            trigger.toggleAttribute('data-profile-toggle-model',workspace.dataset.contextWorkspace==='profile_setup');
            trigger.setAttribute('aria-controls',preview.id);
            trigger.setAttribute('aria-expanded',String(preview.open));
        }
        const inspect = layout.querySelector('[data-open-workspace-preview]');
        if (inspect) {
            inspect.setAttribute('aria-controls',preview.id);
            inspect.setAttribute('aria-expanded',String(preview.open));
        }
        workspace.dataset.narrow = 'false'; workspace.dataset.variant = 'adjustable';
        const dockButton = preview.querySelector('[data-layout-action="dock"]');
        if (dockButton) dockButton.disabled = width < sideMinimum;
        const focusButton = preview.querySelector('[data-layout-action="model-focus"]');
        if (focusButton) {
            focusButton.setAttribute('aria-pressed',String(workspaceFocus));
        }
        window.serialArmReference?.toolbar(preview,trigger,dock,workspaceFocus);
        const headerHeight = preview.querySelector(':scope > summary').offsetHeight || 44;
        const previewStyle = getComputedStyle(preview);
        const frameHeight = parseFloat(previewStyle.borderTopWidth) + parseFloat(previewStyle.borderBottomWidth);
        preview.style.setProperty('--layout-preview-header',`${headerHeight}px`);
        prefs.widths.referenceHeight=setting.referenceHeight ?? defaults.referenceHeight;
        const modelMinHeight = 180;
        const modelAndHeader = modelMinHeight + headerHeight + frameHeight;
        const footer = preview.querySelector('.workspace-preview-tools');
        const footerRoom = Math.max(0, available - paddingTop - paddingBottom - modelAndHeader);
        const footerMinHeight = Math.min(footer.scrollHeight, modelMinHeight, footerRoom);
        const referenceHeight=setRange('referenceHeight',modelAndHeader + footerMinHeight,480);
        layout.style.setProperty('--layout-reference-height',`${referenceHeight}px`);
        const split = layout.querySelector(':scope > .studio-layout-divider');
        split.dataset.layoutSplit = dock === 'bottom' ? 'referenceHeight' : 'reference';
        split.setAttribute('aria-orientation',dock === 'bottom' ? 'horizontal' : 'vertical');
        split.setAttribute('aria-label',text(dock === 'bottom'?'模型对照高度':'模型对照宽度',dock === 'bottom'?'Model reference height':'Model reference width'));
        const splitName = split.dataset.layoutSplit;
        split.setAttribute('aria-valuemin',String(ranges[splitName][0])); split.setAttribute('aria-valuemax',String(ranges[splitName][1]));
        split.setAttribute('aria-valuenow',String(Math.round(actual[splitName]))); split.setAttribute('aria-valuetext',`${Math.round(actual[splitName])} px`);
    }
    function clearPreviewPresentation(preview) {
        const task = preview.parentElement.querySelector(':scope > .studio-workspace-task');
        delete preview.dataset.layoutPreviewMoving;
        delete task.dataset.layoutTaskMoving;
        preview.closest('.studio-page')?.style.removeProperty('--task-spring');
        window.serialArmStudio.clearGeometry(preview);
    }
    function finishPreview(preview) {
        if (!preview.isConnected) return;
        clearPreviewPresentation(preview);
        if (!preview.open) {
            if (workspaceFocus) setPreviewExpanded(preview,false);
            else sync();
            options.onPreviewChange?.();
        } else notifyResize();
    }
    function changeWorkspacePreview(preview,change,reveal = false) {
        const motion = window.serialArmStudio;
        const layout = preview.parentElement;
        const task = layout.querySelector(':scope > .studio-workspace-task');
        const scroller = layout.closest('.studio-page-body');
        const page = layout.closest('.studio-page');
        const before = preview.getBoundingClientRect(), oldTask = task.getBoundingClientRect();
        const oldScroll = scroller.scrollTop;
        const wasExpanded = workspaceFocus;
        const oldOpen = preview.open, reversing = preview.hasAttribute('data-layout-preview-moving');
        const opacity = reversing ? Number(getComputedStyle(preview).opacity) : 1;
        // Measure the real destination with no transient transform. The studio
        // spring channels survive this step so a fast reversal keeps velocity.
        delete preview.dataset.layoutPreviewMoving;
        delete task.dataset.layoutTaskMoving;
        page.style.removeProperty('--task-spring');
        change();
        workspacePrefs().open = preview.open;
        const animating = !motion.motionReduced();
        const closing = !preview.open;
        if (closing && animating) {
            preview.dataset.layoutPreviewMoving = 'close';
            if (reversing) {
                preview.style.removeProperty('--layout-preview-x');
                preview.style.removeProperty('--layout-preview-y');
            }
        }
        sync();
        const lower = layout.dataset.layoutDock === 'bottom';
        const bounds = scroller.getBoundingClientRect();
        const docked = preview.getBoundingClientRect();
        const follow = reveal && lower && !workspaceFocus && (docked.top < bounds.top || docked.bottom > bounds.bottom);
        if (follow) preview.scrollIntoView({block:'nearest',behavior:'instant'});
        const scrollTarget = closing && lower ?
            Math.max(0,Math.min(oldScroll,task.getBoundingClientRect().bottom-bounds.bottom+scroller.scrollTop+12)) :
            scroller.scrollTop;
        const to = preview.getBoundingClientRect();
        if (!oldOpen && preview.open) options.onPreviewChange?.();
        if (!animating || !to.width || (closing && lower && (to.bottom <= bounds.top || to.top >= bounds.bottom))) {
            finishPreview(preview);
            return;
        }

        // The canvas keeps its final buffer size while the task and heading
        // resize together. Reversals start at the live column edge.
        const dx = lower ? 0 : (layout.dataset.layoutPosition === 'right' ? 44 : -44);
        const dy = lower ? 34 : 0;
        const entering = !oldOpen && !reversing;
        const fromX = entering ? dx : clamp(before.left - to.left,-48,48);
        // The scroll channel replays from oldScroll on its first frame.
        // Measure the offset there too, otherwise a reversal adds the scroll twice.
        const fromY = entering ? dy : clamp(before.top - (follow && !wasExpanded ? docked.top : to.top),-38,38);
        const fade = reversing ? 100 * (1 - opacity) : entering ? 100 : preview.open ? 72 : 0;
        preview.dataset.layoutPreviewMoving = closing ? 'close' : 'open';
        const tracks = [
            ['--layout-preview-x',fromX,closing ? dx : 0],
            ['--layout-preview-y',fromY,closing ? dy : 0],
            ['--layout-preview-fade',fade,closing ? 100 : 0],
        ];
        const from = Math.max(0,layout.clientWidth-oldTask.width);
        const toReserve = closing || lower ? 0 : Math.max(0,layout.clientWidth-task.getBoundingClientRect().width);
        const resizeTask = !workspaceFocus && !wasExpanded && layout.dataset.layoutPosition==='right' &&
            (Math.abs(from-toReserve)>.5 || reversing);
        if (resizeTask) task.dataset.layoutTaskMoving = '';
        tracks.push(['task-width',from,toReserve,value=>{
            if(resizeTask)page.style.setProperty('--task-spring',Math.max(0,value)+'px');
        }]);
        // A bottom dock can live below a long task. Follow it without snapping
        // the document or keeping control after the user starts scrolling.
        let last, followScroll = lower && !workspaceFocus && !wasExpanded && (closing || follow);
        tracks.push(['task-scroll',oldScroll,scrollTarget,value=>{
            if(!followScroll)return;
            if(last!==undefined && Math.abs(scroller.scrollTop-last)>2 && scroller.scrollTop<scroller.scrollHeight-scroller.clientHeight-1){
                followScroll=false;return;
            }
            scroller.scrollTop=value;
            last=scroller.scrollTop;
        }]);
        motion.springGeometry(preview,tracks,()=>finishPreview(preview));
    }
    function toggleWorkspacePreview(preview,opening = !preview.open,reveal = false) {
        changeWorkspacePreview(preview,()=>{
            if (!opening && preview.contains(document.activeElement)) {
                const parameterToggle = preview.closest('[data-context-workspace="profile_setup"]') && $('[data-profile-toggle-model]');
                const trigger = parameterToggle || $('[data-layout-action="preview-toggle"]');
                if (trigger) trigger.focus({preventScroll:true});
                else if (preview.querySelector('.workspace-preview-body').contains(document.activeElement))
                    preview.querySelector('summary').focus({preventScroll:true});
            }
            preview.open = opening;
        },opening && reveal);
        remember();
    }
    function setPreviewExpanded(preview,expanded) {
        const scroller = preview.closest('.studio-page-body');
        if (expanded) previewScroll = scroller.scrollTop;
        workspaceFocus = expanded;
        sync();
        scroller.scrollTop = expanded ? 0 : previewScroll;
    }
    function toggleExpandedPreview(preview) {
        changeWorkspacePreview(preview,()=>{
            preview.open = true;
            setPreviewExpanded(preview,!workspaceFocus);
        });
        preview.querySelector('[data-layout-action="model-focus"]').focus({preventScroll:true});
        remember();
    }
    function sync(animateNavigation = false) {
        syncShell(animateNavigation === true); syncModel();
        const workspace = $('.studio-workspace');
        if (workspace) syncWorkspace(workspace,workspace.querySelector('[data-workspace-preview]'),workspace.querySelector('.workbench-task'));
        else $('[data-ref-toggle-slot]')?.replaceChildren();
        notifyResize();
    }
    const observer = new ResizeObserver(() => {
        cancelAnimationFrame(resizeFrame); resizeFrame = requestAnimationFrame(sync);
    });
    function mount(nextOptions = {}) {
        for (const node of observed) if (!node.isConnected) { observer.unobserve(node); observed.delete(node); }
        if (!$('.studio-shell-sidebar')) navigationDrawer = false;
        options = {...options,...nextOptions}; ensureShell(); ensureModel(); sync();
    }
    function endDrag(cancel = false) {
        if (!drag) return;
        const current = drag; drag = null;
        if (cancel) {prefs.widths[current.name] = current.previous;if(current.name.startsWith('reference'))workspacePrefs()[current.name]=current.previous;}
        document.documentElement.removeAttribute('data-layout-drag');
        if (current.node.hasPointerCapture(current.id)) current.node.releasePointerCapture(current.id);
        sync(); if (!cancel) remember();
    }
    document.addEventListener('pointerdown',event => {
        const node = event.target.closest?.('[data-layout-split]');
        if (!node || event.button !== 0 || drag) return;
        const name = node.dataset.layoutSplit, axis = name === 'referenceHeight' ? 'y' : 'x';
        event.preventDefault(); node.focus({preventScroll:true}); node.setPointerCapture(event.pointerId);
        drag = {node,name,axis,id:event.pointerId,position:axis === 'x' ? event.clientX : event.clientY,start:actual[name],previous:prefs.widths[name],sign:['inspector','referenceHeight'].includes(name)||(name==='reference'&&options.position==='right')?-1:1};
        document.documentElement.dataset.layoutDrag = axis;
    });
    document.addEventListener('pointermove',event => {
        if (!drag || event.pointerId !== drag.id) return;
        const position = drag.axis === 'x' ? event.clientX : event.clientY;
        prefs.widths[drag.name] = clamp(drag.start + (position-drag.position)*drag.sign,...ranges[drag.name]); if(drag.name.startsWith('reference'))workspacePrefs()[drag.name]=prefs.widths[drag.name]; sync();
    });
    document.addEventListener('pointerup',event => { if (drag?.id === event.pointerId) endDrag(); });
    document.addEventListener('pointercancel',event => { if (drag?.id === event.pointerId) endDrag(true); });
    document.addEventListener('lostpointercapture',event => { if (drag?.id === event.pointerId) endDrag(true); });
    window.addEventListener('blur',() => endDrag(true));
    document.addEventListener('dblclick',event => {
        const node = event.target.closest?.('[data-layout-split]'); if (!node) return;
        prefs.widths[node.dataset.layoutSplit] = defaults[node.dataset.layoutSplit]; if(node.dataset.layoutSplit.startsWith('reference'))workspacePrefs()[node.dataset.layoutSplit]=prefs.widths[node.dataset.layoutSplit]; sync(); remember();
    });
    document.addEventListener('keydown',event => {
        if (event.key === 'Escape' && drag) { event.preventDefault(); endDrag(true); return; }
        if (event.key === 'Escape' && navigationDrawer) { event.preventDefault(); closeNavigationDrawer(); return; }
        const preview = $('[data-layout-preview-managed][data-workspace-preview]');
        if (event.key === 'Escape' && workspaceFocus && preview && !event.defaultPrevented && !document.querySelector('dialog:modal,:popover-open')) {
            event.preventDefault(); toggleExpandedPreview(preview); return;
        }
        const node = event.target.closest?.('[data-layout-split]'); if (!node) return;
        const name = node.dataset.layoutSplit, vertical = name === 'referenceHeight';
        const keys = vertical ? ['ArrowUp','ArrowDown'] : ['ArrowLeft','ArrowRight'];
        if (!keys.includes(event.key) && event.key !== 'Home') return;
        event.preventDefault(); const sign = ['inspector','referenceHeight'].includes(name)||(name==='reference'&&options.position==='right') ? -1 : 1;
        prefs.widths[name] = event.key === 'Home' ? defaults[name] : clamp(actual[name]+(event.key===keys[1]?1:-1)*sign*(event.shiftKey?24:8),...ranges[name]);
        if(name.startsWith('reference'))workspacePrefs()[name]=prefs.widths[name];
        sync(); remember();
    });
    document.addEventListener('click',event => {
        const button = event.target.closest?.('[data-layout-action],[data-open-workspace-preview]'); if (!button || button.disabled) return;
        event.preventDefault(); event.stopPropagation();
        const name = button.dataset.layoutAction;
        if (name === 'focus') {
            const body = $('[data-layout-shell]');
            if (body.clientWidth < navigationDrawerWidth) {
                if (navigationDrawer) closeNavigationDrawer();
                else {
                    navigationDrawer = true;
                    syncShell(true);
                    const target = body.querySelector('.studio-shell-sidebar .nav-item.active:not(:disabled)')
                        || body.querySelector('.studio-shell-sidebar .nav-item:not(:disabled)');
                    target?.focus({preventScroll:true});
                }
            } else { prefs.focus = !prefs.focus; sync(true); remember(); }
            return;
        }
        if (name === 'preview-toggle' || button.hasAttribute('data-open-workspace-preview')) {
            const preview = $('[data-layout-preview-managed][data-workspace-preview]');
            if (!preview) return;
            if (name === 'preview-toggle') toggleWorkspacePreview(preview,!preview.open,true);
            else {
                if (preview.open) preview.scrollIntoView({block:'nearest',behavior:'instant'});
                else toggleWorkspacePreview(preview,true,true);
                preview.querySelector('summary').focus({preventScroll:true});
            }
            return;
        }
        const preview = button.closest('[data-layout-preview-managed][data-workspace-preview]');
        if (preview && name === 'preview-close') { toggleWorkspacePreview(preview,false); return; }
        if (preview && name === 'model-focus') { toggleExpandedPreview(preview); return; }
        if (preview && name === 'dock') {
            changeWorkspacePreview(preview,()=>{
                const setting = workspacePrefs();
                setting.dock = setting.dock === 'bottom' ? 'side' : 'bottom';
            },true);
            remember(); return;
        }
        if (name === 'tree' || name === 'inspector') {
            if ($('[data-layout-model]')?.dataset.layoutCompact === 'true') compactPane = compactPane === name ? '' : name;
            else if (name === 'tree') prefs.modelTreeDetached = !prefs.modelTreeDetached;
            else prefs.inspector = !prefs.inspector;
        }
        sync(); remember();
    });
    document.addEventListener('click',event => {
        if (navigationDrawer && event.target.closest?.('.studio-shell-sidebar button:not(:disabled,.tree-expander)')) closeNavigationDrawer(false);
    },true);
    window.addEventListener('resize',() => {
        const preview = $('[data-layout-preview-moving]');
        if (preview) finishPreview(preview);
        cancelAnimationFrame(resizeFrame); resizeFrame = requestAnimationFrame(sync);
    });
    window.serialArmLayout = {mount,syncWorkspace,sync};
})();
