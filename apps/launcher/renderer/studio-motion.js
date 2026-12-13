'use strict';
// Retarget the current presentation value and velocity; no action waits for motion.
(() => {
    const reduced = matchMedia('(prefers-reduced-motion: reduce)');
    const motionReduced = () => reduced.matches || document.documentElement.dataset.reduceMotion === 'true';
    // Camera transitions and wheel zoom use the same live setting as the UI
    const motionPreference = Object.defineProperty(new EventTarget(), 'matches', {get:motionReduced});
    // ATIL quick (900/.7) and panel (560/1) pacing, normalized to damping
    // ratio 1: no bounce, and current value/velocity survive a reversal.
    const quickResponse = 2 * Math.PI / Math.sqrt(900 / .7);
    const panelResponse = 2 * Math.PI / Math.sqrt(560);
    const motions = new Map(), anchors = new WeakMap();
    let pressed = null, frame = 0, previous = 0;
    function tick(now) {
        if (motionReduced()) { resetMotion(); return; }
        // A model load or synchronous render may stall the main thread. Do not
        // consume the entire missed interval on the next frame: doing so makes
        // every active spring jump straight to its destination after the stall.
        const dt = Math.min(.04,Math.max(0,(now - previous) / 1000));
        previous = now;
        for (const [key, motion] of motions) {
            if (!motion.node.isConnected) { motions.delete(key); motion.cancel?.(); continue; }
            if (motion.measureTarget) { motion.target=motion.measureTarget(); motion.staticValue=motion.target; motion.max=Math.max(motion.value,motion.target); }
            // Exact critically damped step avoids frame-rate dependent overshoot.
            const omega = 2 * Math.PI / motion.response;
            const offset = motion.value - motion.target, carry = motion.velocity + omega * offset;
            const decay = Math.exp(-omega * dt);
            motion.value = motion.target + (offset + carry * dt) * decay;
            motion.velocity = (motion.velocity - omega * carry * dt) * decay;
            const bounded = Math.max(motion.min, Math.min(motion.max, motion.value));
            if (bounded !== motion.value) { motion.value = bounded; motion.velocity = 0; }
            motion.apply(motion.value);
            if (Math.abs(motion.value - motion.target) < (motion.positionEpsilon ?? .0001) && Math.abs(motion.velocity) < (motion.velocityEpsilon ?? .001)) {
                motion.apply(motion.target); motion.settled?.(motion.target); motions.delete(key);
            }
        }
        frame = motions.size ? requestAnimationFrame(tick) : 0;
    }
    function move(node, target, options) {
        const key = options.channel || node;
        if (motionReduced()) { motions.delete(key); options.apply(options.staticValue ?? target); options.settled?.(options.staticValue ?? target); return; }
        const motion = motions.get(key) || {value:options.from,velocity:0};
        Object.assign(motion, options, {target,node}); motions.set(key, motion);
        if (Math.abs(motion.value-target)<(motion.positionEpsilon ?? .0001) && Math.abs(motion.velocity)<(motion.velocityEpsilon ?? .001)) {
            motion.apply(target); motion.settled?.(target); motions.delete(key); return;
        }
        motion.apply(motion.value);
        if (!frame) { previous = performance.now(); frame = requestAnimationFrame(tick); }
    }
    const presses = new WeakMap();
    function respond(button, target) {
        let channel=presses.get(button);
        if (!channel) { channel={}; presses.set(button,channel); }
        // Keep text, rows and measured indicators at their native size. A
        // surface press uses brightness, isolated buttons use a small scale.
        const flat=button.matches('.nav-item,.studio-directory-link,.parameter-group,.robot-row-open,summary,[role=option],.dv-axis-name,.dv-axis-strip button,[data-layout-action]') || button.clientWidth>220;
        const property=flat?'filter':'scale';
        if (channel.property && channel.property!==property) button.style.removeProperty(channel.property);
        channel.property=property;
        const amount=button.clientWidth>160 ? .007 : .025;
        move(button,target,{channel,from:0,response:quickResponse,min:0,max:1,staticValue:0,
            apply:value=>{
                if (flat) button.style.filter=`brightness(${1-.08*value})`;
                else button.style.scale=String(1-amount*value);
            },
            settled:value=>{if (!value) button.style.removeProperty(property);}});
    }
    function release() { if (pressed?.isConnected) respond(pressed,0); pressed=null; }
    function press(event) {
        if (motionReduced() || (event.button!==undefined && event.button!==0)) return;
        const button=event.target instanceof Element ? event.target.closest('button,summary,[role=button],[role=tab],[role=option],a[href],label:has(input[type=checkbox]),label:has(input[type=radio])') : null;
        if (!button || button.disabled || button.querySelector('input:disabled') || button.closest('[inert],[data-motion=none]')) return;
        if (button.matches('.danger,.title-button,[aria-disabled=true]') ||
            button.closest('.robot-operation-bar,.task-window-actions,#operation-safety-actions')) return;
        release();pressed=button;respond(button,1);
    }
    document.addEventListener('keydown',event=>{
        if (event.target instanceof Element && !event.repeat && !event.isComposing && [' ','Enter'].includes(event.key) &&
            event.target.matches('button,summary,[role=button],[role=option],[role=tab],a[href]')) press(event);
    },true);
    document.addEventListener('keyup',event=>{if ([' ','Enter'].includes(event.key)) release();},true);
    document.addEventListener('pointerdown', press, true);
    document.addEventListener('pointerup', release, true);
    document.addEventListener('pointercancel', release, true);
    window.addEventListener('blur', release);
    function resetMotion() {
        motionPreference.dispatchEvent(new Event('change'));
        if (!motionReduced()) return;
        pressed = null;
        for (const motion of motions.values()) { const value=motion.staticValue ?? motion.target; motion.apply(value); motion.settled?.(value); }
        motions.clear(); cancelAnimationFrame(frame); frame = 0;
    }
    reduced.addEventListener('change', resetMotion);
    new MutationObserver(resetMotion).observe(document.documentElement, {attributes:true,attributeFilter:['data-reduce-motion']});
    const contentChanges = new WeakMap();
    // Reused geometry views keep their canvas and controls mounted in the page
    const contentHost = node => node?.matches('.geometry-panel') ? node.closest('#page') || node : node;
    function contentTargets(host) {
        if (host.id === 'page') return [host];
        // Parameter sub-editors can change independently of their parent route
        const panel=host.querySelector('[data-studio-subpage-panel],.setup-main');
        return panel ? [panel] : [...host.children].filter(node=>!node.hidden);
    }
    function clearContentPresentation(record) {
        for(const node of record.targets||[]) {
            node.removeAttribute('data-studio-content-enter');
            node.style.removeProperty('--studio-content-progress');
        }
        record.targets=[];
    }
    function prepareContentChange(host,key,previousKey) {
        host=contentHost(host);
        if(!host)return;
        let record=contentChanges.get(host);
        if(!record){record={key:previousKey,channel:{},targets:[]};contentChanges.set(host,record);}
        record.pending=record.key!==undefined&&record.key!==key;
        if(!record.pending){record.key=key;return;}
        const active=document.activeElement;
        record.focus=host.contains(active)&&active.closest('nav')
            ? {node:active,selector:['data-studio-subpage-key','data-profile-group'].filter(name=>active.hasAttribute(name)).map(name=>`[${name}="${CSS.escape(active.getAttribute(name))}"]`).join('')}
            : null;
        const current=motions.get(record.channel);
        // Continue a fast reversal, but give a new page its own entrance once
        // the previous one is visually settled, even while its spring tails off.
        const retarget=current && current.value<.9;
        if(!retarget)motions.delete(record.channel);
        record.from=retarget?current.value:0;
        clearContentPresentation(record);
        record.key=key;
    }
    function finishContentChange(host,key) {
        host=contentHost(host);
        if(!host)return;
        let record=contentChanges.get(host);
        if(!record){record={key,channel:{},targets:[]};contentChanges.set(host,record);return;}
        // A locally refreshed subpage also updates its enclosing page key;
        // that bookkeeping must not start a second content transition.
        record.key=key;
        if(!record.pending)return;
        record.pending=false;record.targets=contentTargets(host);
        if(record.focus?.selector&&!record.focus.node.isConnected&&document.activeElement===document.body)host.querySelector(record.focus.selector)?.focus({preventScroll:true});
        record.focus=null;
        for(const node of record.targets)node.dataset.studioContentEnter='true';
        move(host,1,{channel:record.channel,from:record.from,response:quickResponse,min:0,max:1,staticValue:1,positionEpsilon:.002,velocityEpsilon:.05,
            apply:value=>{for(const node of record.targets)node.style.setProperty('--studio-content-progress',String(value));},
            settled:()=>clearContentPresentation(record)});
    }
    function resizeContent(node, mutate, measure) {
        if(!node){mutate();return;}
        const scroll=[];
        for(let parent=node.parentElement;parent;parent=parent.parentElement)if(parent.scrollTop||parent.scrollLeft)scroll.push({node:parent,top:parent.scrollTop,left:parent.scrollLeft});
        const current=motions.get(node)?.value ?? node.getBoundingClientRect().height;
        node.style.removeProperty('block-size');node.style.removeProperty('overflow');
        mutate();
        const natural=measure || (()=>node.firstElementChild?.getBoundingClientRect().height || 0),target=natural();
        if(motionReduced()||Math.abs(target-current)<.5){
            motions.delete(node);delete node.dataset.studioLayoutResizing;
            for(const item of scroll){item.node.scrollTop=item.top;item.node.scrollLeft=item.left;}
            return;
        }
        node.dataset.studioLayoutResizing='true';node.style.blockSize=`${current}px`;node.style.overflow='clip';
        move(node,target,{from:current,response:panelResponse,min:0,max:Math.max(current,target),staticValue:target,positionEpsilon:.1,velocityEpsilon:.5,measureTarget:natural,
            apply:value=>{node.style.blockSize=`${value}px`;},settled:()=>{delete node.dataset.studioLayoutResizing;node.style.removeProperty('block-size');node.style.removeProperty('overflow');}});
        for(const item of scroll){item.node.scrollTop=item.top;item.node.scrollLeft=item.left;}
    }
    // A retained wrapper clips forms without shrinking their fields or padding.
    // The grid gap follows the same spring so hiding the last frame cannot jump.
    const panelWrappers = new WeakMap();
    function togglePanel(trigger, panel, open = trigger.getAttribute('aria-expanded') !== 'true') {
        let box = panelWrappers.get(panel);
        if (!box) {
            box = document.createElement('div');
            panel.before(box);
            box.append(panel);
            panelWrappers.set(panel,box);
        }
        const from = panel.hidden ? 0 : 1;
        trigger.setAttribute('aria-expanded',String(open));
        if (!open && panel.contains(document.activeElement)) trigger.focus({preventScroll:true});
        box.hidden = panel.hidden = false;
        panel.inert = !open;
        const gap = parseFloat(getComputedStyle(box.parentElement).rowGap) || 0;
        const margin = parseFloat(getComputedStyle(panel).marginBlockStart) || 0;
        box.style.overflow = 'clip';
        box.style.display = 'flow-root';
        const finish = () => {
            box.hidden = panel.hidden = !open;
            panel.inert = false;
            box.removeAttribute('style');
            if (open) box.style.display = 'flow-root';
        };
        move(box,open?1:0,{from,response:panelResponse,min:0,max:1,positionEpsilon:.002,velocityEpsilon:.05,
            apply:value=>{
                box.style.blockSize = (panel.getBoundingClientRect().height + margin) * value + 'px';
                box.style.marginBlockEnd = gap * (value - 1) + 'px';
                box.style.opacity = String(value);
            },settled:finish,cancel:finish});
        return open;
    }
    const geometryChannels = new WeakMap();
    function springGeometry(node, properties, settled) {
        const channels = geometryChannels.get(node) || new Map();
        geometryChannels.set(node, channels);
        let remaining = properties.length;
        for (const [property, from, target, paint] of properties) {
            if (!channels.has(property)) channels.set(property, {});
            const channel = channels.get(property), current = motions.get(channel);
            if (current) current.value = from;
            move(node,target,{channel,from,response:panelResponse,min:-Infinity,max:Infinity,
                positionEpsilon:.4,velocityEpsilon:3,apply:paint || (value=>node.style.setProperty(property,`${value}px`)),
                settled:()=>{if (--remaining === 0) settled?.();}});
        }
    }
    function clearGeometry(node) {
        for (const [property,channel] of geometryChannels.get(node) || []) {
            motions.delete(channel);
            node.style.removeProperty(property);
        }
        geometryChannels.delete(node);
    }
    function anchorPopover(menu, trigger) {
        const bound = anchors.get(menu);
        if (bound) { bound.trigger = trigger; return; }
        const anchor = {trigger}; anchors.set(menu, anchor);
        menu.dataset.motionAnchored = 'true';
        function animate(open) {
            const source = anchor.trigger.getBoundingClientRect();
            const left = parseFloat(menu.style.left) || menu.getBoundingClientRect().left;
            const top = parseFloat(menu.style.top) || menu.getBoundingClientRect().top;
            const above = top + menu.offsetHeight <= source.top + 1;
            const origin = Math.max(0,Math.min(menu.offsetWidth,source.left + source.width / 2 - left));
            menu.style.transformOrigin = `${origin}px ${above ? '100%' : '0%'}`;
            menu.dataset.motionPlacement = above ? 'above' : 'below';
            move(menu, open ? 1 : 0, {from:motions.get(menu)?.value ?? (open ? 0 : 1),response:quickResponse,min:0,max:1,
                apply:value => { menu.style.opacity=String(value); menu.style.transform=motionReduced()?'none':`translateY(${(above ? 4 : -4)*(1-value)}px) scale(${.97+.03*value})`; }});
        }
        menu.addEventListener('beforetoggle', event => {
            const open = event.newState === 'open'; menu.inert = !open;
            if (open) { menu.style.removeProperty('pointer-events'); menu.style.opacity=String(motions.get(menu)?.value ?? 0); }
            else { menu.style.pointerEvents='none'; animate(false); if (menu.contains(document.activeElement)) anchor.trigger.focus({preventScroll:true}); }
        });
        menu.addEventListener('toggle', event => { if (event.newState === 'open') animate(true); });
    }
    // Keep native details and their editors mounted. The open attribute changes
    // immediately; only the visual height is animated, never the user's action.
    const disclosures = new WeakMap();
    const detailsSupported = CSS.supports('selector(details::details-content)');
    const floatingDisclosure = 'details:is(.stage-views,.model-display-options)';
    const poseDisclosure = '.model-inspector > #model-pose-preview';
    function rememberDisclosure(node) {
        let record = disclosures.get(node);
        if (!record) {
            const height=node.getBoundingClientRect().height;
            record = {open:node.open,height,progress:node.open?1:0,progressChannel:{},summaryGap:parseFloat(getComputedStyle(node.firstElementChild).marginBottom) || 0,inert:new Map()};
            disclosures.set(node, record); node.dataset.studioDisclosure = 'true';
        }
        return record;
    }
    function lockDisclosureChildren(node, record) {
        for (const child of node.children) if (child !== node.firstElementChild && !record.inert.has(child)) {
            record.inert.set(child,child.inert);
            child.inert = true;
        }
    }
    function restoreDisclosureChildren(record) {
        for (const [child, inert] of record.inert) child.inert = inert;
        record.inert.clear();
    }
    function clearDisclosure(node,record) {
        delete node.dataset.studioDisclosureAnimating;
        node.style.removeProperty('--studio-disclosure-height'); node.style.removeProperty('--studio-disclosure-gap');
        restoreDisclosureChildren(record);
    }
    function animateDisclosure(node, open, currentHeight = null) {
        const record = rememberDisclosure(node), summary = node.firstElementChild;
        if (!open && node.contains(document.activeElement) && !summary.contains(document.activeElement)) {
            const trigger=node.id && document.querySelector(`[data-studio-disclosure-target="${CSS.escape(node.id)}"]`);
            (trigger || summary).focus({preventScroll:true});
        }
        if (node.matches(poseDisclosure)) {
            // Both inspector pages share one moving edge. Retarget the same
            // spring on reversal, keeping the summary accessible in transit.
            const inspector=node.parentElement, structure=inspector.querySelector('.stage-structure');
            if (open && structure.contains(document.activeElement)) summary.focus({preventScroll:true});
            structure.inert=open;
            if (open) restoreDisclosureChildren(record);
            else lockDisclosureChildren(node,record);
            record.open=open;
            node.dataset.studioDisclosureAnimating='pose';
            node.open=open;
            move(node,open?1:0,{channel:record.progressChannel,from:record.progress,response:panelResponse,min:0,max:1,
                apply:value=>{
                    record.progress=value;
                    inspector.style.setProperty('--pose-page',String(value));
                },
                settled:()=>{
                    inspector.style.removeProperty('--pose-page');
                    clearDisclosure(node,record);
                }});
            return;
        }
        const from = motions.get(node)?.value ?? currentHeight ?? record.height;
        const menu = node.matches(floatingDisclosure);
        // Measuring the native collapsed height temporarily shortens ancestor
        // scroll ranges. Keep that measurement from committing a scroll clamp;
        // the restored presentation height then drives the gradual real clamp.
        const scroll=[];
        for(let parent=node.parentElement;parent;parent=parent.parentElement)
            if(parent.scrollTop||parent.scrollLeft)scroll.push({node:parent,top:parent.scrollTop,left:parent.scrollLeft});
        const gap = record.open === node.open ? parseFloat(getComputedStyle(summary).marginBottom) || 0 : record.summaryGap;
        if (!open) lockDisclosureChildren(node,record);
        else restoreDisclosureChildren(record);
        record.open = open; node.open = open;
        // Floating panels have no in-flow height. Keep their native children
        // visible but inert while fading out, including on outside dismissal.
        if (menu) node.dataset.studioDisclosureAnimating='menu';
        const finishProgress=()=>{
            record.progress=node.open?1:0;
            node.style.removeProperty('--studio-disclosure-progress');
            if(menu) {
                clearDisclosure(node,record);
                if(!node.open) node.dispatchEvent(new Event('studio-disclosure-closed'));
            }
        };
        move(node,open?1:0,{channel:record.progressChannel,from:record.progress,response:quickResponse,min:0,max:1,staticValue:open?1:0,positionEpsilon:.002,velocityEpsilon:.05,
            apply:value=>{record.progress=value;node.style.setProperty('--studio-disclosure-progress',String(value));},settled:finishProgress,cancel:finishProgress});
        if (menu) return;
        delete node.dataset.studioDisclosureAnimating;
        node.style.removeProperty('--studio-disclosure-height'); node.style.removeProperty('--studio-disclosure-gap');
        const target = node.getBoundingClientRect().height;
        const intrinsic = () => (node.firstElementChild?.getBoundingClientRect().height || 0) + (open ? parseFloat(getComputedStyle(node,'::details-content').blockSize) || 0 : 0);
        const chrome = target - intrinsic();
        record.summaryGap = parseFloat(getComputedStyle(summary).marginBottom) || 0;
        node.dataset.studioDisclosureAnimating = 'height';
        if (!open) node.style.setProperty('--studio-disclosure-gap',`${gap}px`);
        move(node,target,{from,response:panelResponse,min:0,max:Math.max(from,target),staticValue:target,positionEpsilon:.1,velocityEpsilon:.5,
            // The summary can reflow in either direction. A previous collapsed
            // height must never bound a shorter target after the pane resizes.
            measureTarget:()=>Math.max(0,chrome+intrinsic()),
            apply:value => node.style.setProperty('--studio-disclosure-height',`${value}px`),
            cancel:()=>clearDisclosure(node,record),
            settled:() => {
                clearDisclosure(node,record);
                record.height = node.getBoundingClientRect().height;
            }});
        if(!motionReduced())for(const item of scroll) {
            if(item.node.scrollTop!==item.top)item.node.scrollTop=item.top;
            if(item.node.scrollLeft!==item.left)item.node.scrollLeft=item.left;
        }
    }
    let composing = false;
    document.addEventListener('compositionstart', () => { composing = true; }, true);
    document.addEventListener('compositionend', () => { composing = false; }, true);
    function dismissFloatingDisclosure(event) {
        for (const node of document.querySelectorAll(floatingDisclosure+'[open]')) {
            if (event.target instanceof Node && node.contains(event.target)) continue;
            node.open=false;
        }
    }
    document.addEventListener('pointerdown',dismissFloatingDisclosure,true);
    document.addEventListener('focusin',dismissFloatingDisclosure,true);
    window.addEventListener('blur',dismissFloatingDisclosure);
    document.addEventListener('keydown',event=>{
        if (event.key!=='Escape' || event.defaultPrevented || composing || event.isComposing || document.querySelector(':popover-open,dialog:modal')) return;
        const node=document.querySelector(floatingDisclosure+'[open]');
        if (!node) return;
        event.preventDefault();event.stopPropagation();
        node.open=false;node.firstElementChild.focus({preventScroll:true});
    },true);
    document.addEventListener('click', event => {
        if (event.defaultPrevented || composing || !(event.target instanceof Element)) return;
        const trigger=event.target.closest('[data-studio-disclosure-target]');
        if(trigger) {
            const target=document.getElementById(trigger.dataset.studioDisclosureTarget);
            if(target instanceof HTMLDetailsElement && !trigger.disabled) {
                event.preventDefault();
                if (detailsSupported) animateDisclosure(target,!target.open,target.getBoundingClientRect().height);
                else target.open = !target.open;
                trigger.setAttribute('aria-expanded', String(target.open));
            }
            return;
        }
        if (!detailsSupported) return;
        const summary = event.target.closest('summary'), node = summary?.parentElement;
        if (!(node instanceof HTMLDetailsElement) || node.hasAttribute('data-layout-preview-managed') || node.firstElementChild !== summary || event.target.closest('a,button,input,select,textarea,[contenteditable]')) return;
        event.preventDefault(); animateDisclosure(node,!node.open,node.getBoundingClientRect().height);
    });
    const segments = new Map();
    // Each scrollport owns one moving plate, even when several tables show
    // the same joint. Keep it outside the table so cells and focus stay put.
    const slidingGroups = '#wb-results,.ros-select-scroll,.dv-sheet,.dv-axis-strip,.dv-view-mode,.stage-parts,.table-scroll:has(> .control-joint-table),.wb-matrix-item > div,.studio-monitor-joints > .table-scroll';
    const segmentSelector = slidingGroups + ',.segmented,.workspace-tabs,[data-studio-subpage-nav],.mode-buttons,.parameter-switch,.inertia-source-options,.graphics-mode-options,.mode-grid,.teach-trajectory-list,[data-studio-switch-group],.response-workspace-tabs,.onboarding-step-navigation nav,.studio-device-directory,.task-stage-navigation,.parameter-groups,#railbody';
    function selectionItems(group) {
        if (group.matches('.ros-select-scroll')) return [...group.querySelectorAll('[role=option]:not([hidden])')];
        if (group.matches('.dv-sheet')) return [...group.querySelectorAll(':scope > table > tbody > [data-parameter-joint]')];
        if (group.matches('.wb-matrix-item > div')) return [...group.querySelectorAll('th[data-matrix-axis]')];
        if (group.matches('.table-scroll')) return [...group.querySelectorAll('tr[data-target-row],#monitor-joint-body > tr')];
        if (group.matches('#railbody')) return [...group.querySelectorAll('.nav-item')];
        if (group.matches('.parameter-groups')) return [...group.querySelectorAll('[data-profile-group],[data-profile-sheet]')];
        if (group.matches('.parameter-switch')) return [...group.querySelectorAll(':scope > .switch-value')];
        if (group.matches('.stage-parts')) return [...group.querySelectorAll('.tree-row')];
        return [...group.children].filter(node=>node instanceof HTMLButtonElement || node.hasAttribute('data-studio-nav-item') || node.tagName==='LABEL'&&node.querySelector('input[type=radio]'));
    }
    function itemKey(node) {
        if (node.hasAttribute('data-studio-nav-item')) return node.dataset.studioNavItem;
        const input=node.querySelector('input[type=radio]');
        return input ? `${input.name}=${input.value}` : [...node.attributes].filter(attribute=>attribute.name.startsWith('data-')&&!attribute.name.startsWith('data-studio-')&&!attribute.name.startsWith('data-fixture-')).map(attribute=>`${attribute.name}=${attribute.value}`).join(',') || node.id || node.textContent.trim();
    }
    function segmentKey(group, items) {
        const profile=document.querySelector('.studio-shell-profile strong')?.textContent || '';
        if (group.matches('.parameter-switch')) {
            const input=group.querySelector('input');
            return `${profile}:switch:${input.dataset.profileField || input.id}`;
        }
        // Optional actions may appear beside the choices after selection; they
        // must not replace the group's presentation state mid-flight.
        return `${profile}:${group.dataset.studioSubpageNav ? 'nav:'+group.dataset.studioSubpageNav : group.classList[0]}:${itemKey(items[0])}`;
    }
    function selectedItem(group, items) {
        if (group.matches('.ros-select-scroll')) return items.find(item=>item===document.activeElement) || items.find(item=>item.matches('[aria-selected=true]'));
        if (group.matches('.stage-parts')) return items.find(item=>item.matches('.active') && item.getClientRects().length);
        if (group.matches('.dv-single .dv-multi')) return null;
        if (group.matches('.studio-monitor-joints > .table-scroll')) return items.find(row=>row.cells[0].textContent===group.dataset.observedJoint);
        if (group.id === 'railbody') {
            // Keep the marker in the same scrollport as the selected leaf. A
            // folded path or compact rail shows its closest visible ancestor
            const visible = items.filter(item=>item.hasAttribute('aria-current') && !item.closest('[inert]') && item.getClientRects().length);
            return visible.at(-1)?.closest('.tree-line');
        }
        if (group.matches('.parameter-switch')) return items[group.querySelector('input').checked?0:1];
        return items.find(item=>item.matches('[aria-pressed="true"],[aria-selected="true"],[aria-current]:not([aria-current="false"]),.active,.selected,.is-selected,.dv-current') || item.querySelector('input[type=radio]:checked'));
    }
    const navigationMotion = new WeakMap(), observedNavigation = new Set();
    const navigationResize = new ResizeObserver(()=>refreshMotion());
    // An expanding branch moves siblings without resizing the selected button
    // Coalesce observations and resolve the current tree after any shell swap
    let treeFrame = 0;
    const treeResize = new ResizeObserver(() => {
        if (treeFrame) return;
        treeFrame = requestAnimationFrame(() => {
            treeFrame = 0;
            const group = document.getElementById('railbody');
            if (!group) return;
            const items = selectionItems(group);
            updateNavigation(group,items,selectedItem(group,items));
        });
    });
    function updateNavigation(group, items, active) {
        let state = navigationMotion.get(group);
        if (state && !group.contains(state.indicator)) {
            for (const node of state.observed) (group.id==='railbody'?treeResize:navigationResize).unobserve(node);
            for (const channel of Object.values(state.channels)) motions.delete(channel);
            navigationMotion.delete(group);
            observedNavigation.delete(group);
            state=null;
        }
        if (!active && !state) return;
        if (!state) {
            const indicator = document.createElement('span');
            indicator.className = 'studio-segment-indicator';
            indicator.setAttribute('aria-hidden','true');
            group.dataset.studioSegmented = 'true';
            group.append(indicator);
            // Monitor rows are replaced on every telemetry tick
            const observed = group.id==='railbody' ? [group,...group.querySelectorAll('.tree-children,nav')]
                : group.matches('.studio-monitor-joints > .table-scroll') ? [group,group.querySelector('table')] : [group,...items];
            state = {indicator, observed, channels:{}, values:{}, target:{}};
            navigationMotion.set(group,state);
            for (const node of observed) (group.id==='railbody'?treeResize:navigationResize).observe(node);
            observedNavigation.add(group);
        }
        if (!active) {
            state.active = null;
            state.indicator.hidden = true;
            for (const channel of Object.values(state.channels)) motions.delete(channel);
            return;
        }
        const bounds = group.getBoundingClientRect(), row = active.getBoundingClientRect();
        // The press spring scales the button about its center. Track its layout box.
        const scale = Number(active.style.scale) || 1;
        const width = row.width / scale, height = row.height / scale;
        const target = {
            x: row.left + (row.width - width) / 2 - bounds.left - group.clientLeft + group.scrollLeft,
            y: row.top + (row.height - height) / 2 - bounds.top - group.clientTop + group.scrollTop,
            width,height,
        };
        // The opening popover scales its descendants. Offsets stay in the
        // scrollport's layout coordinates throughout the entrance animation.
        if (group.matches('.ros-select-scroll,#wb-results') && active.offsetParent===group) {
            target.x=active.offsetLeft; target.y=active.offsetTop;
            target.width=active.offsetWidth; target.height=active.offsetHeight;
        }
        if (group.matches('.wb-matrix-item > div')) target.height = active.closest('table').getBoundingClientRect().height;
        const mode = group.closest('[data-layout-nav]')?.dataset.layoutNav;
        const reflow = state.width !== group.clientWidth || state.height !== group.clientHeight || state.mode !== mode;
        const changed = Object.keys(target).some(axis=>Math.abs(target[axis] - (state.target[axis] ?? Infinity)) > .1);
        const snap = !state.active || reflow || state.active === active && changed;
        if (!snap && !changed && state.active === active) return;
        state.active = active;
        state.width = group.clientWidth; state.height = group.clientHeight; state.mode = mode;
        state.target = target; state.indicator.hidden = false;
        for (const [axis,value] of Object.entries(target)) {
            const channel = state.channels[axis] ||= {};
            const paint = current => {
                state.values[axis] = current;
                if (axis === 'x' || axis === 'y') {
                    state.indicator.style.transform = `translate(${state.values.x || 0}px,${state.values.y || 0}px)`;
                } else state.indicator.style[axis] = `${current}px`;
            };
            if (snap) { motions.delete(channel); paint(value); continue; }
            const from = state.values[axis];
            move(state.indicator,value,{channel,from,response:quickResponse,min:Math.min(from,value),
                max:Math.max(from,value),positionEpsilon:.1,velocityEpsilon:.5,apply:paint});
        }
    }
    const measuredSegments = new Map();
    const segmentResize = new ResizeObserver(entries => {
        for (const {target:group} of entries) {
            const state = measuredSegments.get(group);
            if (state && group.isConnected && group.contains(state.active) && group.getClientRects().length)
                updateSegmentGeometry(group,state,state.active);
        }
    });
    function updateSegmentGeometry(group, state, active) {
        const {record,indicator} = state;
        const bounds = group.getBoundingClientRect(), selected = active.getBoundingClientRect(), style = getComputedStyle(group);
        // A panel spring changes the layout width without changing the selection.
        // Fit the selected button in the same frame to avoid a second, lagging spring.
        const reflow = state.active === active && (state.width !== bounds.width || state.height !== bounds.height);
        Object.assign(state,{active,width:bounds.width,height:bounds.height});
        const scale = Number(active.style.scale) || 1, width = selected.width / scale, height = selected.height / scale;
        const values = {
            x:selected.left + (selected.width - width) / 2 - bounds.left - parseFloat(style.borderLeftWidth || 0) + group.scrollLeft,
            y:selected.top + (selected.height - height) / 2 - bounds.top - parseFloat(style.borderTopWidth || 0) + group.scrollTop,
            width,height,
        };
        const underline = !!group.dataset.studioSubpageNav;
        for (const [axis,target] of Object.entries(values)) {
            if (underline && (axis === 'y' || axis === 'height')) continue;
            const channel = record.channels[axis] ||= {};
            const paint = value => {
                record.values[axis] = value;
                if (axis === 'x' || axis === 'y') indicator.style.transform = `translate(${record.values.x || 0}px,${underline ? 0 : record.values.y || 0}px)`;
                else indicator.style[axis] = `${value}px`;
            };
            if (reflow) { motions.delete(channel); paint(target); continue; }
            move(indicator,target,{channel,from:record.values[axis] ?? target,response:quickResponse,min:0,
                max:Math.max(axis === 'height' || axis === 'y' ? group.scrollHeight : group.scrollWidth,target),
                positionEpsilon:.1,velocityEpsilon:.5,apply:paint});
        }
    }
    function updateSegments() {
        for (const group of observedNavigation) if (!group.isConnected) {
            for (const node of navigationMotion.get(group).observed) (group.id==='railbody'?treeResize:navigationResize).unobserve(node);
            observedNavigation.delete(group);
        }
        for (const group of measuredSegments.keys()) if (!group.isConnected) {
            segmentResize.unobserve(group);
            measuredSegments.delete(group);
        }
        for (const group of document.querySelectorAll(segmentSelector)) {
            const items=selectionItems(group),active=selectedItem(group,items);
            if (group.matches(slidingGroups) || group.matches('.parameter-groups,#railbody,[data-studio-nav-axis="vertical"]')) {
                if (group.getClientRects().length) updateNavigation(group,items,active);
                continue;
            }
            if (!active || items.length<2 || !group.getClientRects().length) {
                if (measuredSegments.delete(group)) segmentResize.unobserve(group);
                continue;
            }
            const key=segmentKey(group,items);
            let record=segments.get(key);
            if (!record) { record={channels:{},values:{}};segments.set(key,record); }
            let state = measuredSegments.get(group);
            if (!state) {
                let indicator = group.querySelector(':scope > .studio-segment-indicator');
                if (!indicator) {
                    indicator = document.createElement('span'); indicator.className = 'studio-segment-indicator';
                    indicator.setAttribute('aria-hidden','true'); group.append(indicator);
                }
                group.dataset.studioSegmented = 'true';
                state = {indicator};
                measuredSegments.set(group,state);
                segmentResize.observe(group);
            }
            state.record = record;
            updateSegmentGeometry(group,state,active);
        }
        for(const input of document.querySelectorAll('input[role=switch]:not(.parameter-switch input)')) {
            const key=`switch:${input.id||input.getAttribute('aria-label')}`,target=input.checked?1:0;
            let record=segments.get(key);if(!record){record={value:target,channel:{}};segments.set(key,record);}
            input.dataset.studioSwitch='true';
            move(input,target,{channel:record.channel,from:record.value,response:quickResponse,min:0,max:1,staticValue:target,
                apply:value=>{record.value=value;input.style.setProperty('--studio-switch-progress',String(value));}});
        }
    }
    // A conditional editor can be replaced while its own spring is running.
    // Transfer only a matching live identity, never replay a completed reveal.
    function resumeDisclosures() {
        for (const [old,motion] of motions) {
            if (!(old instanceof HTMLDetailsElement) || old.isConnected || !old.id) continue;
            const node=document.getElementById(old.id), previous=disclosures.get(old);
            if (!previous || !(node instanceof HTMLDetailsElement) || node.firstElementChild?.tagName!=='SUMMARY'
                || node.hasAttribute('data-layout-preview-managed') || node.className!==old.className || motions.has(node)) continue;
            const record=rememberDisclosure(node);
            record.progress=previous.progress;record.progressChannel=previous.progressChannel;
            previous.progressChannel={};previous.progress=old.open?1:0;
            old.style.removeProperty('--studio-disclosure-progress');clearDisclosure(old,previous);
            motions.delete(old);motions.set(node,motion);
            animateDisclosure(node,node.open);
        }
    }
    function enhanceInteractiveMotion() {
        if (detailsSupported) resumeDisclosures();
        if (detailsSupported) for (const node of document.querySelectorAll('details')) {
            if (node.hasAttribute('data-layout-preview-managed') || node.firstElementChild?.tagName !== 'SUMMARY') continue;
            const record = rememberDisclosure(node);
            if (record.open !== node.open && (motions.has(node) || node.matches(floatingDisclosure) || node.matches(poseDisclosure))) animateDisclosure(node,node.open);
            // Programmatic reveal for a field/anchor stays synchronous; render
            // and telemetry refreshes do not replay disclosure entrance motion.
            else if (record.open !== node.open) { record.open=node.open; record.progress=node.open?1:0; record.height=node.getBoundingClientRect().height; restoreDisclosureChildren(record); }
            else if (!motions.has(node)) { record.height=node.getBoundingClientRect().height; record.summaryGap=parseFloat(getComputedStyle(node.firstElementChild).marginBottom)||0; }
        }
        for(const trigger of document.querySelectorAll('[data-studio-disclosure-target]')) {
            const target=document.getElementById(trigger.dataset.studioDisclosureTarget);
            if(target)trigger.setAttribute('aria-expanded',String(target.open));
        }
        updateSegments();
    }
    let enhancementQueued = false;
    const refreshMotion = () => {
        if (enhancementQueued) return;
        enhancementQueued = true; queueMicrotask(() => { enhancementQueued=false; enhanceInteractiveMotion(); });
    };
    new MutationObserver(records => {
        for (const change of records) {
            const parent=change.target;
            if (change.type==='childList' && parent instanceof HTMLDetailsElement && !parent.open && parent.dataset.studioDisclosureAnimating && disclosures.has(parent))
                lockDisclosureChildren(parent,disclosures.get(parent));
        }
        if (records.some(record=>record.type==='attributes' ? record.target instanceof HTMLDetailsElement || record.target.closest(segmentSelector)
            : [...record.addedNodes].some(node=>node instanceof Element && (node.matches(`details,${segmentSelector}`) || node.querySelector(`details,${segmentSelector}`))))) refreshMotion();
    }).observe(document.body,{childList:true,subtree:true,attributes:true,attributeFilter:['open','data-observed-joint','class','aria-pressed','aria-selected','aria-current','aria-checked','checked']});
    document.addEventListener('change',event=>{if(event.target.matches('input[type=radio],input[role=switch]'))refreshMotion();});
    // Browsing the list moves focus without committing a new select value
    document.addEventListener('focusin',event=>{if(event.target.matches('.ros-select-scroll [role=option]'))refreshMotion();});
    document.addEventListener('input',event=>{if(event.target.matches('.studio-select-search'))refreshMotion();});
    window.addEventListener('resize',refreshMotion);
    document.fonts.ready.then(refreshMotion); enhanceInteractiveMotion();
    function animateDialog(node,open) {
        // The dialog closes synchronously, with only its non-interactive visual left in the top layer
        move(node,open?1:0,{from:open?0:1,response:quickResponse,min:0,max:1,staticValue:open?1:0,
            apply:value=>node.style.setProperty('--studio-dialog-progress',String(value)),
            settled:()=>node.style.removeProperty('--studio-dialog-progress')});
    }
    function enterSurface(node) {
        if (!node) return;
        if (node instanceof HTMLDialogElement) {
            if (!node.hasAttribute('data-studio-spring-dialog')) {
                node.dataset.studioSpringDialog='true';
                node.addEventListener('beforetoggle',event=>{
                    if (event.newState==='closed') animateDialog(node,false);
                });
            }
            animateDialog(node,true);
            return;
        }
        node.dataset.studioSpringSurface='true';
        move(node,1,{from:0,response:quickResponse,min:0,max:1,staticValue:1,
            apply:value=>{node.style.opacity=String(.88+.12*value);node.style.setProperty('--studio-surface-opacity',String(value));node.style.translate=motionReduced()?'none':`0 ${(1-value)*4}px`;},
            settled:()=>{node.style.removeProperty('opacity');node.style.removeProperty('--studio-surface-opacity');node.style.removeProperty('translate');delete node.dataset.studioSpringSurface;}});
    }
    window.serialArmStudio = {anchorPopover,prepareContentChange,finishContentChange,resizeContent,togglePanel,enterSurface,springGeometry,clearGeometry,motionReduced,motionPreference};
})();

// Progressive enhancement keeps the original selects and their change handlers
// as the source of truth, while matching StudioSelect's top-layer option menu
(() => {
    let sequence = 0;
    const enhanced = new WeakMap();
    const chevron = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m5 9 7 7 7-7"/></svg>';
    function enhanceSelects() {
        document.querySelectorAll('select:not([multiple])').forEach(select => {
            const existing = enhanced.get(select);
            if (existing) { existing.update(); return; }
            const wrapper = document.createElement('div'); wrapper.className = 'studio-select';
            const trigger = document.createElement('button');
            trigger.type = 'button'; trigger.className = 'ros-select-trigger';
            trigger.setAttribute('aria-haspopup', 'listbox'); trigger.setAttribute('aria-expanded', 'false');
            const selectedText = document.createElement('span');
            trigger.append(selectedText); trigger.insertAdjacentHTML('beforeend', chevron);
            const label = select.getAttribute('aria-label') || select.labels?.[0]?.firstChild?.textContent?.trim() || select.closest('.field')?.querySelector('label')?.textContent || select.id;
            trigger.setAttribute('aria-label', label);
            const menu = document.createElement('div'); menu.className = 'studio-popover ros-select-options';
            menu.popover = 'auto'; menu.id = `studio-options-${++sequence}`;
            menu.setAttribute('role', 'listbox'); menu.setAttribute('aria-label', label);
            trigger.setAttribute('aria-controls', menu.id);
            select.before(wrapper); wrapper.append(select, trigger, menu);
            select.classList.add('studio-native-select'); select.tabIndex = -1; select.setAttribute('aria-hidden', 'true');
            select.addEventListener('click',event=>event.preventDefault());
            select.addEventListener('focus',()=>trigger.focus({preventScroll:true}));
            const update = () => {
                const text = select.selectedOptions[0]?.textContent || '';
                if (selectedText.textContent !== text) selectedText.textContent = text;
                const disabled = select.matches(':disabled');
                if (trigger.disabled !== disabled) trigger.disabled = disabled;
                for (const name of ['aria-labelledby', 'aria-describedby', 'aria-invalid']) {
                    const value = select.getAttribute(name);
                    if (value !== null) { if (trigger.getAttribute(name) !== value) trigger.setAttribute(name, value); }
                    else trigger.removeAttribute(name);
                }
                if (select.hasAttribute('aria-labelledby')) menu.setAttribute('aria-labelledby', select.getAttribute('aria-labelledby'));
                else menu.removeAttribute('aria-labelledby');
            };
            function position() {
                const rect = trigger.getBoundingClientRect();
                menu.style.width = `${Math.min(Math.max(rect.width, 250), innerWidth - 16)}px`;
                const height = Math.min(360, innerHeight - 16);
                menu.style.maxHeight = `${height}px`;
                const below = Math.max(0,innerHeight - rect.bottom - 8), above = Math.max(0,rect.top - 8);
                const useBelow = below >= Math.min(height,menu.scrollHeight) || below >= above;
                menu.style.maxHeight = `${Math.min(height,useBelow?below:above)}px`;
                menu.style.left = `${Math.max(8, Math.min(rect.left, innerWidth - menu.offsetWidth - 8))}px`;
                menu.style.top = useBelow
                    ? `${rect.bottom + 5}px` : `${Math.max(8, rect.top - menu.offsetHeight - 5)}px`;
            }
            function prepareOptions() {
                update();
                menu.replaceChildren();
                const searchable = select.options.length > 8;
                let search;
                if (searchable) {
                    search = document.createElement('input'); search.type = 'search';
                    search.className = 'studio-select-search';
                    search.placeholder = document.documentElement.lang === 'en' ? 'Search options' : '搜索选项';
                    search.setAttribute('aria-label', search.placeholder); menu.append(search);
                }
                const scroll = document.createElement('div'); scroll.className = 'ros-select-scroll'; menu.append(scroll);
                const groups = new Map();
                for (const option of select.options) {
                    if (option.hidden) continue;
                    const parent = option.parentElement;
                    if (parent instanceof HTMLOptGroupElement && !groups.has(parent)) {
                        const group = document.createElement('div');
                        group.className = 'ros-select-group';
                        group.setAttribute('role', 'group');
                        group.setAttribute('aria-label', parent.label);
                        const heading = document.createElement('div');
                        heading.className = 'ros-select-group-label';
                        heading.setAttribute('aria-hidden', 'true');
                        heading.textContent = parent.label;
                        group.append(heading); scroll.append(group); groups.set(parent, group);
                    }
                    const button = document.createElement('button'); button.type = 'button'; button.setAttribute('role', 'option');
                    button.setAttribute('aria-selected', String(option.selected)); button.dataset.value = option.value;
                    button.disabled = option.disabled || parent.disabled === true;
                    const text = document.createElement('strong'); text.textContent = option.textContent;
                    const check = document.createElement('span'); check.setAttribute('aria-hidden', 'true'); check.textContent = option.selected ? '✓' : '';
                    button.append(text, check);
                    button.onclick = () => {
                        if (select.value !== option.value) {
                            select.value = option.value;
                            select.dispatchEvent(new Event('input', {bubbles: true}));
                            select.dispatchEvent(new Event('change', {bubbles: true}));
                        }
                        if (menu.isConnected && menu.matches(':popover-open')) menu.hidePopover();
                        if (trigger.isConnected) { update(); trigger.focus(); }
                    };
                    (groups.get(parent) || scroll).append(button);
                }
                if (search) search.oninput = () => {
                    const query = search.value.toLowerCase();
                    for (const option of scroll.querySelectorAll('[role="option"]')) option.hidden = !option.textContent.toLowerCase().includes(query);
                    for (const group of groups.values()) group.hidden = !group.querySelector('[role="option"]:not([hidden])');
                    position();
                };
            }
            // The browser treats the invoker as part of its popover. A manual
            // onclick toggle races auto light-dismiss on a second pointer click
            trigger.popoverTargetElement = menu;
            trigger.popoverTargetAction = 'toggle';
            let openingKey = '';
            menu.addEventListener('beforetoggle', event => {
                if (event.newState === 'open') prepareOptions();
            });
            trigger.onkeydown = event => {
                if (event.isComposing || !['ArrowDown', 'ArrowUp'].includes(event.key)) return;
                event.preventDefault();
                if (!menu.matches(':popover-open')) { openingKey=event.key; trigger.click(); }
                else menu.querySelector('[aria-selected="true"]:not(:disabled),button:not(:disabled)')?.focus();
            };
            menu.onkeydown = event => {
                if (event.isComposing) return;
                const options = [...menu.querySelectorAll('[role="option"]')].filter(option => !option.disabled && !option.hidden);
                const current = options.indexOf(document.activeElement);
                if (['ArrowDown', 'ArrowUp', 'Home', 'End'].includes(event.key) && options.length) {
                    event.preventDefault();
                    const index = event.key === 'Home' ? 0 : event.key === 'End' ? options.length - 1 : current < 0 ? (event.key==='ArrowUp'?options.length-1:0)
                        : (current + (event.key === 'ArrowDown' ? 1 : -1) + options.length) % options.length;
                    options[index].focus();
                }
            };
            menu.addEventListener('toggle', event => {
                const open = event.newState === 'open';
                trigger.setAttribute('aria-expanded', String(open));
                if (open) {
                    position();
                    const options=[...menu.querySelectorAll('[role=option]:not(:disabled)')];
                    (openingKey==='ArrowUp'?options.at(-1):openingKey?menu.querySelector('[aria-selected="true"]:not(:disabled)')||options[0]:menu.querySelector('input')||menu.querySelector('[aria-selected="true"]:not(:disabled)')||options[0])?.focus();
                    openingKey='';
                } else if (menu.contains(document.activeElement)) trigger.focus();
            });
            window.serialArmStudio.anchorPopover(menu, trigger);
            select.addEventListener('change', update);
            for (const label of select.labels || []) label.addEventListener('click', event => {
                const interactive=event.target instanceof Element?event.target.closest('button,input,a,textarea,[contenteditable]'):null;
                if (!interactive || interactive===select) { event.preventDefault(); trigger.focus({preventScroll:true}); }
            });
            enhanced.set(select, {update}); update();
        });
    }
    let queued = false;
    const observer = new MutationObserver(records => {
        const relevant = records.some(record => record.target instanceof HTMLSelectElement || [...record.addedNodes].some(node => node instanceof Element && (node.matches('select') || node.querySelector('select'))));
        if (!relevant || queued) return;
        queued = true; queueMicrotask(() => { queued = false; enhanceSelects(); });
    });
    observer.observe(document.body, {childList: true, subtree: true, attributes: true, attributeFilter: ['disabled', 'aria-labelledby', 'aria-describedby', 'aria-invalid']});
    const closeMenus = event => {
        for (const menu of document.querySelectorAll('.ros-select-options:popover-open')) {
            if (!menu.contains(event.target)) menu.hidePopover();
        }
    };
    window.addEventListener('resize', closeMenus);
    document.addEventListener('scroll', closeMenus, true);
    window.serialArmStudio = {...window.serialArmStudio,enhanceSelects};
})();
