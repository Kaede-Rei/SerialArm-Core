import {Quaternion, Vector3} from './vendor/three/build/three.module.js';

const axes = ['X','Y','Z'];
const basis = axes.map((_, i) => new Vector3().setComponent(i, 1));
const frameOf = (pose, tool) => pose?.state?.frames?.find(frame => frame.name === tool);
const finite = (values, size) => values?.length === size && values.every(Number.isFinite);
const clamp = (x, min, max) => Math.max(min, Math.min(max, x));

// The probe reports a world-aligned geometric Jacobian. Compare orientations
// with a rotation vector so the handle is continuous across the RPY wrap.
function errorAt(frame, goal) {
    const dp = goal.position.clone().sub(new Vector3(...frame.position));
    const dq = goal.orientation.clone().multiply(new Quaternion(...frame.quaternion).invert()).normalize();
    const axis = new Vector3(dq.x,dq.y,dq.z);
    const angle = 2 * Math.atan2(axis.length(), Math.abs(dq.w));
    axis.normalize().multiplyScalar((dq.w < 0 ? -angle : angle) * goal.lever);
    return [...dp.toArray(), ...axis.toArray()];
}

// Solve (J Jᵀ + λ² I) x = error. The damped matrix is positive definite,
// including at a singular wrist or with fewer than six controllable joints.
function dampedStep(columns, error) {
    const rows = error.map((value,i) => [
        ...error.map((_,j) => columns.reduce((sum,c) => sum + c[i]*c[j], i===j ? .004**2 : 0)),
        value
    ]);
    for (let i=0;i<6;i++) {
        const pivot=rows[i][i];
        for (let j=i;j<=6;j++) rows[i][j]/=pivot;
        for (let k=0;k<6;k++) if (k!==i) {
            const factor=rows[k][i];
            for (let j=i;j<=6;j++) rows[k][j]-=factor*rows[i][j];
        }
    }
    return columns.map(c => c.reduce((sum,v,i) => sum + v*rows[i][6], 0));
}

export function gimbalStep(pose, tool, goal, bounds) {
    const frame=frameOf(pose,tool), {positions:q,tool_jacobian:J}=pose.state;
    if (!finite(frame?.position,3) || !finite(frame.quaternion,4) || J?.length!==6 ||
        !J.every(row=>finite(row,q.length))) return null;
    const error=errorAt(frame,goal);
    if (Math.hypot(...error)<.00008) return null;
    const columns=bounds.map(({scale},j)=>J.map((row,i)=>row[j]*scale*(i<3?1:goal.lever)));
    // Remove outward directions at a limit and solve again with the free axes.
    // Prismatic steps use metres and revolute steps use radians.
    let delta;
    for (let pass=0;pass<=q.length;pass++) {
        delta=dampedStep(columns,error);
        let changed=false;
        for (const [i,{lo,hi}] of bounds.entries()) {
            if ((q[i]<=lo+1e-8 && delta[i]<0) || (q[i]>=hi-1e-8 && delta[i]>0)) {
                columns[i].fill(0);
                changed=true;
            }
        }
        if (!changed) break;
    }
    const ratio=.10/Math.max(.10,...delta.map(Math.abs));
    const next=q.map((v,i)=>clamp(v+delta[i]*bounds[i].scale*ratio,bounds[i].lo,bounds[i].hi));
    return next.every(Number.isFinite) && next.some((v,i)=>Math.abs(v-q[i])>1e-7) ? next : null;
}

// A constant screen size keeps handles usable at different zoom levels. The
// projected basis follows the camera, with a small pickable rim when edge-on.
function projection(camera, index) {
    const m=camera.matrixWorldInverse.elements, i=4*index;
    const x=m[i], y=-m[i+1], length=Math.hypot(x,y), z=m[i+2];
    return {x:length>1e-6?x/length:1,y:length>1e-6?y/length:0,length,
        depth:(z<0?-1:1)*Math.max(.14,Math.abs(z))};
}

function handles(index, text) {
    const axis=axes[index];
    return `<g data-ring="${axis}" data-axis="${index}">
        <title>${text('绕 '+axis+' 轴旋转','Rotate about '+axis)}</title>
        <circle class="tcp-rim" r="60"/><path class="tcp-back" d="M60 0A60 60 0 0 1 -60 0"/>
        <path d="M-60 0A60 60 0 0 1 60 0"/><circle r="60" class="tcp-hit"/>
    </g>`;
}
function arrow(index,text) {
    const axis=axes[index];
    return `<g data-linear="${axis}" data-axis="${index}">
        <title>${text('沿 '+axis+' 轴平移','Move along '+axis)}</title>
        <path class="tcp-rim"/><path/><path class="tcp-hit"/>
        <g><path class="tcp-tip" d="M0 0L-15 -6L-12 0L-15 6Z"/><text>${axis}</text></g>
    </g>`;
}

export function bindTcpGimbal(view,{host,marker,button,notice,tool,names,joints,read,enabled,busy,submit,signal,text,limits,cancelFree,recoverDraft}) {
    const layer=document.createElement('div');
    layer.className='tcp-gimbal';
    layer.hidden=true;
    layer.innerHTML=`<svg viewBox="-106 -106 212 212" aria-hidden="true">
        ${axes.map((_,i)=>handles(i,text)).join('')}${axes.map((_,i)=>arrow(i,text)).join('')}
    </svg><output hidden></output>`;
    marker.before(layer);
    const svg=layer.querySelector('svg'), badge=layer.querySelector('output');
    const rings=[...svg.querySelectorAll('[data-ring]')], arrows=[...svg.querySelectorAll('[data-linear]')];
    const preference=()=>document.documentElement.dataset.tcpGimbal==='true';
    let drag=null, geometry='';
    function cancel() {
        if (!drag) return;
        const {id,handle}=drag;
        drag=null;
        handle.classList.remove('active');
        if (svg.hasPointerCapture(id)) svg.releasePointerCapture(id);
        badge.hidden=true;
    }
    function draw() {
        const active=preference(), pose=read(), frame=frameOf(pose,tool);
        const available=!!(enabled() && finite(frame?.position,3) && finite(frame.quaternion,4) &&
            pose.state.tool_jacobian.every(row=>finite(row,names.length)));
        if (button.disabled===available) button.disabled=!available;
        if (button.getAttribute('aria-pressed')!==String(active)) button.setAttribute('aria-pressed',String(active));
        const show=active && available && !marker.hidden && marker.style.left && marker.style.top;
        if (!show) {
            cancel();
            if (!layer.hidden) {
                layer.hidden=true;
                marker.classList.remove('has-gimbal');
            }
            return;
        }
        const {left,top}=marker.style;
        const w=host.clientWidth, h=host.clientHeight;
        const x=parseFloat(left)*w/100, y=parseFloat(top)*h/100;
        const edge=Math.min(x,w-x,y,h-y);
        const radius=drag?.radius ?? clamp(Math.min(w*.13,h*.15,edge*.57),38,79);
        layer.style.left=left;layer.style.top=top;
        layer.style.width=radius*212/60+'px';
        layer.classList.toggle('readout-below',y<radius*1.8+34);
        if (layer.hidden) {
            marker.classList.add('has-gimbal');
            layer.hidden=false;
            window.serialArmStudio?.enterSurface(svg);
        }
        const key=view.camera.matrixWorldInverse.elements.slice(0,11).join();
        if (key===geometry) return;
        geometry=key;
        for (let i=0;i<3;i++) {
            const {x,y,depth,length}=projection(view.camera,i);
            rings[i].setAttribute('transform',`matrix(${-y} ${x} ${depth*x} ${depth*y} 0 0)`);
            const arrow=arrows[i], angle=Math.atan2(y,x)*180/Math.PI;
            arrow.style.display=length<.12?'none':'';
            arrow.setAttribute('transform',`rotate(${angle})`);
            const end=64+22*length;
            for (const line of arrow.querySelectorAll(':scope > path')) line.setAttribute('d',`M16 0H${end-6}`);
            arrow.querySelector('g').setAttribute('transform',`translate(${end} 0)`);
            arrow.querySelector('text').setAttribute('transform',`translate(10 0) rotate(${-angle})`);
        }
    }
    button.addEventListener('click',()=>{
        cancel();cancelFree();
        const setting=String(!preference());
        document.documentElement.dataset.tcpGimbal=setting;
        localStorage.setItem('studio-tcpGimbal',setting);
        draw();
    },{signal});
    function angleAt(event) {
        const {x,y,depth}=drag.projection;
        const a=event.clientX-drag.cx, b=event.clientY-drag.cy;
        return Math.atan2((a*x+b*y)/depth,b*x-a*y);
    }
    function step() {
        if (!drag) return;
        if (!enabled() || !preference()) return cancel();
        const pose=read(), bounds=joints.map((joint,i)=>limits(joint,i));
        if (bounds.some(b=>!b)) {
            notice.hidden=false;cancel();return;
        }
        if (drag.amount && recoverDraft(bounds)) return;
        const next=drag.remaining-- > 0 && gimbalStep(pose,tool,drag.goal,bounds);
        if (next) { submit(next);return; }
        const frame=frameOf(pose,tool);
        notice.hidden=Math.hypot(...errorAt(frame,drag.goal))<.001;
        if (drag.released) cancel();
    }
    svg.addEventListener('pointerdown',event=>{
        const handle=event.target.closest('[data-axis]');
        if (!handle||event.button!==0||busy()||!enabled()||drag||!preference()) return;
        event.preventDefault();
        cancelFree();
        const index=Number(handle.dataset.axis), axis=basis[index];
        const frame=frameOf(read(),tool), position=new Vector3(...frame.position), orientation=new Quaternion(...frame.quaternion);
        const linear=handle.hasAttribute('data-linear');
        const rect=layer.getBoundingClientRect(), viewport=host.getBoundingClientRect();
        const start=position.clone().project(view.camera);
        const test=position.clone().addScaledVector(axis,.0001).project(view.camera).sub(start);
        const dx=test.x*viewport.width*5000, dy=-test.y*viewport.height*5000;
        if (linear && Math.hypot(dx,dy)<1) return;
        drag={id:event.pointerId,handle,axis,index,linear,position,orientation,dx,dy,
            radius:rect.width*60/212,projection:projection(view.camera,index),
            cx:rect.left+rect.width/2,cy:rect.top+rect.height/2,x:event.clientX,y:event.clientY,
            amount:0,remaining:0,goal:{position,orientation,lever:linear ? .13 : .08}};
        drag.angle=angleAt(event);
        svg.setPointerCapture(event.pointerId);
        handle.classList.add('active');
        notice.hidden=true;
    },{signal});
    svg.addEventListener('pointermove',event=>{
        if (!drag||drag.released||event.pointerId!==drag.id) return;
        const d=drag;
        if (d.linear) {
            d.amount=((event.clientX-d.x)*d.dx+(event.clientY-d.y)*d.dy)/(d.dx*d.dx+d.dy*d.dy);
            d.goal.position=d.position.clone().addScaledVector(d.axis,d.amount);
        } else {
            const angle=angleAt(event), diff=angle-d.angle;
            d.amount+=Math.atan2(Math.sin(diff),Math.cos(diff));
            d.angle=angle;
            d.goal.orientation=new Quaternion().setFromAxisAngle(d.axis,d.amount).multiply(d.orientation);
        }
        const value=d.linear?(d.amount*1000).toFixed(1)+' mm':(d.amount*180/Math.PI).toFixed(1)+'°';
        badge.textContent=axes[d.index]+'  '+(d.amount>0?'+':'')+value;
        badge.hidden=false;
        d.remaining=12;
        if (!busy()) step();
    },{signal});
    svg.addEventListener('pointerup',event=>{
        if (drag?.id!==event.pointerId) return;
        if (busy()) drag.released=true; else cancel();
    },{signal});
    for (const name of ['pointercancel','lostpointercapture']) svg.addEventListener(name,event=>{
        if (drag?.id===event.pointerId&&!drag.released) cancel();
    },{signal});
    window.addEventListener('blur',cancel,{signal});
    signal.addEventListener('abort',()=>{cancel();layer.remove();marker.classList.remove('has-gimbal');},{once:true});
    return {draw,cancel,step};
}
