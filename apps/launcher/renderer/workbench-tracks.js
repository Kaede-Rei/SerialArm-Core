'use strict';

// The viewer only reads recorded samples. Opening a record for editing delegates
// selection to the existing replay panel and never loads a device session.
window.workbenchTracks = (() => {
    let selected = null;
    const tx = (zh,en)=>busyText(zh,en);
    const action = (key,label,icon='',style='') =>
        `<button type="button" class="button ${style}" data-track="${key}">${icon?wbIcon(icon):''}${label}</button>`;
    const duration = item => Number.isFinite(item.duration_s)?item.duration_s.toFixed(2)+' s':tx('无时标','Untimed');
    function html(route) {
        const library=route==='resources';
        return `<section class="wb-tracks" data-tracks="${route}">
          <div class="tracks-bar">
          ${library?`<input type="search" aria-label="${tx('搜索轨迹','Search tracks')}" placeholder="${tx('按名称搜索轨迹','Search trajectories')}">`:
              `<select aria-label="${tx('选择轨迹','Choose trajectory')}" disabled></select>`}
          ${action('refresh',tx('刷新','Refresh'),'refresh-cw')}
          ${library?action('edit',tx('录制与回放','Record and replay'),'spline','primary'):action('resources',tx('轨迹库','Library'),'folder')}
          </div>
          <p class="hint" role="status">${tx('正在读取轨迹','Reading trajectories')}</p>
          <div class="tracks-content"></div>
        </section>`;
    }
    function bind(route) {
        const root=document.querySelector(`[data-tracks="${route}"]`);
        if(!root||root.dataset.bound)return;
        root.dataset.bound='true';
        const config=structuredClone(state.config), key=JSON.stringify(config), epoch=state.workbenchEpoch;
        const current=()=>root.isConnected&&studioRouteKey()===route&&epoch===state.workbenchEpoch&&JSON.stringify(state.config)===key;
        const find=selector=>root.querySelector(selector);
        const content=find('.tracks-content'),status=find('[role=status]'),select=find('select'),search=find('input[type=search]');
        let records=[],generation=0;
        const note=message=>{status.hidden=!message;status.textContent=message;};
        const fail=error=>note(error?.message||String(error));
        const exportZip=(button,id)=>artifactExport(button,async()=>{
            const result=await api.request('trajectory_export',{config,id});
            if(current())toast(tx('轨迹已导出','Trajectory exported'),false,result.path);
        });
        async function edit(id) {
            if(!await studioNavigate('workbench:replay')||!id||studioRouteKey()!=='workbench:replay')return;
            const item=[...document.querySelectorAll('[data-teach-select]')].find(button=>button.dataset.teachSelect===id);
            if(item&&!item.disabled)item.click();
            else toast(tx('请在回放页刷新并选择轨迹','Refresh and select a trajectory on the replay page'),true);
        }
        function list(){
            const query=search.value.trim().toLocaleLowerCase();
            const rows=records.filter(item=>item.name.toLocaleLowerCase().includes(query));
            note(rows.length?'':records.length?tx('没有匹配的轨迹','No matches'):tx('当前机械臂还没有存档，可在录制与回放中保存轨迹','Save a trajectory in Record and replay to see it here'));
            content.innerHTML=rows.length?`<table><thead><tr>${[tx('名称','Name'),tx('采样点','Samples'),tx('时长','Duration'),tx('保存时间','Saved'),tx('操作','Actions')].map(label=>`<th>${label}</th>`).join('')}</tr></thead><tbody>${rows.map(item=>{
                const date=new Date(item.created_at);
                return `<tr data-id="${esc(item.id)}"><td>${esc(item.name)}${item.compatible===false?`<small>${tx('历史记录','Historical')}</small>`:''}</td>
                  <td>${esc(item.samples??'—')} ${tx('点','samples')}</td><td>${duration(item)}</td><td>${Number.isFinite(date.getTime())?date.toLocaleString(state.language,{dateStyle:'short',timeStyle:'short'}):'—'}</td>
                  <td><div>${action('curves',tx('预览','Preview'),'eye')+action('edit',tx('回放页','Replay'))+action('export',tx('导出','Export'))}</div></td></tr>`;
            }).join('')}</tbody></table>`:'';
        }
        function reset(message) {
            note(message);
            content.replaceChildren();
            root.ontracksample=null;
            if(select)window.serialArmReference?.observe(null);
            return ++generation;
        }
        async function load(){
            const request=reset(tx('正在读取轨迹','Reading trajectories'));
            records=[];
            if(select){select.replaceChildren();select.disabled=true;}
            if(search)search.disabled=true;
            try{
                const data=await api.request('trajectory_list',{config});
                if(!current()||generation!==request)return;
                records=(Array.isArray(data)?data:data.items||[]).filter(item=>item?.id&&typeof item.name==='string');
                if(search){search.disabled=false;list();return;}
                if(!records.length){note(tx('尚无可预览的轨迹，请先在「示教与回放」中保存一条轨迹','Save a trajectory in Record and replay first'));return;}
                select.disabled=false;
                for(const item of records)select.add(new Option(item.name+' · '+duration(item),item.id));
                const id=selected?.key===key?selected.id:state.teachSelectedId;
                if(records.some(item=>item.id===id))select.value=id;
                await preview();
            }catch(error){if(current()&&generation===request)fail(error);}
        }
        async function preview(){
            const id=select.value;
            selected={id,key};
            const request=reset(tx('正在读取采样点','Reading samples'));
            try{
                const data=await api.request('trajectory_preview',{config,id,sample_limit:320});
                if(!current()||generation!==request)return;
                if(!data.series?.length||!data.joint_names?.length)throw Error(tx('轨迹缺少采样数据','Missing recorded samples'));
                note(data.incompatibility_reason||'');
                draw(data);
            }catch(error){if(current()&&generation===request)fail(error);}
        }
        function draw(data){
            const rows=data.series, timed=Number.isFinite(data.duration_s)&&data.duration_s>0;
            const names=data.joint_names,specs=names.map((name,i)=>jointDisplaySpec(name,data.units?.[i]));
            const colors=['#ad5077','#3f86c4','#359779','#bd722e','#8965c6','#957751','#338e9d'];
            const fraction=row=>timed?row.time/data.duration_s:row.index/(data.samples-1);
            const label=row=>timed?row.time.toFixed(3)+' s':'#'+(row.index+1);
            const visible=new Set(specs.flatMap((spec,i)=>spec.unit===specs[0].unit?[i]:[]));
            const value=(row,i)=>row.positions[i]*specs[i].factor;
            content.innerHTML=`<div class="tracks-meta"><strong>${tx('关节位置','Joint positions')}</strong>
                <span>${rows.length< data.samples?tx('抽样','Showing')+' '+rows.length+' / ':''}${data.samples} ${tx('点','samples')} · ${duration(data)}</span></div>
                <div class="tracks-legend">${names.map((name,i)=>`<button type="button" title="${esc(name)}" data-axis="${i}" style="--track-ink:${colors[i%colors.length]}">J${i+1} <output></output></button>`).join('')}</div>
                <div class="tracks-plot"><svg viewBox="0 0 640 240" preserveAspectRatio="none" aria-hidden="true"></svg><div></div></div>
                <div class="tracks-scrub"><input type="range" min="0" max="${rows.length-1}" value="0" aria-label="${tx('轨迹采样点','Trajectory sample')}"><output></output></div>
                <div class="tracks-footer"><span class="hint">${tx('拖动游标查看原始采样点','Drag to inspect recorded samples')}</span>${action('edit',tx('前往回放','Open replay'),'spline')+action('export',tx('导出','Export'))}</div>`;
            const slider=find('input[type=range]'),plot=find('.tracks-plot'),svg=plot.querySelector('svg');
            const axes=[...root.querySelectorAll('[data-axis]')],cursor=find('.tracks-scrub output');
            const marker=(observe=true)=>{
                const row=rows[slider.valueAsNumber];
                svg.querySelector('line').setAttribute('transform','translate('+640*fraction(row)+' 0)');
                axes.forEach((button,i)=>button.querySelector('output').textContent=value(row,i).toFixed(1)+specs[i].unit);
                cursor.textContent=label(row);
                slider.setAttribute('aria-valuetext',cursor.textContent);
                if(observe&&current()&&data.model_preview_available&&!workbenchConnected()&&
                    JSON.stringify(state.modelData?.native?.config?.joint_names)===JSON.stringify(names))
                    window.serialArmReference?.observe(row.positions);
            };
            function graph(observe=false){
                const all=rows.flatMap(row=>[...visible].map(i=>value(row,i)));
                let min=Math.min(...all),max=Math.max(...all);
                const gap=Math.max((max-min)*.08,.1);
                min-=gap;max+=gap;
                const unit=specs[[...visible][0]].unit;
                axes.forEach((button,i)=>button.setAttribute('aria-pressed',String(visible.has(i))));
                svg.innerHTML=[...visible].map(i=>{
                    const points=rows.map(row=>(640*fraction(row)).toFixed(2)+','+(240*(max-value(row,i))/(max-min)).toFixed(2));
                    return `<polyline points="${points.join(' ')}" fill="none" stroke="${colors[i%colors.length]}" stroke-width="2" vector-effect="non-scaling-stroke"/>`;
                }).join('')+'<line y2="240" stroke="currentColor" stroke-dasharray="4 3" vector-effect="non-scaling-stroke"/>';
                plot.lastElementChild.innerHTML=[max,(min+max)/2,min].map(n=>`<span>${n.toFixed(1)}${unit}</span>`).join('');
                marker(observe);
            }
            axes.forEach((button,i)=>button.onclick=()=>{
                if(specs[i].unit!==specs[[...visible][0]].unit)visible.clear();
                if(!visible.has(i))visible.add(i);
                else if(visible.size>1)visible.delete(i);
                graph();
            });
            const scrub=e=>{
                const rect=svg.getBoundingClientRect(),target=(e.clientX-rect.left)/rect.width;
                slider.value=rows.reduce((best,row,i)=>Math.abs(fraction(row)-target)<Math.abs(fraction(rows[best])-target)?i:best,0);
                marker();
            };
            svg.onpointerdown=e=>{svg.setPointerCapture(e.pointerId);scrub(e);};
            svg.onpointermove=e=>{if(svg.hasPointerCapture(e.pointerId))scrub(e);};
            slider.oninput=()=>marker();
            root.ontracksample=marker;
            graph(true);
        }
        if(search)search.oninput=list;
        if(select)select.onchange=preview;
        root.addEventListener('click',event=>{
            const button=event.target.closest('[data-track]');
            if(!button||!current())return;
            const id=button.closest('[data-id]')?.dataset.id||select?.value;
            switch(button.dataset.track){
                case 'refresh':load();break;
                case 'edit':operation(()=>edit(id));break;
                case 'export':exportZip(button,id);break;
                case 'curves':selected={id,key};operation(()=>studioNavigate('curves'));break;
                case 'resources':operation(()=>studioNavigate('resources'));break;
            }
        });
        load();
    }
    return {html,bind,restoreSample:()=>document.querySelector('[data-tracks="curves"]')?.ontracksample?.()};
})();
