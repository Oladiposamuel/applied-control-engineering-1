(function () {
  'use strict';

  const names = {
    E01: 'Initial uphill force balance', E02: 'Ideal speed equilibrium', E03: 'Open-loop grade change',
    E04: 'One-second Euler steps', E05: 'Fixed feedforward + P', E06: 'Fixed feedforward + P',
    E07: 'Grade-aware feedforward + P', E08: '100 kW wheel-power limit', E09: 'Ideal traction',
  };
  const speed = ['Speed (m/s)', 'v_mps', 1];
  const acceleration = ['Net acceleration (m/s²)', 'a_raw_mps2', 1, true];
  const power = ['Wheel power (kW)', 'power_W', 1000, true];
  const grade = ['Grade (°)', 'grade_deg', 1, true];
  const position = ['Distance along road (m)', 'x_m', 1];
  const plots = { E01: [speed, acceleration], E02: [speed, acceleration], E03: [speed, grade],
    E04: [position, speed], E05: [speed, acceleration], E06: [speed, acceleration], E08: [speed, power] };
  const colors = ['#087f83', '#ba501b'];
  const format = (value, places = 2) => new Intl.NumberFormat('en-US', {
    minimumFractionDigits: places, maximumFractionDigits: places,
  }).format(Math.abs(value) < .5 * 10 ** -places ? 0 : value).replace('-', '−');

  function plot(container, configs, traces, [title, key, divisor, step]) {
    const width = 440, height = 170, left = 54, right = 427, top = 12, bottom = 141;
    const duration = traces[0].at(-1).t_s;
    const samples = traces.flatMap(rows => rows.map(row => row[key] / divisor));
    const hasTarget = key === 'v_mps' && configs[0].mode !== 'open_loop';
    const target = configs[0].reference_mps;
    if (hasTarget) samples.push(target);
    if (key === 'a_raw_mps2') samples.push(0);
    const min = Math.min(...samples), max = Math.max(...samples);
    const pad = (max - min || 1) * .12;
    const x = t => left + t / duration * (right - left);
    const y = value => bottom - (value - min + pad) / (max - min + 2 * pad) * (bottom - top);
    const grid = [min, (min + max) / 2, max].filter((value, i, all) => all.indexOf(value) === i)
      .map(value => '<path class="gridline" d="M'+left+' '+y(value)+'H'+right+'"/><text x="'+(left-6)+'" y="'+(y(value)+4)+'" text-anchor="end">'+format(value, key === 'a_raw_mps2' ? 2 : 1)+'</text>');
    const events = configs[0].grade_schedule.slice(1).map(([t]) => t);
    const eventLines = events.map(t => '<path class="event-line" d="M'+x(t)+' '+top+'V'+bottom+'"/>');
    const line = (value, kind) => '<path class="'+kind+'" d="M'+left+' '+y(value)+'H'+right+'"/>';
    const paths = traces.map((rows, run) => {
      const points = rows.map((r, i) => {
        const px=x(r.t_s).toFixed(2), py=y(r[key] / divisor).toFixed(2);
        return i===0 ? 'M'+px+' '+py : step ? 'H'+px+'V'+py : 'L'+px+' '+py;
      }).join('');
      return '<path d="'+points+'" stroke="'+colors[run]+'" stroke-width="2" '+(run?'stroke-dasharray="6 4"':'')+' fill="none"/>';
    });
    container.insertAdjacentHTML('beforeend','<figure class="walk-plot"><figcaption>'+title+'</figcaption>'+
      '<svg viewBox="0 0 '+width+' '+height+'" role="img" aria-label="'+title+' by simulation time"><path class="gridline" d="M'+left+' '+top+'V'+bottom+'H'+right+'"/>'+
      grid.join('')+eventLines.join('')+(hasTarget?line(target,'target-line'):'')+paths.join('')+
      '<text x="'+left+'" y="161">0 s</text><text x="'+right+'" y="161" text-anchor="end">'+duration+' s</text>'+
      '<path class="walk-cursor"/>'+traces.map((_,i)=>'<circle r="4" fill="'+colors[i]+'" class="walk-point"/>').join('')+'</svg></figure>');
    const figure=container.lastElementChild, cursor=figure.querySelector('.walk-cursor');
    const dots=[...figure.querySelectorAll('.walk-point')];
    return index => {
      const px=x(traces[0][index].t_s);
      cursor.setAttribute('d','M'+px+' '+top+'V'+bottom);
      dots.forEach((dot,i)=>{dot.setAttribute('cx',px);dot.setAttribute('cy',y(traces[i][index][key]/divisor));});
    };
  }

  function setup(section, configs) {
    const panel=section.querySelector('.vehicle-demo');
    const traces=configs.map(VehicleModel.simulate);
    const dt=configs[0].dt_s, end=traces[0].length-1;
    const event=configs[0].grade_schedule[1]?.[0];
    const eventIndex=event===undefined?null:Math.round(event/dt);
    const title=section.querySelector('h2').textContent;
    panel.innerHTML='<div class="vehicle-player"><button type="button" data-play>Play</button>'+
      '<button type="button" data-rewind>Rewind</button><button type="button" data-step>Step</button>'+
      (eventIndex===null?'':'<button type="button" data-jump>Jump to grade change</button>')+
      '<label class="vehicle-scrub">Timeline<input type="range" min="0" max="'+end+'" value="0" aria-label="'+title+' timeline"></label>'+
      '<output></output></div><div class="vehicle-comparison">'+configs.map((c,i)=>
        '<section class="walk-run"><h3>'+names[c.id]+'</h3><div class="vehicle-scene" aria-hidden="true">'+
        '<div class="vehicle-road"><div class="vehicle-car '+(i?'vehicle-car-alt':'')+'"><i></i><i></i></div>'+
        '<span class="vehicle-force-forward"></span><span class="vehicle-force-back"></span></div></div>'+
        '<dl class="vehicle-readouts"></dl></section>').join('')+'</div>'+
      '<p class="vehicle-secondary">Teal arrow shows delivered traction. Amber arrow shows total resistance. Road markings move with distance.</p>'+
      (configs.length>1?'<p class="vehicle-secondary"><span class="vehicle-legend" style="--series:'+colors[0]+'">'+names[configs[0].id]+' (solid)</span> <span class="vehicle-legend" style="--series:'+colors[1]+'">'+names[configs[1].id]+' (dashed)</span></p>':'')+
      '<div class="walk-plots"></div>';
    const timeline=panel.querySelector('input'), clock=panel.querySelector('output');
    const play=panel.querySelector('[data-play]'), step=panel.querySelector('[data-step]');
    const runs=[...panel.querySelectorAll('.walk-run')];
    const plotArea=panel.querySelector('.walk-plots');
    const updatePlots=plots[configs[0].id].map(spec=>plot(plotArea,configs,traces,spec));
    const forceScale=traces.flat().reduce((max,row)=>Math.max(max,row.u_actual_N,row.resistance_N),1);
    const scale=Math.max(1,traces[0].at(-1).t_s/12);
    play.title='Playback at '+format(scale,1)+'× simulation time';
    let index=0, elapsed=0, frame=null, previous=null;

    function show(i) {
      index=i;
      const time=traces[0][i].t_s;
      timeline.value=i;
      timeline.setAttribute('aria-valuetext',format(time)+' seconds');
      clock.textContent=format(time)+' s';
      step.disabled=i===end;
      runs.forEach((run,j)=>{
        const row=traces[j][i], road=run.querySelector('.vehicle-road');
        road.style.transform='rotate('+(-row.grade_deg)+'deg)';
        road.style.setProperty('--travel',(-(row.x_m-traces[j][0].x_m)*3%76)+'px');
        for(const [className,force] of [['forward',row.u_actual_N],['back',row.resistance_N]]) {
          const arrow=run.querySelector('.vehicle-force-'+className);
          arrow.hidden=force===0;
          arrow.style.width=(20*force/forceScale)+'%';
        }
        const metrics=[['Speed',format(row.v_mps)+' m/s'],['Acceleration',format(row.a_raw_mps2,3)+' m/s²']];
        if(configs[0].id==='E04') metrics.unshift(['Position',format(row.x_m,3)+' m']);
        else if(configs[0].id==='E08') metrics.push(['Requested',format(row.u_cmd_N,0)+' N'],
          ['Delivered',format(row.u_actual_N,0)+' N'],['Wheel power',format(row.power_W/1000,1)+' kW']);
        else if(configs[0].mode!=='open_loop') metrics.push(['Requested',format(row.u_cmd_N,0)+' N'],
          ['Delivered',format(row.u_actual_N,0)+' N'],['Speed error',format(row.error_mps)+' m/s']);
        else metrics.push(['Grade',format(row.grade_deg,0)+'°'],['Net force',format(row.net_N,0)+' N']);
        run.querySelector('dl').innerHTML=metrics.map(([label,value])=>'<div><dt>'+label+'</dt><dd>'+value+'</dd></div>').join('');
      });
      updatePlots.forEach(update=>update(i));
    }
    function pause() {
      if(frame!==null) cancelAnimationFrame(frame);
      frame=null;previous=null;play.textContent=index===end?'Replay':'Play';
    }
    function seek(i) { show(i);elapsed=traces[0][i].t_s;pause(); }
    function tick(now) {
      if(previous!==null) elapsed+=Math.min(100,now-previous)*scale/1000;
      previous=now;
      const next=Math.min(end,Math.floor(elapsed/dt+1e-9));
      if(next!==index)show(next);
      if(next===end)pause();
      else frame=requestAnimationFrame(tick);
    }
    play.onclick=()=>{
      if(frame!==null)return pause();
      if(index===end)seek(0);
      play.textContent='Pause';frame=requestAnimationFrame(tick);
    };
    step.onclick=()=>seek(Math.min(index+1,end));
    panel.querySelector('[data-rewind]').onclick=()=>seek(0);
    const jump=panel.querySelector('[data-jump]');
    if(jump)jump.onclick=()=>seek(eventIndex);
    timeline.oninput=()=>seek(Number(timeline.value));
    const observer=new IntersectionObserver(([entry])=>{if(!entry.isIntersecting)pause();});
    observer.observe(panel);
    seek(section.dataset.start==='event' ? eventIndex : 0);
  }

  async function init() {
    const response=await fetch('assets/vehicle/scenarios.json');
    if(!response.ok)throw new Error('Scenario data could not be loaded.');
    const data=await response.json();
    const byId=new Map(data.map(config=>[config.id,config]));
    for(const section of document.querySelectorAll('[data-cases]')) {
      setup(section,section.dataset.cases.split(' ').map(id=>byId.get(id)));
    }
  }
  init().catch(error=>{document.getElementById('walkthroughStatus').textContent=error.message;});
})();
