const $ = id => document.getElementById(id);
const {simulate, actuate} = VehicleModel;
const controls = [
  ['mode','Controller',['open_loop','fixed_ff_p','grade_aware_ff_p']],
  ['x','Initial position (m)',0,10000], ['v','Initial speed (m/s)',0,150],
  ['constant_force_N','Constant request (N)',-100000,100000],
  ['reference_mps','Target (m/s)',0,150], ['kp','P gain (N·s/m)',0,10000],
  ['nominal_grade_deg','Nominal grade (°)',0,15], ['grade','Initial grade (°)',0,15],
  ['second','Subsequent grade (°)',0,15], ['event','Grade change time (s), −1 disables',-1,600],
  ['force_limit','Maximum traction (N)',1,100000], ['kw','Wheel-power limit (kW)',.1,1000],
  ['mass','Mass (kg)',100,10000], ['dt_s','Time step (s)',.005,5],
  ['duration_s','Duration (s)',.005,600], ['limits_enabled','Upper limits',['true','false']],
];
const specifications = [
  ['Position (m)', [['x_m','Position']]],
  ['Speed (m/s)', [['v_mps','Speed'],['v_ref_mps','Target']]],
  ['Acceleration (m/s²)', [['a_raw_mps2','Raw']]],
  ['Speed error (m/s)', [['error_mps','Target − speed']]],
  ['Grade (°)', [['grade_deg','Grade']]],
  ['Resistance (N)', [['rolling_N','Rolling'],['drag_N','Drag'],['grade_force_N','Grade']]],
  ['Traction (N)', [['u_cmd_N','Requested'],['F_available_N','Capacity'],['u_actual_N','Delivered']]],
  ['Wheel power (kW)', [['power_W','Actual'],['limit','Limit']]],
];
const palette = ['#06767c','#b05121','#405a9d'];
const chartPanels = [];
const fmt = (v,d=2) => Number(v).toFixed(d).replace('-', '−');
const fields = new Map();
let presets, config, series, index=0, running=false, elapsed=0, previous=null, drawCursor=[];

for (const [key,title,allowed,max] of controls) {
  const label=document.createElement('label');
  label.textContent=title;
  const input=document.createElement(Array.isArray(allowed)?'select':'input');
  if (Array.isArray(allowed)) {
    const names={open_loop:'Constant force',fixed_ff_p:'Fixed feedforward + P',grade_aware_ff_p:'Grade-aware feedforward + P',true:'Enabled',false:'Ideal benchmark'};
    input.replaceChildren(...allowed.map(v=>new Option(names[v],v)));
  } else Object.assign(input,{type:'number',step:'any',min:allowed,max,required:true});
  label.append(input);
  $('fields').append(label);
  fields.set(key,input);
}
function visibility() {
  const open=fields.get('mode').value==='open_loop';
  for(const key of ['constant_force_N','reference_mps','kp','nominal_grade_deg']) {
    const input=fields.get(key);
    input.parentElement.hidden = key==='constant_force_N' ? !open : open;
    input.disabled=input.parentElement.hidden;
  }
}
fields.get('mode').onchange=visibility;

for (const [title,keys] of specifications) {
  const panel=document.createElement('section');
  panel.className='vehicle-chart';
  panel.innerHTML='<h3>'+title+'</h3><p class="vehicle-secondary">'+keys.map((x,i)=>
    '<span class="vehicle-legend" style="--series:'+palette[i%3]+'">'+x[1]+'</span>').join(' ')+'</p>';
  const canvas=document.createElement('canvas');
  canvas.setAttribute('role','img');
  canvas.setAttribute('aria-label',title+' versus simulation time');
  panel.append(canvas);
  chartPanels.push({panel,canvas});
}

function populate(c) {
  const [x,v]=c.initial_state;
  const [event,second]=c.grade_schedule[1] ?? [-1,c.grade_schedule[0][1]];
  const values={...c,...c.parameters,x,v,event,second,grade:c.grade_schedule[0][1],kw:c.parameters.power_limit/1000};
  for(const [key,input] of fields) input.value=values[key];
  visibility();
}

function graph(canvas, lines, events=[], cursor=false) {
  const w=Math.max(160,canvas.clientWidth),h=175;
  const ratio=window.devicePixelRatio || 1;
  canvas.width=w*ratio; canvas.height=h*ratio;
  const ctx=canvas.getContext('2d');
  ctx.scale(ratio,ratio);
  const points=lines.flatMap(l=>l.data);
  const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
  const xmax=Math.max(...xs,1e-9), low=Math.min(...ys), high=Math.max(...ys);
  const margin=(high-low || 1)*.12;
  const ylo=low-margin,yhi=high+margin;
  const X=v=>48+v/xmax*(w-61),Y=v=>h-30-(v-ylo)/(yhi-ylo)*(h-44);
  ctx.font='11px system-ui';ctx.fillStyle='#334754';
  const draw=(coords,color,dash=[],step=false)=>{
    ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;
    coords.forEach(([x,y],i)=>{
      if (!i) return ctx.moveTo(X(x),Y(y));
      if(step) ctx.lineTo(X(x),Y(coords[i-1][1]));
      ctx.lineTo(X(x),Y(y));
    });
    ctx.stroke();ctx.setLineDash([]);
  };
  for(let i=0;i<4;i++){
    const q=ylo+(yhi-ylo)*i/3;
    draw([[0,q],[xmax,q]],'#dedbd1');
    ctx.fillText(Number(q.toPrecision(3)),2,Y(q)+4);
  }
  ctx.fillText('0',X(0),h-10);
  const end=fmt(xmax,xmax<10?2:0)+(cursor?' s':' m/s');
  ctx.fillText(end,X(xmax)-ctx.measureText(end).width,h-10);
  for(const e of events) draw([[e,ylo],[e,yhi]],'#87929a',[3,3]);
  for(const l of lines) draw(l.data,l.color,l.dash,l.step);
  if (cursor) {
    const image=ctx.getImageData(0,0,canvas.width,canvas.height);
    return t=>{ctx.putImageData(image,0,0);draw([[t,ylo],[t,yhi]],'#101820');};
  }
  const image=ctx.getImageData(0,0,canvas.width,canvas.height);
  return (x,y,ideal)=>{
    ctx.putImageData(image,0,0);
    ctx.beginPath();
    ctx.arc(X(x),Y(y),5,0,Math.PI*2);
    ctx.fillStyle=ideal?'#b05121':'#101820';
    ctx.fill();
    ctx.strokeStyle='white';ctx.stroke();
  };
}

function drawAll() {
  if (!series) return;
  const events=config.grade_schedule.slice(1).map(x=>x[0]);
  drawCursor=specifications.map(([,keys],i)=>{
    const {canvas}=chartPanels[i];
    if (!canvas.clientWidth) return null;
    const lines=[];
    series.forEach((rows,j)=>keys.forEach(([key],k)=>{
      if (key==='limit' && !rows[0].limits_enabled || key==='v_ref_mps' && config.mode==='open_loop') return;
      const stride=Math.max(1,Math.ceil(rows.length/900));
      const data=rows.filter((r,n)=>n%stride===0 || n===rows.length-1 ||
        events.some(t=>Math.abs(r.t_s-t)<=config.dt_s*1.00001)).map(r=>[r.t_s,key==='limit' ?
        config.parameters.power_limit/1000 : r[key]/(key==='power_W'?1000:1)]);
      lines.push({data,color:palette[k%3],dash:j?[6,4]:[],
        step:['grade_deg','rolling_N','grade_force_N','u_cmd_N','u_actual_N','power_W','a_raw_mps2'].includes(key)});
    }));
    return graph(canvas,lines,events,true);
  });
  const p=config.parameters,base=p.power_limit/p.force_limit;
  const maxSpeed=series.flat().reduce((max,r)=>Math.max(max,r.v_mps),60);
  const maxActual=series.flat().reduce((max,r)=>Math.max(max,r.u_actual_N),p.force_limit);
  const speeds=Array.from({length:121},(_,i)=>i*maxSpeed/120);
  if (base>0 && base<maxSpeed) speeds.push(base);
  speeds.sort((a,b)=>a-b);
  drawEnvelopePoint=graph($('envelope'),[
    {data:speeds.map(v=>[v,actuate(0,v,p,true)[0]]),color:palette[0]},
    {data:[[0,p.force_limit],[maxSpeed,p.force_limit]],color:palette[1],dash:[4,4]},
    {data:speeds.filter(v=>v>0 && p.power_limit/v <= p.force_limit*2).map(v=>[v,p.power_limit/v]),color:palette[2],dash:[2,3]},
    {data:[[0,0],[maxSpeed,maxActual]],color:'transparent'},
  ],base<=maxSpeed?[base]:[]);
  $('baseSpeed').textContent='Base speed '+fmt(base)+' m/s. Teal capacity, orange force ceiling, blue wheel-power curve. The dot shows the current sample.';
}

let drawEnvelopePoint;
function showReadouts(id,r) {
  const rows=series.length>1 ? [
    ['Speed',fmt(r.v_mps)+' m/s'],['Net acceleration',fmt(r.a_raw_mps2,3)+' m/s²'],
    ['Requested',fmt(r.u_cmd_N,1)+' N'],['Delivered',fmt(r.u_actual_N,1)+' N'],
    ...(config.mode==='open_loop'?[['Wheel power',fmt(r.power_W/1000)+' kW']]:
      [['Speed error',fmt(r.error_mps)+' m/s']]),
  ] : [
    ['Speed',fmt(r.v_mps)+' m/s'],['Grade',fmt(r.grade_deg,1)+'°'],
    ['Net acceleration',fmt(r.a_raw_mps2,3)+' m/s²'],
    ['Requested',fmt(r.u_cmd_N,1)+' N'],[r.limits_enabled?'Available':'Available (inactive)',fmt(r.F_available_N,1)+' N'],
    ['Delivered',fmt(r.u_actual_N,1)+' N'],
  ];
  $(id).innerHTML=rows.map(([label,value])=>'<div><dt>'+label+'</dt><dd>'+value+'</dd></div>').join('');
}
function showArrows(r,traction,resistance) {
  for (const [id,value] of [[traction,r.u_actual_N],[resistance,r.resistance_N]]) {
    const arrow=$(id);
    arrow.hidden=value===0;
    arrow.style.width=(20*value/arrowScale)+'%';
  }
}

function show(i) {
  index=i;
  const r=series[0][i],first=series[0][0];
  $('timeline').value=i;
  $('clock').textContent=fmt(r.t_s)+' s';
  const event=config.grade_schedule[1];
  $('gradeReadout').textContent='Grade '+fmt(r.grade_deg,1)+'°'+
    (event && i===Math.round(event[0]/config.dt_s)?' · changed from '+fmt(config.grade_schedule[0][1],1)+'° at '+fmt(r.t_s,2)+' s':'');
  $('step').disabled=i===series[0].length-1;
  $('timeline').setAttribute('aria-valuetext',fmt(r.t_s)+' seconds');
  $('road').style.transform='rotate('+(-r.grade_deg)+'deg)';
  $('road').style.setProperty('--travel',(-(r.x_m-first.x_m)*3%76)+'px');
  if (series.length>1) {
    const other=series[1][i];
    $('comparisonRoad').style.transform='rotate('+(-other.grade_deg)+'deg)';
    $('comparisonRoad').style.setProperty('--travel',(-(other.x_m-series[1][0].x_m)*3%76)+'px');
    showArrows(other,'comparisonTraction','comparisonResistance');
    showReadouts('comparisonReadouts',other);
  }
  showArrows(r,'tractionArrow','resistArrow');
  showReadouts('readouts',r);
  drawEnvelopePoint?.(r.v_mps,r.u_actual_N,!r.limits_enabled);
  $('envelopePoint').textContent='At '+fmt(r.t_s)+' s: '+fmt(r.v_mps)+' m/s · '+fmt(r.u_actual_N,1)+' N delivered'+
    (r.limits_enabled?'':' (ideal run, upper limits inactive)');
  const bars=[['Requested',r.u_cmd_N],['Available'+(r.limits_enabled?'':' (inactive)'),r.F_available_N],['Delivered',r.u_actual_N]];
  const barScale=Math.max(forceScale,1);
  $('forces').innerHTML=bars.map(([label,val])=>label+' '+fmt(val,1)+' N<div class="vehicle-bar"><i style="left:'+
    (val<0?50-Math.abs(val)/barScale*50:50)+'%;width:'+Math.abs(val)/barScale*50+'%"></i></div>').join('');
  $('status').textContent=fmt(r.x_m)+' m along road · '+fmt(r.net_N,1)+' N net · rolling '+fmt(r.rolling_N,1)+' N · drag '+fmt(r.drag_N,1)+' N · grade '+fmt(r.grade_force_N,1)+
    ' N · '+(r.limits_enabled?'Capacity regime '+r.capacity_regime:'Ideal upper limits inactive')+
    ' · clipping '+r.saturation+(r.boundary_active?' · no-reverse clamp active':'')+
    (series.length>1?' · comparison speed '+fmt(series[1][i].v_mps)+' m/s':'');
  drawCursor.forEach(fn=>fn?.(r.t_s));
  $('evidence').querySelectorAll('tr[data-index]').forEach(tr=>tr.setAttribute('aria-current',String(Number(tr.dataset.index)===i)));
}
let forceScale=1, arrowScale=1;
const eulerExpected=[[100,25,.163307947],[125,25.163307947,.161100185],[150.163307947,25.324408132,.158908185],
  [175.487716079,25.483316318,.156732306],[200.971032397,25.640048624,.154572888]];
const checks={E01:[0,'a_raw_mps2',1.557278780488,1e-8],E02:[-1,'v_mps',78.602798471804,.05],
  E03:[100,'a_raw_mps2',-.846815197590,1e-8],E04:[4,'v_mps',25.64004862353,1e-6],E05:[0,'u_cmd_N',3255.038079268091,1e-5],
  E06:[100,'a_raw_mps2',-.846815197590,1e-8],E07:[-1,'v_mps',25,1e-8],E08:[0,'u_actual_N',2500,1e-5],E09:[0,'a_raw_mps2',1.233878780488,1e-8]};
function evidence(custom) {
  const [i,key,expected,tolerance]=checks[config.id];
  const actual=series[0].at(i)?.[key];
  $('evidence').textContent=custom?'Preset oracle checks apply to original inputs.':
    (Math.abs(actual-expected)<=tolerance?'Pass':'Fail')+' · '+key+' expected '+expected+' · computed '+Number(actual.toPrecision(12))+' · absolute tolerance '+tolerance;
  if (config.id!=='E04' || custom) return;
  $('evidence').insertAdjacentHTML('beforeend','<div class="vehicle-table"><table><thead><tr><th>Time (s)</th><th>Position (m)</th><th>Speed (m/s)</th><th>Acceleration (m/s²)</th><th>Check</th></tr></thead><tbody>'+
    series[0].map((r,j)=>'<tr data-index="'+j+'"><td><button type="button" data-seek="'+j+'">'+fmt(r.t_s,0)+'</button></td><td>'+fmt(r.x_m,6)+'</td><td>'+fmt(r.v_mps,6)+'</td><td>'+fmt(r.a_raw_mps2,6)+'</td><td>'+
      ([r.x_m,r.v_mps,r.a_raw_mps2].every((n,k)=>Math.abs(n-eulerExpected[j][k])<1e-6)?'Pass':'Fail')+'</td></tr>').join('')+'</tbody></table></div>');
  $('evidence').querySelectorAll('[data-seek]').forEach(b=>b.onclick=()=>seek(Number(b.dataset.seek)));
}

function stop() { running=false; previous=null; $('play').textContent='Play'; }
function seek(i) { stop(); elapsed=series[0][i].t_s; show(i); }
function install(c,custom=false,other=null) {
  const next=[simulate(c)];
  if (other) next.push(simulate(other));
  config=c;series=next;
  $('comparisonPanel').hidden=!other;
  $('primaryTitle').textContent=other?(c.id==='E06'?'Fixed feedforward + P':'Power-limited traction'):c.description;
  $('comparisonTitle').textContent=c.id==='E06'?'Grade-aware feedforward + P':'Ideal traction';
  $('scene').setAttribute('aria-label',c.id+' vehicle schematic');
  if(other)$('comparisonScene').setAttribute('aria-label',other.id+' vehicle schematic');
  forceScale=series[0].reduce((max,r)=>Math.max(max,Math.abs(r.u_cmd_N),r.F_available_N,r.u_actual_N),1);
  arrowScale=series.flat().reduce((max,r)=>Math.max(max,r.u_actual_N,r.resistance_N),1);
  const mainCharts=c.mode==='open_loop' && (c.id==='E08'||c.id==='E09')?[1,6,7]:[1,2,4];
  for(const i of mainCharts) $('charts').append(chartPanels[i].panel);
  chartPanels.forEach(({panel},i)=>{if(!mainCharts.includes(i))$('extraCharts').append(panel);});
  $('gradeJump').hidden=c.grade_schedule.length<2;
  $('timeline').max=series[0].length-1;
  $('scenarioNote').textContent=c.id+' · '+c.description+' · Δt = '+c.dt_s+' s'+
    (c.mode==='open_loop'?' · Reference speed is informational in open loop.':'');
  $('plotLegend').textContent=other?'Solid '+c.id+' · dashed '+other.id+'. Signal colors follow the labels in each chart.':'Vertical cursor follows the schematic. Capacity is theoretical when upper limits are inactive.';
  $('message').textContent=[c.dt_s>.25?'Coarse Euler step. Compare with a smaller Δt.':'',
    c.mode!=='open_loop' && series[0].some(r=>r.ff_N>actuate(0,c.reference_mps,c.parameters,true)[0])?'Target feedforward exceeds configured capacity on this grade.':''].filter(Boolean).join(' ');
  evidence(custom);drawAll();seek(0);instant();
  for (const id of ['play','rewind','step','gradeJump','timeline','csv','json']) $(id).disabled=false;
}

function loadPreset(c) { populate(c);install(c); }
function instant() {
  const v=Number($('instantSpeed').value), u=Number($('instantForce').value);
  const [capacity,actual,power,regime,saturation]=actuate(u,v,config.parameters,true);
  $('instantResult').textContent='Capacity '+fmt(capacity,3)+' N · delivered '+fmt(actual,3)+' N · '+fmt(power/1000,3)+' kW · '+regime+' regime · clipping '+saturation+' (limits enabled for this check)';
}
function download(ext) {
  const rows=series[0];
  const keys=Object.keys(rows[0]);
  const data=ext==='json'?JSON.stringify({schema_version:1,solver:'forward_euler',config,rows}):
    [keys.join(','),...rows.map(r=>keys.map(key=>r[key]??'').join(','))].join('\n');
  const url=URL.createObjectURL(new Blob([data],{type:ext==='json'?'application/json':'text/csv'}));
  const a=document.createElement('a');a.href=url;a.download='vehicle-'+config.id+'.'+ext;a.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
}
function tick(now) {
  if(running){
    if(previous!==null) elapsed+=(now-previous)/1000*Number($('rate').value);
    previous=now;
    const i=Math.min(series[0].length-1,Math.floor(elapsed/config.dt_s));
    if(i!==index) show(i);
    if(i===series[0].length-1) stop();
  }
  requestAnimationFrame(tick);
}
async function init() {
  const response=await fetch('assets/vehicle/scenarios.json');
  if (!response.ok) throw Error('Could not load worked examples.');
  presets=await response.json();
  const get=id=>presets.find(c=>c.id===id);
  $('scenario').replaceChildren(...presets.map(c=>new Option(c.id+' · '+c.description,c.id)));
  $('scenario').onchange=()=>{ $('comparison').value='';loadPreset(get($('scenario').value)); };
  $('comparison').onchange=()=>{
    const value=$('comparison').value;
    if(!value) return loadPreset(get($('scenario').value));
    const c=get(value),other=get(value==='E06'?'E07':'E09');
    $('scenario').value=value;populate(c);install(c,false,other);
  };
  $('reset').onclick=()=>{$('scenario').onchange();};
  $('nominal').onclick=()=>{$('scenario').value='E01';$('scenario').onchange();};
  $('parameters').onsubmit=event=>{
    event.preventDefault();stop();
    const value=k=>Number(fields.get(k).value);
    const c=structuredClone(get($('scenario').value));
    for(const k of ['constant_force_N','nominal_grade_deg','reference_mps','dt_s','duration_s']) c[k]=value(k);
    for(const k of ['mass','kp','force_limit']) c.parameters[k]=value(k);
    c.parameters.power_limit=value('kw')*1000;
    c.mode=fields.get('mode').value;c.limits_enabled=fields.get('limits_enabled').value==='true';
    c.initial_state=[value('x'),value('v')];
    c.grade_schedule=value('event')===0?[[0,value('second')]]:[[0,value('grade')]];
    if(value('event')>0)c.grade_schedule.push([value('event'),value('second')]);
    try { install(c,true);$('comparison').value=''; }
    catch(error) {
      $('message').textContent=error.message+' The previous valid trace is still shown.';
      for (const id of ['play','rewind','step','gradeJump','timeline','csv','json']) $(id).disabled=true;
    }
  };
  $('timeline').oninput=()=>seek(Number($('timeline').value));
  $('rewind').onclick=()=>seek(0);
  $('step').onclick=()=>seek(Math.min(index+1,series[0].length-1));
  $('gradeJump').onclick=()=>seek(Math.round(config.grade_schedule[1][0]/config.dt_s));
  $('moreCharts').ontoggle=()=>{drawAll();show(index);};
  $('play').onclick=()=>{
    if(running)return stop();
    if(index===series[0].length-1)seek(0);
    running=true;previous=null;$('play').textContent='Pause';
  };
  $('instant').onsubmit=event=>{event.preventDefault();instant();};
  for(const [id,request] of [['request1000',1000],['request4000',4000]]) {
    $(id).onclick=()=>{$('instantSpeed').value=40;$('instantForce').value=request;instant();};
  }
  $('csv').onclick=()=>download('csv');$('json').onclick=()=>download('json');
  window.addEventListener('resize',()=>{drawAll();show(index);});
  $('comparison').value='E06';$('comparison').onchange();$('gradeJump').onclick();
  requestAnimationFrame(tick);
}
init().catch(error=>{$('message').textContent=error.message;});
