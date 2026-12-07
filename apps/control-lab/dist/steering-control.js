const $ = id=>document.getElementById(id);
const model=globalThis.SteeringModel;
const colors=['#087f83','#ad4a20','#4b629c'];
const lookaheads=[3,5,8];
const laneRuns=lookaheads.map(distance=>model.track(distance));
const turnRows=model.turn();
const fmt=(value,places=2)=>(Math.abs(value)<.5*10**-places?0:value).toFixed(places).replace('-', '−');
let mode='turn', run=1, rows=turnRows, index=0, elapsed=0, frame=null, previous=null;

function canvasFor(canvas) {
  const w=canvas.clientWidth,h=canvas.clientHeight,scale=devicePixelRatio||1;
  if(canvas.width!==Math.round(w*scale)||canvas.height!==Math.round(h*scale)){
    canvas.width=Math.round(w*scale);canvas.height=Math.round(h*scale);
  }
  const context=canvas.getContext('2d');
  context.setTransform(scale,0,0,scale,0,0);
  context.clearRect(0,0,w,h);
  return {context,w,h};
}
function stroke(context,points,color,width=2,dash=[]) {
  context.beginPath();
  points.forEach(([x,y],i)=>i?context.lineTo(x,y):context.moveTo(x,y));
  context.strokeStyle=color;context.lineWidth=width;context.setLineDash(dash);
  context.stroke();context.setLineDash([]);
}
function dot(context,x,y,r,color) {
  context.beginPath();context.arc(x,y,r,0,2*Math.PI);context.fillStyle=color;context.fill();
}
function arrow(context,x,y,angle,length,color) {
  const tip=[x+length*Math.cos(angle), y+length*Math.sin(angle)];
  const head=side=>[tip[0]-7*Math.cos(angle+side*.52),tip[1]-7*Math.sin(angle+side*.52)];
  stroke(context,[[x,y],tip],color);
  stroke(context,[head(-1),tip,head(1)],color);
}

function drawMap(row) {
  const {context:c,w,h}=canvasFor($('steeringMap'));
  if (!w||!h) return;
  const lane=mode==='lane', close=lane&&w<600;
  const minX=close?Math.max(-2,row.x-8):lane?-2:-1;
  const span=close?23:lane?73:11;
  const k=(w-36)/span;
  const X=x=>18+(x-minX)*k, Y=y=>h*.58-(y-(lane?1.75:0))*k;
  const P=p=>[X(p.x),Y(p.y)];
  const viewEnd=minX+span;
  c.font='12px system-ui';c.fillStyle='#dce9ee';
  c.fillText(close?'Equal scales · camera follows rear axle':'Equal scales · top-down map',14,19);
  arrow(c,w-67,37,0,29,'#cfdee4');c.fillText('+X',w-30,41);
  arrow(c,w-67,37,-Math.PI/2,18,'#cfdee4');c.fillText('+Y',w-86,16);
  if(lane){
    for(const y of [0,3.5])stroke(c,[[X(minX),Y(y)],[X(viewEnd),Y(y)]],'#718d9a',1,[4,5]);
    stroke(c,model.path.map(P),'#f1f4f6',1.4,[5,5]);
  }else{
    stroke(c,[[X(minX),Y(0)],[X(viewEnd),Y(0)]],'#718d9a',1,[4,5]);
    const exact=Array.from({length:101},(_,i)=>model.exactTurn(i/100,turnRows[0].steering));
    stroke(c,exact.map(P),'#ffbb79',2,[4,4]);
    stroke(c,turnRows.map(P),'#6c999e',1);
    dot(c,...P(row.exact),4,'#ffbb79');
  }
  stroke(c,rows.slice(0,index+1).map(P),'#61e0d4',2.5);
  const [x,y]=P(row), angle=-row.heading;
  const front={x:row.x+model.L*Math.cos(row.heading),y:row.y+model.L*Math.sin(row.heading)};
  const [fx,fy]=P(front);
  if(row.target){
    const target=P(row.target);
    stroke(c,[[x,y],target],'#ffbb79',1.6,[4,3]);
    dot(c,...target,5,'#ffbb79');
    c.fillText('Target',Math.min(w-43,target[0]+8),target[1]-8);
  }
  c.save();c.translate(x,y);c.rotate(angle);
  c.fillStyle='#1f5964';c.strokeStyle='#84e8df';c.lineWidth=1.3;
  c.beginPath();c.roundRect(-.55*k,-.78*k,(model.L+1.1)*k,1.56*k,Math.min(5,.35*k));c.fill();c.stroke();
  c.restore();
  stroke(c,[[x,y],[fx,fy]],'#cfe9ec',1.6);
  dot(c,x,y,4,'#61e0d4');
  arrow(c,fx,fy,angle-row.steering,Math.max(lane?27:17,k*.9),'#89fff1');
  const gauge=lane?5:1, sx=18, sy=h-20;
  stroke(c,[[sx,sy],[sx+gauge*k,sy]],'#dce9ee',1.5);
  c.fillText(gauge+' m',sx,sy-6);
}

function chart(canvas,key,convert) {
  const {context:c,w,h}=canvasFor(canvas);
  if(!w||!h)return;
  const max=Math.max(...laneRuns.flatMap(track=>track.map(r=>Math.abs(convert(r[key])))))*1.12;
  const X=t=>41+t/12*(w-55),Y=v=>10+(max-v)/(2*max)*(h-36);
  c.font='11px system-ui';c.fillStyle='#334754';
  for(const v of [-max*.86,0,max*.86]){
    stroke(c,[[X(0),Y(v)],[X(12),Y(v)]],'#d1dadc',1);
    c.fillText(fmt(v,key==='crossTrack'?2:1),3,Y(v)+3);
  }
  c.fillText('0 s',X(0),h-7);c.fillText('12 s',X(12)-22,h-7);
  const order=[0,1,2].filter(i=>i!==run).concat(run);
  for(const i of order){
    c.globalAlpha=i===run?1:.54;
    stroke(c,laneRuns[i].map(r=>[X(r.time),Y(convert(r[key]))]),colors[i],i===run?2:1.2);
  }
  c.globalAlpha=1;
  const row=rows[index];
  stroke(c,[[X(row.time),Y(-max)],[X(row.time),Y(max)]],'#102737',1,[4,3]);
  dot(c,X(row.time),Y(convert(row[key])),4,colors[run]);
}

function show(i) {
  index=i;
  const row=rows[i], angle=model.degrees(row.heading), delta=model.degrees(row.steering);
  $('steeringTime').value=i;
  $('steeringTime').setAttribute('aria-valuetext',fmt(row.time)+' seconds');
  $('steeringClock').textContent=fmt(row.time)+' s';
  $('steeringStep').disabled=i===rows.length-1;
  const readings=[['Rear axle X',fmt(row.x,3)+' m'],['Rear axle Y',fmt(row.y,3)+' m'],
    ['Heading ψ',fmt(angle)+'°'],['Front steering δ',fmt(delta)+'°']];
  if(row.target)readings.push(['Chord',fmt(row.chord)+' m'],['Cross-track error',fmt(row.crossTrack,3)+' m'],
    ['Heading error',fmt(model.degrees(row.headingError),3)+'°']);
  else readings.push(['Exact arc X',fmt(row.exact.x,3)+' m'],['Exact arc Y',fmt(row.exact.y,3)+' m']);
  $('steeringState').innerHTML=readings.map(([label,value])=>'<div><dt>'+label+'</dt><dd>'+value+'</dd></div>').join('');
  $('steeringInsight').textContent=mode==='turn'
    ?'Forward Euler uses the heading at the start of each step. For the first step it is 0°, so the lateral increment is zero.'
    :row.heading>1e-4&&row.steering< -1e-4
      ?'The body still points left of +X while the front wheel steers right. This turns the heading back toward the road direction.'
      :'Pure pursuit steers toward the target chord. Positive steering turns left and negative steering turns right.';
  drawMap(row);
  if(mode==='lane'){
    chart($('steeringChart'),'steering',model.degrees);
    chart($('crossTrackChart'),'crossTrack',x=>x);
    chart($('headingErrorChart'),'headingError',model.degrees);
  }
}

function pause(){
  if(frame!==null)cancelAnimationFrame(frame);
  frame=null;previous=null;
  $('steeringPlay').textContent=index===rows.length-1?'Replay':'Play';
}
function seek(i){elapsed=rows[i].time;show(i);pause();}
function tick(now){
  if(previous!==null)elapsed+=Math.min(100,now-previous)/1000;
  previous=now;
  const end=rows.length-1, next=Math.min(end,Math.floor(elapsed/rows[1].time+1e-9));
  if(next!==index)show(next);
  if(next===end)pause();
  else frame=requestAnimationFrame(tick);
}

function select(){
  mode=document.querySelector('input[name=run]:checked').value;
  run=lookaheads.indexOf(Number(document.querySelector('input[name=lookahead]:checked').value));
  const lane=mode==='lane';
  rows=lane?laneRuns[run]:turnRows;
  $('steeringTime').max=rows.length-1;
  $('steeringLookahead').hidden=!lane;
  $('steeringCountersteer').hidden=!lane;
  $('steeringErrors').hidden=!lane;
  $('steeringExplanation').textContent=lane
    ?'How must the steering change to move into the next lane and finish facing forward? The vehicle follows the assigned centreline at 5 m/s, with a 0.02 s step.'
    :'A +10° steering angle and 2.7 m wheelbase produce a 15.31 m rear-axle radius. Step through the first second at 0.1 s intervals.';
  $('steeringKey').textContent=lane
    ?'Teal dot and trail: rear axle. Teal arrow at the front axle: wheel direction. Gold: target chord. White dashed: centreline. Charts use teal for 3 m, orange for 5 m and blue for 8 m.'
    :'Teal dot and trail: Euler rear axle. Teal arrow at the front axle: wheel direction. Gold dot and dashed arc: analytical rear axle.';
  seek(0);
}

$('steeringMode').onchange=select;
$('steeringLookahead').onchange=select;
$('steeringTime').oninput=()=>seek(Number($('steeringTime').value));
$('steeringReset').onclick=()=>seek(0);
$('steeringStep').onclick=()=>seek(Math.min(index+1,rows.length-1));
$('steeringCountersteer').onclick=()=>{
  const sample=rows.findIndex(row=>row.heading>model.radians(2)&&row.steering<model.radians(-.4));
  if(sample>=0)seek(sample);
};
$('steeringPlay').onclick=()=>{
  if(frame!==null)return pause();
  if(index===rows.length-1)seek(0);
  $('steeringPlay').textContent='Pause';
  frame=requestAnimationFrame(tick);
};
$('steeringCsv').onclick=()=>{
  const lane=mode==='lane';
  const header='t_s,x_m,y_m,heading_rad,steering_rad,'+
    (lane?'cross_track_m,heading_error_rad,target_x_m,target_y_m,chord_m':'exact_x_m,exact_y_m');
  const lines=rows.map(r=>[r.time,r.x,r.y,r.heading,r.steering,
    ...(lane?[r.crossTrack,r.headingError,r.target.x,r.target.y,r.chord]:[r.exact.x,r.exact.y])].join(','));
  const url=URL.createObjectURL(new Blob([[header,...lines].join('\n')+'\n'],{type:'text/csv'}));
  const link=document.createElement('a');
  link.href=url;link.download=lane?'lane-change-'+lookaheads[run]+'m.csv':'constant-steering.csv';link.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
};
$('steeringMetrics').innerHTML=laneRuns.map((track,i)=>{
  const {peak,rms,peakSteering}=model.metrics(track);
  return '<tr><th scope="row">'+lookaheads[i]+' m</th><td>'+fmt(peak,4)+'</td><td>'+fmt(rms,4)+'</td><td>'+fmt(peakSteering,3)+'</td></tr>';
}).join('');
new ResizeObserver(()=>show(index)).observe($('steeringMap'));
select();
