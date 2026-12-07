import {writeFileSync} from 'node:fs';
import '../dist/steering-model.js';

const model=globalThis.SteeringModel;
const runs=[3,5,8].map(d=>model.track(d));
const out=new URL('../dist/assets/steering/',import.meta.url);
const inks=['#087f83','#ad4a20','#4b629c'];

function plot(series,{xLabel,yLabel,title,equal=false}) {
  const points=series.flatMap(s=>s.points);
  const x0=Math.min(...points.map(p=>p[0])),x1=Math.max(...points.map(p=>p[0]));
  let y0=Math.min(...points.map(p=>p[1])),y1=Math.max(...points.map(p=>p[1]));
  const pad=(y1-y0||1)*.12;
  y0-=pad;y1+=pad;
  const width=900,height=250,left=78,right=875,top=63,bottom=205;
  if(equal){
    const center=(y0+y1)/2, span=(x1-x0)*(bottom-top)/(right-left);
    y0=center-span/2;y1=center+span/2;
  }
  const x=v=>left+(v-x0)/(x1-x0)*(right-left),y=v=>bottom-(v-y0)/(y1-y0)*(bottom-top);
  const text=(value,px,py,extra='')=>`<text x="${px}" y="${py}" ${extra}>${value}</text>`;
  const ticks=Array.from({length:5},(_,i)=>{
    const px=x0+(x1-x0)*i/4, py=y0+(y1-y0)*i/4;
    return `<path stroke="#d6e1e3" d="M${x(px)} ${top}V${bottom} M${left} ${y(py)}H${right}"/>`+
      text(+px.toFixed(2),x(px),bottom+17,'text-anchor="middle"')+
      text(+py.toFixed(2),left-8,y(py)+4,'text-anchor="end"');
  }).join('');
  const lines=series.map((s,i)=>{
    const path=s.points.map(([xx,yy],j)=>(j?'L':'M')+x(xx).toFixed(2)+' '+y(yy).toFixed(2)).join('');
    const dash=s.dash?' stroke-dasharray="6 4"':'';
    return `<path d="${path}" fill="none" stroke="${s.color}" stroke-width="2"${dash}/>`+
      `<path d="M${left+i*185} 46h18" stroke="${s.color}" stroke-width="2"${dash}/>`+
      text(s.label,left+i*185+24,50);
  }).join('');
  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${width} ${height}" role="img" aria-label="${title}">`+
    `<rect width="900" height="250" fill="#fff"/><g fill="#102737" font-family="system-ui,sans-serif" font-size="12">`+
    text(title,left,24,'font-size="19" font-weight="700"')+ticks+lines+
    text(xLabel,(left+right)/2,242,'text-anchor="middle"')+
    '<text text-anchor="middle" transform="translate(17 134) rotate(-90)">'+yLabel+'</text></g></svg>';
}

const labels=[3,5,8].map((d,i)=>({label:d+' m lookahead',color:inks[i]}));
const endpoint=model.turn();
const turnSeries=[
  {label:'Analytical arc',color:inks[0],points:Array.from({length:101},(_,i)=>{
    const r=model.exactTurn(i/100,model.radians(10));return [r.x,r.y];
  })},
  {label:'Forward Euler, 0.1 s',color:inks[1],dash:true,points:endpoint.map(r=>[r.x,r.y])},
];
writeFileSync(new URL('computed-turn.svg',out),plot(turnSeries,{title:'Constant +10° steering',xLabel:'X (m)',yLabel:'Y (m)',equal:true})+'\n');
const laneSeries=runs.map((track,i)=>({...labels[i],points:track.map(r=>[r.x,r.y])}));
laneSeries.unshift({label:'Assigned path',color:'#263a45',dash:true,points:model.path.filter(p=>p.x<=60).map(p=>[p.x,p.y])});
writeFileSync(new URL('computed-lane.svg',out),plot(laneSeries,{title:'Lane-change paths · lateral axis enlarged',xLabel:'X (m)',yLabel:'Y (m)'})+'\n');
for(const [slug,title,key,convert,unit] of [
  ['steering','Steering commands','steering',model.degrees,'Degrees'],
  ['cross-track','Signed cross-track errors','crossTrack',x=>x,'Metres'],
  ['heading','Heading errors','headingError',model.degrees,'Degrees'],
]){
  const data=runs.map((track,i)=>({...labels[i],points:track.map(r=>[r.time,convert(r[key])])}));
  writeFileSync(new URL('computed-'+slug+'.svg',out),plot(data,{title,xLabel:'Time (s)',yLabel:unit})+'\n');
}
console.log('Exported five Project 05 figures from the browser solver.');
