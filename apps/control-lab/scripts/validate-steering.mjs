import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import '../dist/steering-model.js';

const m=globalThis.SteeringModel;
const near=(a,b,tol,label='')=>assert.ok(Math.abs(a-b)<=tol,`${label}: ${a} differs from ${b} (tolerance ${tol})`);
const angle=m.radians(10), turn=m.turn(angle), end=turn.at(-1);
near(end.exact.x,4.911620,1e-5,'Exact X');
near(end.exact.y,.809101,1e-5,'Exact Y');
near(end.x,4.924394,1e-5,'Euler X');
near(end.y,.728839,1e-5,'Euler Y');
near(end.heading,m.radians(18.71),m.radians(.01));
near(turn[1].x,.5,1e-12);
near(turn[1].heading,.03265314,1e-7);
assert.equal(turn[1].y,0);
assert.ok(turn[1].exact.y>0);
const mirror=m.turn(-angle), straight=m.turn(0);
turn.forEach((row,i)=>{
  near(mirror[i].x,row.x,1e-12);
  near(mirror[i].y,-row.y,1e-12);
  near(mirror[i].heading,-row.heading,1e-12);
  near(straight[i].x,5*row.time,1e-12);
  near(straight[i].exact.x,5*row.time,1e-12);
  assert.equal(straight[i].y,0);
  assert.equal(straight[i].heading,0);
});
const error=r=>Math.hypot(r.x-r.exact.x,r.y-r.exact.y);
assert.ok(error(m.turn(angle,.05).at(-1))<error(end));
const state={x:4,y:2,heading:m.radians(-5)},target={x:9,y:2};
const check=m.pursue(state,target);
near(m.degrees(check.steering),5.38,.02);
near(1/check.curvature,28.68,.01);
assert.equal(m.pursue({...state,heading:0},target).steering,0);
assert.equal(m.pursue(state,state).steering,0);
assert.equal(m.targetAt({x:79.9,y:3.5},1598,5),m.path.at(-1));
assert.equal(m.laneY(0),0);
assert.equal(m.laneY(25),1.75);
assert.equal(m.laneY(80),3.5);
const h=.001;
for(const join of [10,40]){
  const y=m.laneY(join), lo=m.laneY(join-h), hi=m.laneY(join+h);
  near((hi-lo)/(2*h),0,1e-7);
  near((hi-2*y+lo)/h**2,0,1e-5);
}

const csv=readFileSync(new URL('../dist/assets/steering/lane-change-reference.csv',import.meta.url),'utf8').trim().split(/\r?\n/);
assert.equal(csv.shift(),'t_s,x_m,y_m,heading_rad,steering_rad,cross_track_m,heading_error_rad');
assert.equal(csv.length,601);
const channels=['time','x','y','heading','steering','crossTrack','headingError'];
const tolerances=[1e-12,1e-3,1e-3,1e-4,1e-4,1e-3,1e-4];
const max=Object.fromEntries(channels.map(key=>[key,0]));
const track=m.track(5);
csv.forEach((line,i)=>{
  const values=line.split(',').map(Number);
  assert.equal(values.length,channels.length);
  channels.forEach((key,j)=>{
    const position=track[i][key];
    near(position,values[j],tolerances[j],`CSV row ${i} ${key}`);
    max[key]=Math.max(max[key],Math.abs(position-values[j]));
  });
});
near(track.at(-1).x,59.72328,1e-5);
near(track.at(-1).y,3.498025,1e-6);
near(track.at(-1).heading,.0002971,1e-7);
for(const lookahead of [3,5,8]){
  const rows=m.track(lookahead);
  assert.equal(rows.length,601);
  assert.ok(rows.every(r=>[...channels.map(key=>r[key]),r.target.x,r.target.y,r.chord,r.alpha].every(Number.isFinite)));
  assert.ok(rows.some(r=>r.steering>0)&&rows.some(r=>r.steering<0));
  assert.ok(rows.some(r=>r.heading>0&&r.steering<0));
  assert.ok(rows.every(r=>Math.abs(r.chord-lookahead)<1e-7));
  console.log(lookahead+' m lookahead',m.metrics(rows));
}
console.log('Steering geometry and Euler checks passed. CSV parity: 601 samples × 7 channels.', max);
