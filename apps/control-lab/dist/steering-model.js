(function (root) {
  'use strict';
  const L = 2.7, speed = 5;
  const radians = degrees => degrees * Math.PI / 180;
  const degrees = radians => radians * 180 / Math.PI;
  const wrap = angle => Math.atan2(Math.sin(angle), Math.cos(angle));
  const yawRate = steering => speed * Math.tan(steering) / L;

  function euler({x, y, heading}, steering, dt) {
    return {
      x: x + dt * speed * Math.cos(heading),
      y: y + dt * speed * Math.sin(heading),
      heading: heading + dt * yawRate(steering),
    };
  }

  function exactTurn(time, steering) {
    const rate = yawRate(steering), heading = rate * time;
    if (rate === 0) return {x: speed * time, y: 0, heading};
    return {x: speed * Math.sin(heading) / rate,
      y: speed * 2 * Math.sin(heading / 2)**2 / rate, heading};
  }

  function turn(steering = radians(10), dt = .1) {
    const count = Math.round(1 / dt);
    if (!Number.isFinite(steering) || Math.abs(steering) >= Math.PI/2 ||
        !Number.isFinite(dt) || dt <= 0 || count > 10000 || Math.abs(count*dt-1)>1e-10) {
      throw new RangeError('Use finite steering below 90° and a positive step dividing one second.');
    }
    const rows = [];
    let state = {x: 0, y: 0, heading: 0};
    for (let i=0; i<=count; i++) {
      const time = i*dt;
      rows.push({time, ...state, steering, exact: exactTurn(time, steering)});
      if (i<count) state = euler(state, steering, dt);
    }
    return rows;
  }

  function laneY(x) {
    const u = Math.min(1, Math.max(0, (x-10)/30));
    return 3.5*u**3*(10-15*u+6*u**2);
  }
  const path = Array.from({length:1601}, (_, i) => {
    const x=.05*i;
    return Object.freeze({x, y:laneY(x)});
  });
  Object.freeze(path);
  const distance = (a,b) => Math.hypot(a.x-b.x, a.y-b.y);

  function pursue(state, target) {
    const dx = target.x-state.x, dy = target.y-state.y;
    const chord = Math.hypot(dx,dy);
    const lateral = -Math.sin(state.heading)*dx + Math.cos(state.heading)*dy;
    if (chord===0) return {chord, lateral:0, alpha:0, curvature:0, steering:0};
    const curvature = 2*lateral/(chord*chord);
    return {chord, lateral, alpha:wrap(Math.atan2(dy,dx)-state.heading), curvature,
      steering:Math.atan2(2*L*lateral, chord*chord)};
  }

  function targetAt(state, closest, lookahead, reference=path) {
    let end = closest;
    while (end<reference.length-1 && distance(reference[end],state)<lookahead) end++;
    let hi = reference[end], lo = reference[Math.max(closest,end-1)];
    if (distance(lo,state)<lookahead && distance(hi,state)>=lookahead) {
      for (let i=0;i<24;i++) {
        const mid={x:(lo.x+hi.x)/2,y:(lo.y+hi.y)/2};
        if(distance(mid,state)<lookahead)lo=mid;
        else hi=mid;
      }
    }
    return hi;
  }

  function track(lookahead=5) {
    if (!Number.isFinite(lookahead) || lookahead<=0) throw new RangeError('Lookahead must be positive.');
    let state = {x:0,y:0,heading:0}, closest=0;
    const rows=[];
    for(let i=0;i<=600;i++){
      let best=distance(path[closest],state);
      for(let j=closest+1;j<path.length;j++){
        const d=distance(path[j],state);
        if(d<best){best=d;closest=j;}
      }
      const target=targetAt(state,closest,lookahead);
      const {steering,chord,alpha}=pursue(state,target);
      const a=path[Math.max(0,closest-1)], b=path[Math.min(path.length-1,closest+1)];
      const tangent=Math.atan2(b.y-a.y,b.x-a.x);
      const ref=path[closest];
      const crossTrack=-(state.x-ref.x)*Math.sin(tangent)+(state.y-ref.y)*Math.cos(tangent);
      rows.push({time:i*.02,...state,steering,target,chord,alpha,crossTrack, headingError:wrap(state.heading-tangent)});
      if(i<600)state=euler(state,steering,.02);
    }
    return rows;
  }

  function metrics(rows) {
    return {
      peak:Math.max(...rows.map(r=>Math.abs(r.crossTrack))),
      rms:Math.sqrt(rows.reduce((sum,r)=>sum+r.crossTrack**2,0)/rows.length),
      peakSteering:Math.max(...rows.map(r=>Math.abs(degrees(r.steering)))),
    };
  }

  root.SteeringModel={L,speed,radians,degrees,yawRate,exactTurn,turn,laneY,path,pursue,targetAt,track,metrics};
})(globalThis);
