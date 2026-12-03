(function (root) {
  'use strict';
  function loads(v, theta, p) {
    const normal = p.mass * p.gravity * Math.cos(theta);
    const rolling = p.rolling * normal;
    const drag = .5 * p.density * p.drag * p.area * v ** 2;
    const grade = p.mass * p.gravity * Math.sin(theta);
    return [normal, rolling, drag, grade, rolling + drag + grade];
  }

  function actuate(command, speed, p, enabled) {
    const base = p.power_limit / p.force_limit;
    const capacity = speed <= base ? p.force_limit : p.power_limit / speed;
    const regime = speed === base ? 'both' : speed < base ? 'force' : 'power';
    const actual = enabled ? Math.min(Math.max(command, 0), capacity) : Math.max(command, 0);
    return [capacity, actual, actual * speed, regime, command < 0 ? 'lower' : enabled && command > capacity ? regime : 'none'];
  }

  function step(x, v, time, grade, c, integrate) {
    const p = c.parameters, dt = c.dt_s, ref = c.reference_mps;
    const theta = grade * Math.PI / 180, error = ref - v;
    const open = c.mode === 'open_loop';
    const ff = open ? 0 : loads(ref, c.mode === 'fixed_ff_p' ? c.nominal_grade_deg * Math.PI / 180 : theta, p)[4];
    const proportional = open ? 0 : p.kp * error;
    const command = open ? c.constant_force_N : ff + proportional;
    const [capacity, actual, power, regime, saturation] = actuate(command, v, p, c.limits_enabled);
    const [normal, rolling, drag, gradeForce, resistance] = loads(v, theta, p);
    const net = actual - resistance, acceleration = net / p.mass;
    const trial = v + dt * acceleration, nextSpeed = Math.max(0, trial);
    return [{
      t_s: time, x_m: x, v_mps: v, v_ref_mps: ref, grade_deg: grade, grade_rad: theta,
      error_mps: error, ff_N: ff, p_N: proportional, u_cmd_N: command,
      F_available_N: capacity, u_actual_N: actual, normal_N: normal, rolling_N: rolling,
      drag_N: drag, grade_force_N: gradeForce, resistance_N: resistance, net_N: net,
      a_raw_mps2: acceleration, power_W: power, limits_enabled: c.limits_enabled,
      capacity_regime: regime, saturation, boundary_active: integrate ? trial < 0 : null,
      a_effective_mps2: integrate ? (nextSpeed - v) / dt : null,
    }, x + dt * v, nextSpeed];
  }

  function simulate(c) {
    const dt = c.dt_s, duration = c.duration_s, count = Math.round(duration / dt);
    const aligned = t => Math.abs(t / dt - Math.round(t / dt)) <= Math.max(1e-12, 1e-9 * Math.abs(t / dt));
    if (![dt,duration].every(x => Number.isFinite(x) && x > 0) || duration / dt > 60000 || !aligned(duration)) {
      throw Error('Use positive duration aligned with Δt and at most 60,000 intervals.');
    }
    if (!['open_loop','fixed_ff_p','grade_aware_ff_p'].includes(c.mode) ||
        ![...c.initial_state, c.reference_mps].every(x => Number.isFinite(x) && x >= 0) ||
        !Number.isFinite(c.constant_force_N) || !(c.nominal_grade_deg >= 0 && c.nominal_grade_deg <= 15)) {
      throw Error('Check controller, force, initial state, reference and nominal grade.');
    }
    for (const [key,value] of Object.entries(c.parameters)) {
      if (!Number.isFinite(value) || value < 0 || (['mass','gravity','force_limit','power_limit'].includes(key) && value <= 0)) {
        throw Error('Invalid ' + key);
      }
    }
    if (c.grade_schedule[0]?.[0] !== 0 || c.grade_schedule.some(([t,g], i) =>
      !(t >= 0 && t <= duration && g >= 0 && g <= 15 && aligned(t)) ||
      (i && t <= c.grade_schedule[i-1][0]))) throw Error('Grade changes must be within the run and aligned with Δt. Use 0–15°.');
    let [x,v] = c.initial_state, event = 0;
    const rows = [];
    for (let i = 0; i <= count; i++) {
      if (event + 1 < c.grade_schedule.length && i >= Math.round(c.grade_schedule[event + 1][0] / dt)) event++;
      const [row, nextX, nextV] = step(x,v,i*dt,c.grade_schedule[event][1],c,i<count);
      if (Object.values(row).some(value => typeof value === 'number' && !Number.isFinite(value))) throw Error('Run exceeded the numeric range.');
      rows.push(row);
      x = nextX;
      v = nextV;
    }
    return rows;
  }
  root.VehicleModel = { simulate, actuate };
})(globalThis);
