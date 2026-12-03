"""Authoritative SI force balance, algebraic control and old-state Euler."""
from dataclasses import dataclass
from math import cos, sin, radians, isfinite, isclose, sqrt
from types import MappingProxyType


@dataclass(frozen=True)
class Parameters:
    mass: float = 1500
    rolling: float = .015
    density: float = 1.225
    drag: float = .30
    area: float = 2.2
    gravity: float = 9.81
    kp: float = 500
    force_limit: float = 4000
    power_limit: float = 100000

    def __post_init__(self):
        for name, value in vars(self).items():
            if not isfinite(value) or value < 0 or (
                name in ('mass', 'gravity', 'force_limit', 'power_limit') and value <= 0
            ):
                raise ValueError(f'Invalid {name}')


@dataclass(frozen=True)
class State:
    x: float
    v: float


@dataclass(frozen=True)
class RoadProfile:
    schedule: tuple

    def grade_at(self, t):
        return next(grade for start, grade in reversed(self.schedule) if t >= start)


def resistances(v, theta, p):
    normal = p.mass * p.gravity * cos(theta)
    rolling = p.rolling * normal
    drag = .5 * p.density * p.drag * p.area * v**2
    grade = p.mass * p.gravity * sin(theta)
    return normal, rolling, drag, grade, rolling + drag + grade


def equilibrium(force, grade, p=Parameters()):
    residual = force - resistances(0, radians(grade), p)[-1]
    coefficient = .5 * p.density * p.drag * p.area
    return sqrt(residual / coefficient) if residual >= 0 and coefficient else None


def controller_command(mode, v, ref, theta, nominal, force, p):
    error = ref - v
    if mode == 'open_loop':
        return error, 0., 0., force
    ff = resistances(ref, theta if mode == 'grade_aware_ff_p' else nominal, p)[-1]
    correction = p.kp * error
    return error, ff, correction, ff + correction


def actuate(command, v, p, enabled):
    base = p.power_limit / p.force_limit
    capacity = p.force_limit if v <= base else p.power_limit / v
    regime = 'both' if v == base else ('force' if v < base else 'power')
    delivered = min(max(command, 0), capacity) if enabled else max(command, 0)
    saturation = 'lower' if command < 0 else regime if enabled and command > capacity else 'none'
    return capacity, delivered, delivered * v, regime, saturation


def plant_derivative(state, actual, theta, p):
    loads = resistances(state.v, theta, p)
    net = actual - loads[-1]
    return loads, net, net / p.mass


def evaluate_system(state, time, grade, config, p):
    ref, mode, enabled = config['reference_mps'], config['mode'], config['limits_enabled']
    theta = radians(grade)
    error, ff, prop, cmd = controller_command(
        mode, state.v, ref, theta, radians(config['nominal_grade_deg']), config['constant_force_N'], p)
    capacity, actual, power, regime, saturation = actuate(cmd, state.v, p, enabled)
    (normal, rolling, drag, grade_force, resistance), net, acceleration = plant_derivative(state, actual, theta, p)
    return dict(t_s=time, x_m=state.x, v_mps=state.v, v_ref_mps=ref, grade_deg=grade,
                grade_rad=theta, error_mps=error, ff_N=ff, p_N=prop, u_cmd_N=cmd,
                F_available_N=capacity, u_actual_N=actual, normal_N=normal, rolling_N=rolling,
                drag_N=drag, grade_force_N=grade_force, resistance_N=resistance, net_N=net,
                a_raw_mps2=acceleration, power_W=power, limits_enabled=enabled,
                capacity_regime=regime, saturation=saturation, boundary_active=None, a_effective_mps2=None)


def euler_step(state, signals, dt):
    trial = state.v + dt * signals['a_raw_mps2']
    speed = max(0., trial)
    return State(state.x + dt * state.v, speed), trial < 0, (speed - state.v) / dt


def validate(config):
    dt, duration = config['dt_s'], config['duration_s']
    if not all(isfinite(v) and v > 0 for v in (dt, duration)) or duration / dt > 60000:
        raise ValueError('Use positive finite dt and duration, with at most 60,000 intervals')
    if config['mode'] not in ('open_loop', 'fixed_ff_p', 'grade_aware_ff_p'):
        raise ValueError('Unknown controller mode')
    for value in (*config['initial_state'], config['reference_mps']):
        if not isfinite(value) or value < 0:
            raise ValueError('Initial position, speed and reference must be nonnegative and finite')
    if not isfinite(config['constant_force_N']) or not 0 <= config['nominal_grade_deg'] <= 15:
        raise ValueError('Invalid force or nominal grade')
    schedule = config['grade_schedule']
    if not schedule or schedule[0][0] != 0:
        raise ValueError('Grade schedule must start at zero')
    previous = -1
    for time, grade in schedule:
        if not previous < time <= duration or not 0 <= grade <= 15:
            raise ValueError('Use increasing grade times within duration and grades from 0 to 15°')
        previous = time
    for time in (duration, *(time for time, _ in schedule)):
        n = time / dt
        if not isclose(n, round(n), rel_tol=1e-9, abs_tol=1e-12):
            raise ValueError('Duration and grade changes must align with dt')


def simulate(config):
    validate(config)
    p = Parameters(**config['parameters'])
    dt = config['dt_s']
    road = RoadProfile(tuple((round(t / dt), grade) for t, grade in config['grade_schedule']))
    state = State(*config['initial_state'])
    count = round(config['duration_s'] / dt)
    rows = []
    for i in range(count + 1):
        row = evaluate_system(state, i * dt, road.grade_at(i), config, p)
        if not all(isfinite(value) for value in row.values() if isinstance(value, (float, int))):
            raise ValueError('Run exceeded the numeric range')
        if i < count:
            state, row['boundary_active'], row['a_effective_mps2'] = euler_step(state, row, dt)
        rows.append(MappingProxyType(row))
    return tuple(rows)


def named_system(config):
    import control

    p, dt = Parameters(**config['parameters']), config['dt_s']

    def signals(t, state, inputs):
        ref, grade, command = inputs
        return evaluate_system(state, t, grade, dict(config, reference_mps=ref, constant_force_N=command), p)

    def update(t, x, u, params):
        state = State(*x)
        result, _, _ = euler_step(state, signals(t, state, u), dt)
        return [result.x, result.v]

    def output(t, x, u, params):
        row = signals(t, State(*x), u)
        return [*x, row['u_actual_N'], row['a_raw_mps2']]

    return control.NonlinearIOSystem(update, output, states=['position_m', 'speed_mps'],
                                     inputs=['reference_mps', 'grade_deg', 'command_N'],
                                     outputs=['position_m', 'speed_mps', 'traction_N', 'acceleration_mps2'],
                                     dt=dt, name='vehicle_forward_euler')
