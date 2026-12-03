from math import radians
import pytest
from vehicle.cli import configs
from vehicle.model import Parameters, State, actuate, equilibrium, resistances, simulate, named_system

CASES = {c['id']: c for c in configs()}
P = Parameters()


@pytest.mark.parametrize('speed,drag', [(20,161.7),(22,195.657),(25,252.65625),(40,646.8)])
def test_loads(speed, drag):
    _, rolling, actual, grade, _ = resistances(speed, radians(5), P)
    assert (rolling, actual, grade) == pytest.approx((219.8850747363, drag, 1282.4967545318), abs=1e-5)


@pytest.mark.parametrize('speed,command,cap,actual,regime,clip', [
    (0,5000,4000,4000,'force','force'), (10,1000,4000,1000,'force','none'),
    (25,1755.038,4000,1755.038,'both','none'), (40,1000,2500,1000,'power','none'),
    (40,5000,2500,2500,'power','power'), (50,4000,2000,2000,'power','power'),
    (0,-5,4000,0,'force','lower'),
])
def test_actuator(speed,command,cap,actual,regime,clip):
    assert actuate(command,speed,P,True) == (cap,actual,actual*speed,regime,clip)
    assert actuate(6000,20,Parameters(force_limit=5000,power_limit=60000),True)[1] == 3000


@pytest.mark.parametrize('name,a', [('E01',1.557278780488),('E05',1.0379995),('E08',.233878780488),('E09',1.233878780488)])
def test_initial(name,a):
    first = simulate(CASES[name])[0]
    assert first['a_raw_mps2'] == pytest.approx(a,abs=1e-8)
    if name=='E05':
        assert (first['ff_N'],first['p_N'],first['u_cmd_N']) == pytest.approx((1755.038079268091,1500,3255.038079268091))


def test_euler_table_and_position_independence():
    config = CASES['E04']
    expected = [(100,25,.163307947154606),(125,25.163307947154607,.161100185140328),
                (150.1633079471546,25.324408132294934,.158908185220449),
                (175.48771607944954,25.483316317515385,.156732306014468),
                (200.97103239696492,25.640048623529854,.154572887978732)]
    for a,b in zip(simulate(config),expected,strict=True):
        assert (a['x_m'],a['v_mps'],a['a_raw_mps2']) == pytest.approx(b, abs=1e-8)
    assert simulate(dict(config,initial_state=[500,25]))[0]['a_raw_mps2']==simulate(config)[0]['a_raw_mps2']


def test_equilibrium_and_grade_transition():
    assert equilibrium(4000,5) == pytest.approx(78.602798471804)
    assert equilibrium(4000,10) == pytest.approx(55.101982795282)
    assert simulate(CASES['E02'])[-1]['v_mps'] == pytest.approx(78.6028, abs=.05)
    for name in ('E03','E06','E07'):
        rows=simulate(CASES[name])
        before,event=rows[99:101]
        assert (before['grade_deg'],event['grade_deg'])==(5,10)
        assert event['v_mps']==pytest.approx(before['v_mps']+.1*before['a_raw_mps2'])
        assert event['drag_N']==pytest.approx(before['drag_N'])
        assert event['a_raw_mps2']==pytest.approx(0 if name=='E07' else -.846815197590, abs=1e-8)
        if name=='E03':
            assert rows[-1]['v_mps']==pytest.approx(55.1019828,abs=.2)
        if name=='E06':
            assert rows[-1]['error_mps']>1
            assert event['ff_N']==before['ff_N']
        if name=='E07':
            assert abs(rows[-1]['error_mps'])<1e-8
            assert event['ff_N']==pytest.approx(3025.260875652500)
            assert before['F_available_N']==4000
            assert before['u_actual_N']==pytest.approx(1755.038079268091)


@pytest.mark.parametrize('name', CASES)
def test_contract(name):
    c = CASES[name]
    rows = simulate(c)
    assert len(rows)==round(c['duration_s']/c['dt_s'])+1
    assert rows[-1]['boundary_active'] is rows[-1]['a_effective_mps2'] is None
    for r,s in zip(rows, rows[1:]):
        assert r['t_s']<s['t_s'] and 0<=r['x_m']<=s['x_m']
        assert r['v_mps']>=0
        assert r['net_N']==pytest.approx(r['a_raw_mps2']*1500)
        assert s['x_m']==pytest.approx(r['x_m']+r['v_mps']*c['dt_s'])
        if not r['boundary_active']:
            assert r['a_effective_mps2']==pytest.approx(r['a_raw_mps2'])
        if c['limits_enabled']:
            assert 0<=r['u_actual_N']<=min(4000,r['F_available_N'])
            assert r['power_W']<=100000+1e-8


def test_boundary_and_grid():
    rows=simulate(dict(CASES['E04'],initial_state=[0,0],constant_force_N=-50))
    assert rows[0]['boundary_active'] and rows[0]['a_raw_mps2']<0 and rows[0]['a_effective_mps2']==0
    assert rows[-1]['x_m']==rows[-1]['v_mps']==0
    with pytest.raises(ValueError, match='align'):
        simulate(dict(CASES['E04'],duration_s=4.1))


def test_named_update_and_outputs():
    pytest.importorskip('control')
    cfg=CASES['E07']
    system=named_system(cfg)
    rows=simulate(cfg)
    a,b=rows[100:102]
    state=[a['x_m'],a['v_mps']]
    inputs=[25,10,4000]
    assert system.dt==.1 and system.state_labels==['position_m','speed_mps']
    assert system.dynamics(10,state,inputs)==pytest.approx([b['x_m'],b['v_mps']])
    assert system.output(10,state,inputs)==pytest.approx([*state,a['u_actual_N'],a['a_raw_mps2']])
