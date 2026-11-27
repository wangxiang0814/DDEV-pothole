import json
from pathlib import Path
import runpy

import numpy as np
import pytest

from ddevsim.runtime.contracts import Observation, StrategyContext
from ddevsim.strategies.shallow_press.config import ShallowPressConfig
from test_actuation import feedback
from test_event_assessment import complete_trial
from test_preview_control import SCENE, observation


@pytest.mark.parametrize('speed', [3., 25.])
def test_fixed_reference_across_both_axles_and_final_stop(speed):
    from ddevsim.strategies.shallow_press.fixed_speed import FixedSpeedStrategy

    s = FixedSpeedStrategy()
    settings = dict(policy='fixed_speed', cruise_kph=speed, crossing_kph=speed,
                    event=dict(reference_acceleration_m_s2=.65, reference_jerk_m_s3=1.5))
    s.reset(StrategyContext('shallow_press', 'tuned_ii_20261005', 'right_track', .02,
                            dict(scenario=SCENE, controller=settings), {}))
    for t in np.arange(0., 22., .02):
        s.step(observation(float(t), 95.))
    assert s.speed_reference == pytest.approx(speed / 3.6, abs=1e-5)
    for i, station in enumerate((100.8, 101.2, 101.5, 101.85, 102.4, 103.1, 103.5, 104.2)):
        t = 22. + i * .02
        values = dict(observation(t, station).values_si)
        values['Vx'] = speed / 3.6
        s.step(Observation(t, t, True, values))
        assert s.records[-1]['event']['speed_target_m_s'] == pytest.approx(speed / 3.6)
    s.step(observation(22.16, 105.2))
    s.step(observation(22.18, 104.9))
    assert s.stop_latched and s.speed_target == 0.


def test_fixed_speed_rejects_out_of_range_or_mismatched_targets():
    for target, crossing in ((2.99, 2.99), (25.01, 25.01), (10., 8.)):
        with pytest.raises(ValueError, match='fixed speed'):
            ShallowPressConfig(policy='fixed_speed', cruise_kph=target, crossing_kph=crossing)


def test_climb_preview_delivers_torque_at_target_without_further_accelerating_overspeed():
    from ddevsim.strategies.shallow_press.fixed_speed import FixedSpeedStrategy

    strategy = FixedSpeedStrategy()
    settings = dict(policy='fixed_speed', cruise_kph=3., crossing_kph=3.,
                    event=dict(climb_feedforward_floor=.8))
    strategy.reset(StrategyContext('shallow_press', 'tuned_ii_20261005', 'wide', .02,
        dict(scenario=dict(SCENE, depth_m=.06), controller=settings), {}))
    strategy.speed_reference = 3./3.6
    assert strategy._climb_assist_weight(strategy.speed_reference) == pytest.approx(.8)
    assert strategy._climb_assist_weight(1.25*strategy.speed_reference) == 0.
    strategy.stop_latched = True
    assert strategy._climb_assist_weight(strategy.speed_reference) == 0.


def test_fixed_speed_compensates_measured_delay_without_increasing_spatial_preview():
    from ddevsim.strategies.shallow_press.fixed_speed import FixedSpeedStrategy

    s = FixedSpeedStrategy()
    settings = dict(policy='fixed_speed', cruise_kph=25., crossing_kph=25.)
    s.reset(StrategyContext('shallow_press', 'tuned_ii_20261005', 'right_track', .02,
                            dict(scenario=SCENE, controller=settings), {}))
    for t in np.arange(0., 3., .02):
        s.step(observation(float(t), 95.))
    values = dict(observation(3., 95.).values_si)
    values['Vx'] = 25. / 3.6
    s.step(Observation(3., 2.96, True, values))
    points = s._suspension_points(np.array([[95., 0.]]), np.array([values['Vx'], 0.]))
    assert points[0, 0] == pytest.approx(95. + .24 + .04 * values['Vx'])
    # Phase passage still depends on the observed wheel positions.
    assert not any(s.wheel_state['entered'])


def test_fast_speed_correction_uses_measured_body_speed_and_releases_unloaded_wheel():
    from ddevsim.strategies.shallow_press.actuation import CrawlActuation

    c = ShallowPressConfig(policy='fixed_speed', mode='traction', cruise_kph=3., crossing_kph=3.)
    a = CrawlActuation(c)
    state = feedback()
    state.update(Fz_R1=0., CmpT_R1i=0.)
    context = {'body_speed_at_outer_tick_m_s': .4}
    for t in np.arange(0., .25, .0005):
        u = a.step(float(t), float(t), state, np.zeros(9), None,
                   {'friction': .7}, .0005, event_context=context)
    assert u[1] == 0. and min(u[[0, 2, 3]]) > 45.
    assert np.all(u[4:8] == 0.)


def test_fast_longitudinal_feedback_opposes_unplanned_acceleration_only():
    from ddevsim.strategies.shallow_press.actuation import CrawlActuation

    c = ShallowPressConfig(policy='fixed_speed', mode='traction', cruise_kph=3., crossing_kph=3.,
                           event={'speed_accel_gain':80.})

    def run(reference_acceleration):
        a = CrawlActuation(c)
        state = feedback()
        scene = dict(SCENE, depth_m=.06)
        context = {'reference_acceleration_m_s2':reference_acceleration}
        for t in np.arange(0., .30, .0005):
            state['Vx'] = .8 - max(0.,t-.14)
            for wheel in ('L1','R1','L2','R2'):
                state['AVy_'+wheel] = state['Vx']/.263
            u = a.step(float(t),float(t),state,np.zeros(9),None,scene,.0005,event_context=context)
        return u

    assert min(run(0.)[:4]) > 65.
    assert np.allclose(run(-1.)[:4], 0., atol=2.)


def test_fast_wheel_feedback_accounts_for_climbing_contact_transport():
    from ddevsim.strategies.shallow_press.actuation import CrawlActuation

    config = ShallowPressConfig(policy='fixed_speed',mode='traction',cruise_kph=3.,crossing_kph=3.,
                               event={'exit_contact_transport_blend':1.})
    actuator = CrawlActuation(config)
    end = SCENE['start_station_m'] + SCENE['length_m']
    for t in np.arange(0., .15, .0005):
        state=feedback()
        for wheel in ('L1','R1','L2','R2'):
            x=end-.10+.3*t if wheel.endswith('1') else end-1.5+.3*t
            y=state['Y_'+wheel]
            z=.30+.4*t
            state.update({'X_'+wheel:x,'Z_'+wheel:z,
                          'Xctc_'+wheel+'i':x+.10,'Yctc_'+wheel+'i':y,'Zgnd_'+wheel+'i':z-.25})
        u=actuator.step(float(t),float(t),state,np.zeros(9),None,SCENE,.0005)
    assert np.allclose(u[[0,2,3]], 0., atol=1e-8)
    assert u[1] > 10.


def test_fixed_speed_assessment_rejects_substantial_slowdown_with_correct_mean():
    from ddevsim.strategies.shallow_press.event_assessment import assess_fixed_speed

    values, summary, rows = complete_trial()
    summary['task_version'] = 'fixed_speed_v1'
    t = values['time_s']
    moving = (t >= 18) & (t < 60)
    values['exp_Vx'][moving] = 3.
    for w in ('L1', 'R1', 'L2', 'R2'):
        values['exp_AVy_'+w] = values['exp_Vx'] / 3.6 / .263 * 30 / np.pi
    for row in rows:
        row['speed_reference_m_s'] = 3./3.6 if 18 <= row['time_s'] < 60 else 0.
    config = ShallowPressConfig(policy='fixed_speed', cruise_kph=3., crossing_kph=3.)
    assess = lambda: assess_fixed_speed(values, SCENE, summary, config, rows, case_id='right_track')
    assert assess()['criteria']['fixed_speed_tracking']
    assert assess()['criteria']['fixed_speed_reference']
    # A constant mean alone would miss these deviations.
    values['exp_Vx'][moving] += .9 * np.sin(t[moving] * 9)
    assert not assess()['criteria']['fixed_speed_tracking']
    for row in rows:
        if 32. <= row['time_s'] < 33.:
            row['speed_reference_m_s'] = 2./3.6
    assert not assess()['criteria']['fixed_speed_reference']


def test_worker_dry_run_25_matches_both_speed_fields_and_extends_road(capsys, tmp_path):
    root = Path(__file__).resolve().parents[2]
    main = runpy.run_path(str(root/'scripts/run_shallow_preview.py'))['main']
    config_path = tmp_path / 'fixed_speed.json'
    config_path.write_text(json.dumps({'policy': 'fixed_speed'}), encoding='utf-8')
    status = main(['--case', 'wide', '--depth-m', '.04', '--speed-kph', '25',
                   '--config', str(config_path),
                   '--run-id', 'fixed_speed_dry_run', '--dry-run'])
    effective = json.loads(capsys.readouterr().out)
    assert status == 0
    assert effective['config']['cruise_kph'] == effective['config']['crossing_kph'] == 25.
    assert effective['scene']['approach_distance_m'] > 40.
    assert effective['scene']['road_run_out_m'] > 40.
