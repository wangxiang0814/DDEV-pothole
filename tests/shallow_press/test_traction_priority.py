import numpy as np

from ddevsim.strategies.shallow_press.traction import slip_limited_torque


def test_climb_torque_moves_to_gripping_axle_without_reversing_a_wheel():
    request = np.array([90., 90., 90., 90.])
    limit = np.full(4, 220.)
    result = slip_limited_torque(request, limit, np.array([.5, .6, 0., 0.]), .2)
    assert np.all(result[:2] == 0.)
    np.testing.assert_allclose(result[2:], [180., 180.])


def test_slip_guard_limits_braking_without_adding_forward_torque():
    result = slip_limited_torque(np.full(4, -80.), np.full(4, 200.),
                                 np.array([-.5, 0., -.5, 0.]), .2)
    np.testing.assert_allclose(result, [0., -17.5, 0., -17.5])

def test_runout_waits_for_rear_contact_then_latches_regen_release():
    from ddevsim.runtime.contracts import StrategyContext
    from ddevsim.strategies.shallow_press.adaptive_speed import AdaptiveSpeedStrategy
    from test_preview_control import SCENE

    strategy = AdaptiveSpeedStrategy()
    settings = dict(policy='adaptive_speed', traction_priority=True, cruise_kph=4., crossing_kph=4.)
    strategy.reset(StrategyContext('shallow_press', 'tuned_ii_20261005', 'right_track', .02,
                                  dict(scenario=SCENE, controller=settings), {}))
    end = SCENE['start_station_m'] + SCENE['length_m']
    stations = np.array([end + 4.3, end + 4.3, end + 2.3, end + 2.3])
    strategy.phase = 'CROSSING'
    strategy.wheel_state = dict(expected=[False, True, False, True],
                                crossed=[False, True, False, True],
                                contact=[True, True, True, False])
    strategy._target_speed(1., {'Vx': .8}, stations, 5., .02, False)
    assert strategy.phase == 'RECOVERY'
    assert strategy._speed_torque(.8, .02) == 0.
    assert strategy.flat_contact_since is None
    strategy.wheel_state['contact'][-1] = True
    strategy._target_speed(1., {'Vx': .8}, stations, 5.02, .02, False)
    strategy.last_t = 5.02
    assert not strategy._rear_clear(stations, True, end)
    strategy.last_t = 5.18
    strategy._target_speed(1., {'Vx': .8}, stations, 5.18, .02, False)
    assert strategy.phase == 'RUNOUT'
    strategy.wheel_state['contact'][-1] = False
    strategy.phase = 'CROSSING'
    strategy._target_speed(1., {'Vx': .8}, stations, 5.19, .02, False)
    assert strategy.phase == 'RUNOUT'
    assert not strategy._rear_clear(stations, True, end)
    stations += .6
    assert strategy._rear_clear(stations, True, end)
    strategy._target_speed(1., {'Vx': .8}, stations, 5.20, .02, True)
    assert strategy.phase == 'STOPPING'
    assert strategy._speed_torque(.8, .02) < 0
    strategy._target_speed(0., {'Vx': .05}, stations, 5.22, .02, True)
    assert strategy.brake_released
    assert strategy._speed_torque(.1, .02) == 0.


def test_flat_torque_stays_mirrored_when_one_wheel_slips():
    from ddevsim.strategies.shallow_press.traction import flat_road_torque

    output = flat_road_torque(180., np.full(4, 200.), np.array([.4, 0., 0., 0.]), .25)
    np.testing.assert_allclose(output, [0., 0., 90., 90.])


def test_brake_channels_append_after_legacy_action_ports(tmp_path):
    from ddevsim.strategies.shallow_press.native import install_flat_exit_brakes

    model = tmp_path / "run_all.par"
    sim = tmp_path / "simfile.sim"
    model.write_text("IMPORT IMP_STEER_SW Replace 0.0! 0\nEND\n")
    sim.write_text("PORTS_IMP 9\n")
    legacy = ["lane"+str(i) for i in range(9)]
    added = install_flat_exit_brakes(tmp_path, legacy)
    assert added[:9] == legacy
    assert added[9:] == ["IMP_PBK_L1", "IMP_PBK_R1", "IMP_PBK_L2", "IMP_PBK_R2"]
    assert sim.read_text() == "PORTS_IMP 13\n"
    assert "IMPORT IMP_PBK_R2 Replace 0.0! 1" in model.read_text()


def test_stationary_motor_damping_opposes_wheel_rotation():
    from ddevsim.strategies.shallow_press.actuation import CrawlActuation
    from ddevsim.strategies.shallow_press.config import ShallowPressConfig
    from test_actuation import feedback

    actuator = CrawlActuation(ShallowPressConfig(policy='adaptive_speed', traction_priority=True,
                                                cruise_kph=4., crossing_kph=4.))
    state = feedback()
    state.update(Vx=0., AVy_L1=1., AVy_R1=-1., AVy_L2=0., AVy_R2=0.)
    target = np.zeros(9)
    context = dict(settled=True, longitudinal_phase='COMPLETE',
                   flat_exit_latched=True, brake_released=True)
    for t in np.arange(0., .18, .0005):
        command = actuator.step(float(t), float(t), state, target, None, {'friction': .7},
                                .0005, event_context=context)
    assert command[0] < 0. < command[1]
    np.testing.assert_array_equal(command[2:4], [0., 0.])
