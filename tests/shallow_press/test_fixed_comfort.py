import numpy as np

from ddevsim.strategies.shallow_press.config import ShallowPressConfig
from ddevsim.strategies.shallow_press.fast_load import FastLoadFeedback
from test_preview_control import SCENE


def test_fast_damper_compensation_counters_shock_and_respects_contact():
    config = ShallowPressConfig(policy='fixed_speed', cruise_kph=3., crossing_kph=3.,
        fast_load_gain=.5, event={'edge_damper_compensation': .4})
    loop = FastLoadFeedback(config)
    load = np.full(4, 3000.)
    jounce = np.full(4, .04)
    station = np.full(4, 101.25)
    lateral = np.array([.63, -.63, .63, -.63])
    force = np.array([4500., 4500., -4500., -4500.])
    loop.step(0., load, jounce, station, lateral, SCENE, .002, damper_force=np.zeros(4))
    for i in range(30):
        loop.step(4.+i*.002, load, jounce, station, lateral, SCENE, .002, damper_force=force)
    assert np.allclose(loop.damper_correction, [0., -1500., 0., 1500.])
    load[1] = 0.
    loop.step(4.06, load, jounce, station, lateral, SCENE, .002, damper_force=force)
    assert loop.damper_correction[1] == 0.


def test_exit_load_target_reduces_climb_force_but_keeps_low_load_support():
    config = ShallowPressConfig(policy='fixed_speed', cruise_kph=3., crossing_kph=3.,
        fast_load_gain=.5, event={'exit_load_reduction': .45})
    loop = FastLoadFeedback(config)
    full = np.full(4, 3000.)
    jounce = np.full(4, .04)
    lateral = np.array([.63, -.63, .63, -.63])
    end = SCENE['start_station_m'] + SCENE['length_m']
    station = np.array([end-.12, end-.12, end-.7, end-.7])
    scene = dict(SCENE, depth_m=.06)
    loop.step(0., full, jounce, station, lateral, scene, .002)
    correction = loop.step(4., full, jounce, station, lateral, scene, .002)
    assert np.all(correction[[0,2,3]] == 0.)
    assert correction[1] < -600.
    low = full.copy()
    low[1] = 100.
    for i in range(30):
        correction=loop.step(4.002+i*.002, low, jounce, station, lateral, scene, .002)
    assert correction[1] > 0.
