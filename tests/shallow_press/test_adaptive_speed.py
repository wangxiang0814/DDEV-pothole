import json
from pathlib import Path
import runpy

import pytest


def scene(depth, length=.8, width=1.8, edge=.05):
    return dict(depth_m=depth, length_m=length, width_m=width, edge_transition_m=edge)


def test_geometry_selects_faster_shallow_and_slower_deep_targets():
    from ddevsim.strategies.shallow_press.adaptive_speed import select_speed

    assert select_speed('right_track', scene(.02, width=.9))['target_kph'] == 25.
    assert select_speed('right_track', scene(.03, width=.9))['target_kph'] == 3.
    shallow = select_speed('wide', scene(.02))['target_kph']
    deep = select_speed('wide', scene(.06))['target_kph']
    assert 3. < shallow < 25.
    assert deep == .78
    assert select_speed('right_track', scene(.06,width=.9))['target_kph'] == .975
    assert select_speed('wide', scene(.02, length=.4))['target_kph'] < shallow
    assert select_speed('wide', scene(.02, edge=.025))['target_kph'] < shallow
    assert select_speed('wide', scene(.02, width=2.4))['target_kph'] < shallow
    assert not select_speed('wide', scene(.08))['inside_depth_study']


def test_suspension_schedule_can_be_disabled_at_same_target():
    from ddevsim.strategies.shallow_press.adaptive_speed import configure_adaptive

    initial = dict(policy='adaptive_speed', event={'suspension_preview_s': .14, 'exit_load_reduction': .25})
    adapted, plan = configure_adaptive('wide', scene(.06), initial, {})
    baseline, control = configure_adaptive('wide', scene(.06), initial, {'suspension_mix': 0.})
    assert adapted['crossing_kph'] == baseline['crossing_kph'] == plan['target_kph'] == control['target_kph']
    assert adapted['event']['exit_load_reduction'] > .25
    assert baseline['event']['exit_load_reduction'] == .25
    assert adapted['event']['suspension_preview_s'] > baseline['event']['suspension_preview_s']
    assert adapted['event']['road_follow_fraction'] < .10
    assert baseline['event']['road_follow_fraction'] == .25


def test_native_entrypoint_selects_reference_without_a_manual_speed(capsys):
    root = Path(__file__).resolve().parents[2]
    main = runpy.run_path(str(root/'scripts/run_shallow_preview.py'))['main']
    args = ['--case', 'wide', '--depth-m', '.06', '--adaptive-speed', '--run-id', 'adaptive_dry', '--dry-run']
    assert main(args) == 0
    prepared = json.loads(capsys.readouterr().out)
    config = prepared['config']
    assert config['policy'] == 'adaptive_speed'
    assert prepared['body_feedback_delay_s'] == .04
    assert prepared['speed_selection']['nominal_target_kph'] == 4.
    assert prepared['speed_selection']['approach_speed_cap_kph'] == 3.25
    assert config['cruise_kph'] == config['crossing_kph'] == prepared['speed_selection']['target_kph'] == 3.25
    assert prepared['tire_model'] == 'mf52_research'
    assert prepared['vehicle_profile'] == 'tuned_ii_centered_payload_20261113'
    assert prepared['scene']['approach_distance_m'] == 10.
    with pytest.raises(SystemExit):
        main(args + ['--speed-kph', '3'])


def test_adaptive_training_gate_checks_physics_and_mode():
    from ddevsim.strategies.shallow_press.adaptive_speed import training_candidate

    r = dict(status='SIMULATION_PASS', simulation_pass=True, criteria={'fixed_speed_tracking': True},
             native={'reached_configured_stop': True}, config={'mode': 'full'},
             plant={'comparison': {'adopted': True, 'baseline_id': 'expert2_mf52_research_20261024'}},
             capability={'diagnostic': False}, metrics={'jounce_min_m': -.10, 'jounce_max_m': .09},
             speed_selection={'inside_depth_study': True},
             chassis_diagnostic={'sweep': [{'static_min_clearance_m': .10, 'min_gap_m': .04}]})
    assert training_candidate(r)['eligible']
    assert not training_candidate(dict(r, criteria={}))['eligible']
    assert not training_candidate(dict(r, config={'mode': 'traction'}))['eligible']
    assert not training_candidate(dict(r, status='FAIL'))['eligible']


def test_shared_launcher_keeps_geometry_selected_starting_distance(capsys):
    root = Path(__file__).resolve().parents[2]
    main = runpy.run_path(str(root/'scripts/run_strategy.py'))['main']
    assert main(['--strategy','shallow_press','--case','wide','--depth-m','.06',
                 '--adaptive-speed','--run-id','adaptive_batch_dry','--dry-run']) == 0
    prepared = json.loads(capsys.readouterr().out)
    assert prepared['scene']['approach_distance_m'] == 10.
    assert main(['--strategy','shallow_press','--case','wide','--depth-m','.06',
                 '--adaptive-speed','--run-id','legacy_adaptive_dry','--config',
                 str(root/'configs/shallow_press/adaptive_speed_expert_20261126.json'),'--dry-run']) == 0
    legacy = json.loads(capsys.readouterr().out)
    assert legacy['scene']['approach_distance_m'] == 4.
