import json
from pathlib import Path
import sys

import numpy as np
import pytest

from ddevsim.strategies.shallow_press.actuation import CrawlActuation
from ddevsim.strategies.shallow_press.config import ShallowPressConfig
from ddevsim.strategies.shallow_press.speed_hold import descent_moment


@pytest.fixture
def scripts(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[2] / "scripts"), *sys.path]
    )


def test_entry_feedforward_is_spatial_and_scales_with_coverage():
    cfg = ShallowPressConfig()
    scene = dict(
        depth_m=0.05,
        start_station_m=11.0,
        center_y_m=0.0,
        width_m=1.9,
        edge_transition_m=0.05,
    )
    x = {"Vx": 0.40}
    for w in ("L1", "L2", "R1", "R2"):
        x["Y_" + w] = 0.63 if w.startswith("L") else -0.63
        x["X_" + w] = 11.075 if w.endswith("1") else 9.15

    def torque():
        return descent_moment(scene, cfg, x, [3200.0] * 4, 0.4)

    both = torque()
    assert 0 < both <= 260.0
    scene.update(center_y_m=-0.63, width_m=0.8)
    assert torque() == pytest.approx(both / 2)
    x["Vx"] = 0.33
    assert torque() == 0.0
    x["Vx"] = 0.4
    x["X_R1"] += 0.4
    assert torque() == 0.0
    x["X_R1"] -= 0.4
    scene.update(depth_m=0.03)
    assert torque() == 0.0


def test_passive_cut_is_downstream_of_all_suspension_requests():
    def step(passive):
        actuator = CrawlActuation(ShallowPressConfig(fast_load_gain=0.5))
        actuator.passive_reference = passive
        # Replay a tick between motor updates with nonzero held fast corrections.
        actuator.next_motor = 1.0
        actuator.motor_target[:] = 10.0
        actuator.load_correction[:] = 500.0
        return actuator.step(
            0.0, 0.0, {}, [8.0] * 4 + [100.0] * 4 + [0.1], None, {}, 0.0005
        )

    a = step(False)
    p = step(True)
    assert np.all(a[4:8] > 0) and np.all(p[4:8] == 0)
    assert np.array_equal(a[:4], p[:4]) and p[0] > 0
    assert a[8] == p[8] > 0


def test_frozen_design(scripts):
    from plan_shallow_hold_validation import design

    a = design()
    assert a == design() and len(a) == 10
    assert len({tuple(row) for case, row, speed in a.values()}) == 10
    assert {case for case, row, speed in a.values()} == {
        "left_track",
        "right_track",
        "wide",
    }


def test_comparison_requires_matching_controls(scripts):
    from compare_shallow_hold import compare

    a = dict(
        id="a",
        passive=False,
        scene=[1, 2, 3],
        case="wide",
        target_kph=2,
        controller="r6",
        vehicle="e1",
        comparison_digest="same",
        crossing_mean_kph=2.0,
        az_rms_m_s2=0.7,
        az_10ms_peak_m_s2=2.0,
    )
    b = dict(a, id="p", passive=True, az_rms_m_s2=1.0)
    assert compare(a, b)["rms_reduction_pct"] == pytest.approx(30.0)
    for key in (
        "scene",
        "target_kph",
        "vehicle",
        "controller",
        "case",
        "comparison_digest",
    ):
        with pytest.raises(ValueError):
            compare(a, dict(b, **{key: "wrong"}))


def test_passive_only_for_local_hold_comparisons(scripts, capsys):
    from run_shallow_preview import main

    args = [
        "--run-id",
        "test_passive",
        "--case",
        "wide",
        "--depth-m",
        ".02",
        "--adaptive-speed",
        "--approach-distance-m",
        "12",
        "--aligned-training-capture",
        "--tire-model",
        "mf52_research",
        "--dry-run",
        "--passive-suspension",
    ]
    with pytest.raises(SystemExit):
        main(args)
    capsys.readouterr()
    main(args + ["--hold-speed-kph", "4"])
    data = json.loads(capsys.readouterr().out)
    assert (
        data["speed_selection"]["passive_reference"]
        and data["config"]["edge_speed_kph"] == 4.0
    )


def test_both_wheel_descent_blend_only_above_50mm():
    from ddevsim.strategies.shallow_press.speed_hold import wide_step_weight

    assert wide_step_weight(0.05, 1.85) == 0.0
    assert wide_step_weight(0.06, 0.85) == 0.0
    assert wide_step_weight(0.055, 1.85) == pytest.approx(0.5)
    assert wide_step_weight(0.06, 1.85) == pytest.approx(1.0)
