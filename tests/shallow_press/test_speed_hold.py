"""R5 selectable speed hold must never inherit a lowered target or bypass physical gates."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import pytest

from ddevsim.strategies.shallow_press.speed_hold import assess_hold, SpeedHoldStrategy

ROOT = Path(__file__).resolve().parents[2]


def preview(monkeypatch, capsys, *args, depth=".04"):
    monkeypatch.setattr(sys, "path", [str(ROOT / "scripts"), *sys.path])
    from run_shallow_preview import main

    cli = [
        "--case",
        "wide",
        "--depth-m",
        depth,
        "--run-id",
        "unit_hold",
        "--approach-distance-m",
        "12",
        "--adaptive-speed",
        "--shallow-model",
        "tandem",
        "--tire-model",
        "mf52_research",
        "--aligned-training-capture",
        "--dry-run",
        *args,
    ]
    main(cli)
    return json.loads(capsys.readouterr().out)


@pytest.mark.parametrize("speed", [1.5, 3.0, 6.0])
def test_explicit_reference_survives_geometry_schedule(monkeypatch, capsys, speed):
    held = preview(monkeypatch, capsys, "--hold-speed-kph", str(speed))
    original = preview(monkeypatch, capsys)
    assert held["contact_recipe"] == original["contact_recipe"]
    assert original["config"]["edge_speed_kph"] < original["config"]["crossing_kph"]
    assert held["config"]["edge_speed_kph"] == held["config"]["cruise_kph"] == speed
    assert (
        held["speed_selection"]["requested_kph"]
        == held["config"]["crossing_kph"]
        == speed
    )
    assert held["engineering_profile"] == "e1" and held["road_callback"] == "tandem"


@pytest.mark.parametrize(
    "args",
    [
        ["--hold-speed-kph", "nan"],
        ["--hold-speed-kph", "20"],
        ["--hold-speed-kph", "0"],
        ["--hold-damping", ".25"],
        ["--hold-speed-kph", "3", "--hold-damping", "1"],
    ],
)
def test_bad_commands_rejected_before_solving(monkeypatch, capsys, args):
    with pytest.raises(SystemExit):
        preview(monkeypatch, capsys, *args)


def measured(speeds, reference=3.6, physical=True):
    stamps = np.arange(len(speeds)) * 0.02 + 4.0
    values = dict(time_s=stamps, exp_Vx=np.array(speeds))
    for w in ("L1", "R1", "L2", "R2"):
        values["exp_X_" + w] = np.full(len(stamps), 10.1 if w.endswith("1") else 8.1)
    cfg = SimpleNamespace(settle_s=3.0, crossing_kph=3.6)
    result = dict(
        criteria=dict(event_diagnostics_complete=True, contact_retention=physical),
        metrics={},
    )
    assess_hold(
        result,
        values,
        dict(start_station_m=10.0, length_m=0.8),
        cfg,
        [dict(time_s=t, speed_reference_m_s=reference / 3.6) for t in stamps],
    )
    return result


def test_hold_is_additive_and_rejects_constant_mean_with_speed_sag():
    assert measured([3.6] * 50)["simulation_pass"]
    assert not measured([3.6] * 50, physical=False)["simulation_pass"]
    assert not measured([3.6] * 50, reference=3.0)["criteria"]["hold_reference"]
    assert not measured([3.6, 2.5, 4.7, 3.6])["criteria"]["hold_tracking"]
    assert not measured([3.39] * 50)["simulation_pass"]


def test_low_speed_setpoint_and_feedback():
    s = SpeedHoldStrategy({})
    s.config = SimpleNamespace(crossing_kph=1.8, speed_kp=1000, speed_ki=60)
    s.phase = "RUNOUT"
    assert s._running_target(None) == 0.5
    s.phase = "CROSSING"
    s.speed_reference = 0.5
    s.stop_latched = False
    assert s._speed_torque(0.49, 0.02) > s._speed_torque(0.51, 0.02)
    for i in range(100):
        assert s._speed_torque(0.0, 0.02) <= 1000.0
    assert abs(s.hold_bias) <= 40.0


def test_descent_feedforward_only_for_slow_wide_steps(monkeypatch, capsys):
    slow = preview(monkeypatch, capsys, "--hold-speed-kph", "2")
    fast = preview(monkeypatch, capsys, "--hold-speed-kph", "4")
    stock = preview(monkeypatch, capsys)
    descent = lambda plan: plan["config"]["event"]["descent_brake_gain"]
    assert descent(slow) > descent(fast) == descent(stock)
    assert (
        slow["config"]["event"]["descent_lead_m"]
        < fast["config"]["event"]["descent_lead_m"]
    )


def test_lip_transfer_preserves_requested_speed_and_vehicle(monkeypatch, capsys):
    held = preview(monkeypatch, capsys, "--hold-speed-kph", "1.5", depth=".05")
    auto = preview(monkeypatch, capsys, depth=".05")
    assert held["config"]["edge_speed_kph"] == held["config"]["crossing_kph"] == 1.5
    assert held["lip_preview"]["gain"] < auto["lip_preview"]["gain"]
    assert (
        held["config"]["event"]["exit_torque_redistribution"]
        > auto["config"]["event"]["exit_torque_redistribution"]
    )
    assert held["contact_recipe"] == auto["contact_recipe"]
