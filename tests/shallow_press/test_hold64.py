"""The local R6 validation must keep independent geometry, side and setpoint."""

import json
from pathlib import Path
import sys
import pytest


@pytest.fixture
def runner(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[2] / "scripts"), *sys.path]
    )
    import verify_r6_hold64

    return verify_r6_hold64


def test_hold64_seed_and_sides(runner):
    plan = runner.cases()
    assert len(plan) == 64
    assert tuple(plan["T9"]) == ("left_track", (95, 55, 8, -3, 10), 0.77)
    assert tuple(plan["W5"]) == ("wide", (94, 171, 6, 0, 10), 1.13)
    assert len({tuple(r) for _, r, _ in plan.values()}) == 64
    assert len({v for _, _, v in plan.values()}) >= 50
    for case, row, speed in plan.values():
        length, width, depth, y, station = runner.position(case, row)
        assert 10 <= station <= 15 and 0.6 <= speed <= 8 and 50 <= length <= 100
        if case == "wide":
            assert width // 2 - abs(y) >= 83
        else:
            assert (y > 0) == (case == "left_track")
            assert width // 2 - abs(abs(y) - 63) >= 20


def test_prior_geometry_rejected_even_if_speed_changes(tmp_path, monkeypatch, runner):
    monkeypatch.setattr(runner, "ROOT", tmp_path)
    d = tmp_path / "runs/shallow_press/right_track/sample"
    d.mkdir(parents=True)
    (d / "result.json").write_text(
        json.dumps(
            dict(
                scene=dict(
                    length_m=0.9,
                    width_m=0.8,
                    depth_m=0.02,
                    center_y_m=-0.66,
                    start_station_m=11.0,
                ),
                config=dict(crossing_kph=5.0),
            )
        )
    )
    row = (90, 80, 2, 3, 11)
    assert runner.prior_check({"A": ("left_track", row, 4.0)}) == 1
    with pytest.raises(ValueError, match="prior geometry"):
        runner.prior_check({"A": ("right_track", row, 4.0)})


def test_hold64_axle_bias_scope(runner):
    from plan_shallow_press_batch import inspect_case

    affected = set()
    for key, (case, row, speed) in runner.cases().items():
        opts = [*runner.case_args(case, row), "--hold-speed-kph", str(speed)]
        setup = inspect_case(case, key, opts)
        assert setup["config"]["crossing_kph"] == speed
        selection = setup["speed_selection"]
        if selection.get("exit_axle_bias"):
            affected.add(key)
            assert setup["config"]["event"][
                "exit_torque_redistribution"
            ] == pytest.approx(0.87)
            assert selection["controller_revision"].endswith("_axle3")
            assert setup["lip_preview"]["gain"] == pytest.approx(0.81)
            assert setup["lip_preview"]["peak_fraction"] == pytest.approx(0.62)
            assert setup["lip_preview"]["lead_s"] == pytest.approx(0.015)
        else:
            assert "_axle" not in selection["controller_revision"]
    assert affected == {"W3", "W6", "W11", "W23", "W31"}


def test_exit_bias_is_continuous_and_disabled_for_automatic_speed():
    from ddevsim.strategies.shallow_press.adaptive_speed import configure_adaptive

    def gain(depth, speed):
        scene = dict(length_m=0.86, width_m=2.08, depth_m=depth, edge_transition_m=0.05)
        config, _ = configure_adaptive(
            "wide", scene, {"traction_priority": True}, {}, hold_kph=speed
        )
        return config["event"]["exit_torque_redistribution"]

    for depth in [0.03, 0.04, 0.05]:
        assert gain(depth, None) == 0.45
        assert gain(depth - 1e-8, 2.0) == pytest.approx(
            gain(depth + 1e-8, 2.0), abs=1e-6
        )
    assert gain(0.035, 2.0) == pytest.approx(0.66)
    assert gain(0.045, 2.0) == pytest.approx(0.81)


def test_audit_does_not_hide_failed_retries(tmp_path, monkeypatch, runner):
    import audit_r6_hold64 as check

    monkeypatch.setattr(check, "ROOT", tmp_path)
    design = {"W23": ["wide", [86, 208, 4, -7, 13], 2.18]}
    for name, success in (("first", True), ("second", False)):
        p = tmp_path / "runs/_checks" / name
        p.mkdir(parents=True)
        plan = dict(
            rows=design,
            order=["W23"],
            seed=check.SEED,
            previous_unique=None,
            commit="ref",
        )
        (p / "plan.json").write_text(json.dumps(plan))
        rec = dict(key="W23", id=name + "_W23", passed=success)
        (p / "results.jsonl").write_text(json.dumps(rec) + "\n")
    latest, old, _ = check.collect(["first", "second"], design)
    assert old[0]["passed"] and not latest["W23"]["passed"]
    with pytest.raises(ValueError, match="latest attempt failed"):
        check.audit(latest["W23"], design["W23"])
    with pytest.raises(ValueError, match="missing cases"):
        check.collect([], design)
