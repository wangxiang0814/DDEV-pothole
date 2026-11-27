import importlib.util
from pathlib import Path
import sys

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
spec = importlib.util.spec_from_file_location("lift_batch_cli", SCRIPTS / "collect_wheel_lift_batch.py")
batch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(batch)


def test_reports_physical_success_independently_of_quality(capsys):
    scenario = dict(side="left", length_m=.8, width_m=.9, depth_m=.2,
                    approach_distance_m=12, start_station_m=12, center_y_m=.63, friction=.7)
    mission = dict(mission_pass=True, cycle_completed=True, no_wheel_entered_pit=True,
                   lifted_over_pit={"FL": {"min_clearance_over_pit_m": .025, "reached_far_side": True},
                                    "RL": {"min_clearance_over_pit_m": .054, "reached_far_side": True}})
    entry = batch.report_episode("[1/2] example", scenario, {"offset_cm": 0}, mission,
                                 False, 4306, 86.123, 32.25)
    report = capsys.readouterr().out
    for token in ("L/W/D=0.80/0.90/0.20m", "approach=12.00m", "center_y=+0.63m",
                  "sim=86.12s", "wall=32.25s", "mission=SUCCESS", "quality=FAIL",
                  "wheel_drop=no", "FL=25.0mm", "RL=54.0mm"):
        assert token in report
    assert entry["simulation_duration_s"] == 86.123
    assert entry["mission_pass"] and not entry["full_quality_pass"]


def test_abort_return_to_near_edge_does_not_count_as_crossing(tmp_path):
    import csv
    import json
    from assess_lift_mission import assess, WHEELS

    scenario = dict(side="left", start_station_m=10, length_m=1, width_m=.6, center_y_m=.63)
    result = dict(scenario=scenario, status="FAIL",
                  criteria=dict(native_completed=True, rr_fsm_complete=True, four_wheel_recovered=True),
                  front=dict(criteria=dict(fsm_complete=True)))
    (tmp_path / "result.json").write_text(json.dumps(result), encoding="utf-8")
    rows = []
    for fl, rl in [(9, 7), (10.5, 8), (11.5, 9), (12.5, 10.5), (11.5, 9)]:
        row = {}
        for wheel, x in zip(WHEELS, (fl, fl, rl, rl)):
            row[f"exp_Xctc_{wheel}i"] = x
            row[f"exp_Yctc_{wheel}i"] = .63 if wheel.startswith("L") else -.63
            row[f"exp_Z_{wheel}"] = .3
        rows.append(row)
    with (tmp_path / "native_5ms.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = assess(tmp_path)
    assert not report["mission_pass"]
    assert report["lifted_over_pit"]["FL"]["cleared"]
    assert not report["lifted_over_pit"]["RL"]["cleared"]
