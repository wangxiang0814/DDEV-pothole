"""Mission-level wheel-lift check: lifted wheels clear the pit, no wheel drops in.

This is a separate, additive assessment for the expert's stated mission. It does
not change the legacy acceptance thresholds or the recorded task status.
"""
import argparse
import csv
import json
from pathlib import Path

WHEELS = ("L1", "R1", "L2", "R2")
WHEEL_NAMES = ("FL", "FR", "RL", "RR")
TYRE_RADIUS_M = 0.263


def assess(run: Path):
    result = json.loads((run / "result.json").read_text(encoding="utf-8"))
    scenario = result["scenario"]
    near = float(scenario["start_station_m"])
    far = near + float(scenario["length_m"])
    center_y = float(scenario["center_y_m"])
    half_width = float(scenario["width_m"]) / 2.
    side = scenario["side"]
    target = ("FL", "RL") if side == "left" else ("FR", "RR")
    wheels = {name: dict(over_pit_samples=0, min_clearance_over_pit_m=None,
                         dropped_into_pit=False) for name in WHEEL_NAMES}
    approach_seen = set()
    crossed = set()
    final_x = {}
    with (run / "native_5ms.csv").open(encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            for name, channel in zip(WHEEL_NAMES, WHEELS):
                x = float(row[f"exp_Xctc_{channel}i"])
                y = float(row[f"exp_Yctc_{channel}i"])
                final_x[name] = x
                metrics = wheels[name]
                if x < near:
                    approach_seen.add(name)
                elif x > far and name in approach_seen and metrics["over_pit_samples"]:
                    crossed.add(name)
                if near <= x <= far and abs(y - center_y) <= half_width:
                    clearance = float(row[f"exp_Z_{channel}"]) - TYRE_RADIUS_M
                    previous = metrics["min_clearance_over_pit_m"]
                    metrics["over_pit_samples"] += 1
                    metrics["min_clearance_over_pit_m"] = clearance if previous is None else min(previous, clearance)
                    metrics["dropped_into_pit"] |= clearance <= 0.

    lifted = {}
    for name in target:
        clearance = wheels[name]["min_clearance_over_pit_m"]
        reached_far_side = name in crossed and final_x[name] > far
        lifted[name] = {
            "min_clearance_over_pit_m": clearance,
            "reached_far_side": reached_far_side,
            "cleared": reached_far_side and clearance is not None and clearance > 0.,
        }
    no_wheel_in_pit = not any(w["dropped_into_pit"] for w in wheels.values())
    both_lifted = all(entry["cleared"] for entry in lifted.values())
    criteria = result.get("criteria", {})
    cycle_completed = all(criteria.get(key) is True for key in (
        "native_completed", "rr_fsm_complete", "four_wheel_recovered",
    )) and result.get("front", {}).get("criteria", {}).get("fsm_complete") is True
    return {
        "run": str(run),
        "side": side,
        "pit": {"near_x_m": near, "far_x_m": far, "center_y_m": center_y,
                "width_m": 2 * half_width},
        "wheel_order": {"FL": "L1", "FR": "R1", "RL": "L2", "RR": "R2"},
        "wheels": wheels,
        "lifted_over_pit": lifted,
        "no_wheel_entered_pit": no_wheel_in_pit,
        "both_target_wheels_lifted_clear": both_lifted,
        "cycle_completed": cycle_completed,
        "mission_pass": no_wheel_in_pit and both_lifted and cycle_completed,
        "legacy_task_status": result.get("status"),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args(argv)
    report = assess(args.run)
    text = json.dumps(report, indent=2, ensure_ascii=False)
    if args.json_out:
        args.json_out.write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
