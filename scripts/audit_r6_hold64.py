"""Verify the latest attempt of every R6 case, keeping failures in the audit trail."""

import argparse
import json
from pathlib import Path

from compare_shallow_hold import measure
from plan_shallow_press_batch import inspect_case
from verify_r6_hold64 import (
    ROOT,
    SEED,
    cases,
    case_args,
    position,
    scene_key,
    sha256_file,
    validate_identifier,
)


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def collect(names, design):
    """Merge chronologically. A failed rerun must supersede an older pass."""
    latest, history, sources = {}, [], {}
    for name in names:
        validate_identifier(name)
        folder = ROOT / "runs/_checks" / name
        plan = read(folder / "plan.json")
        if plan["seed"] != SEED or plan["rows"] != design or name in sources:
            raise ValueError(f"{name}: duplicate source or incompatible design")
        sources[name] = dict(
            commit=plan["commit"],
            previous_unique=plan["previous_unique"],
            plan_sha256=sha256_file(folder / "plan.json"),
        )
        seen = set()
        for line in (folder / "results.jsonl").read_text(encoding="utf8").splitlines():
            row = json.loads(line)
            k = row["key"]
            if k in seen or k not in plan["order"] or k not in design:
                raise ValueError(f"{name}: duplicate or unexpected {k}")
            seen.add(k)
            if k in latest:
                history.append(latest[k])
            row.pop("worker_args", None)
            latest[k] = dict(row, source=name)
    if set(latest) != set(design):
        raise ValueError(f"missing cases: {sorted(set(design) - set(latest))}")
    return latest, history, sources


def audit(row, spec):
    name = row["source"] + "_" + row["key"]
    case, geometry, target = spec
    folder = ROOT / "runs/shallow_press" / case / name
    if row.get("id") != name or row.get("launch_exit") != 0 or not row["passed"]:
        raise ValueError(f"{name}: latest attempt failed")
    result = read(folder / "result.json")
    expected = inspect_case(
        case, name, [*case_args(case, geometry), "--hold-speed-kph", str(target)]
    )
    for field in ("config", "scene", "speed_selection", "lip_preview"):
        if result[field] != expected[field]:
            raise ValueError(f"{name}: rerun required, changed {field}")
    measured = measure(folder)
    if (
        measured["passive"]
        or not measured["eligible"]
        or measured["failed"]
        or measured["status"] != "SIMULATION_PASS"
        or len(result["criteria"]) != 31
        or scene_key(result["scene"]) != position(case, geometry)
        or measured["target_kph"] != target
        or measured["case"] != case
        or sha256_file(folder / "result.json") != row["result_sha256"]
        or any(row[k] != v for k, v in measured.items())
    ):
        raise ValueError(f"{name}: native run or summary mismatch")

    m = result["metrics"]
    ratios = [m["hold_entry_error_kph"] / m["hold_p95_limit_kph"]]
    for field, key in (("mae", "mae"), ("p95_error", "p95"), ("peak_error", "peak")):
        ratios.append(m[f"hold_{field}_kph"] / m[f"hold_{key}_limit_kph"])
    return dict(
        row,
        tracking_fraction=max(ratios),
        relative_peak=m["hold_peak_error_kph"] / target,
        **{
            k: m[k]
            for k in (
                "hold_entry_error_kph",
                "hold_mae_limit_kph",
                "hold_p95_limit_kph",
                "hold_peak_limit_kph",
                "longest_contact_loss_s",
                "wheel_load_peak_ratio_to_static",
                "torque_peak_nm",
                "flat_yaw_peak_deg",
                "stop_hold_peak_speed_m_s",
            )
        },
    )


def report(names):
    design = json.loads(json.dumps(cases()))
    latest, history, sources = collect(names, design)
    runs = [audit(latest[k], spec) for k, spec in design.items()]
    if len({r["vehicle"] for r in runs}) != 1 or len({r["sha256"] for r in runs}) != 64:
        raise ValueError("inconsistent plant or duplicate data")
    return dict(
        seed=SEED,
        sources=sources,
        scene_fields=[
            "length_m",
            "width_m",
            "depth_m",
            "center_y_m",
            "start_station_m",
            "friction",
        ],
        sha256_file="training.npz",
        runs=runs,
        superseded=history,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("names", nargs="+", help="Check folders, oldest first")
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    data = report(args.names)
    with args.output.open("x", encoding="utf8", newline="\n") as f:
        json.dump(data, f, indent=2, allow_nan=False)
        f.write("\n")
