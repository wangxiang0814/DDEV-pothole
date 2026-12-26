"""Local handoff verification. Never dispatch uploads or generate production data."""

import argparse, json, sys, subprocess
from concurrent.futures import ThreadPoolExecutor, as_completed
from plan_shallow_press_batch import ROOT, case_args
from verify_r5_random import execute as lift_run
from verify_r6_hold64 import validate_identifier, scene_key, position
from ddevsim.scenarios.sampling import expert_for, SPEED_BANDS
from audit_shared_tandem import verify_episode, read
from compare_shallow_hold import measure


def design():
    rows = {}
    geometries = [
        (50, 50, 5, 10),
        (100, 100, -20, 15),
        (50, 100, 20, 10),
        (80, 90, 0, 12),
    ]
    for depth in (9, 10, 8, 7, 6):
        for i, (length, width, offset, start) in enumerate(geometries):
            if depth < 8 and i == 3:
                continue
            for side in ("left", "right"):
                case = side + "_track"
                g = [length, width, depth, offset, start]
                lift = expert_for(case, g) == "wheel_lift"
                k = ("D" if lift else "S") + str(depth) + chr(65 + i) + side[0].upper()
                speed = None if lift else SPEED_BANDS[depth][i % 2]
                rows[k] = (case, g, speed)
    return rows


def check(folder, key, spec):
    case, g, v = spec
    if v is None:
        record = lift_run(folder, (key, case.split("_")[0], g))
        path = ROOT / record["run"]
        summary = verify_episode(path)
        return dict(
            record,
            **{
                k: summary[k]
                for k in (
                    "hub_clearance_m",
                    "min_support_n",
                    "lateral_m",
                    "trajectory_sha256",
                )
            },
            passed=record["exit_code"] == 0
            and not record["failed"]
            and record["engineering"],
        )
    name = folder.name + "_" + key
    path = ROOT / "runs/shallow_press" / case / name
    if path.exists():
        raise FileExistsError(path)
    args = case_args(case, g) + ["--hold-speed-kph", str(v), "--sampling-r7"]
    with (folder / (key + ".log")).open("x") as stream:
        code = subprocess.call(
            [
                sys.executable,
                "scripts/run_strategy.py",
                "--strategy",
                "shallow_press",
                "--case",
                case,
                "--run-id",
                name,
                *args,
            ],
            cwd=ROOT,
            stdout=stream,
            stderr=subprocess.STDOUT,
        )
    r = read(path / "result.json")
    if scene_key(r["scene"]) != position(case, g):
        raise ValueError("scene mismatch")
    m = measure(path)
    return dict(
        m,
        passed=code == 0
        and m["eligible"]
        and not m["failed"]
        and m["status"] == "SIMULATION_PASS"
        and m["target_kph"] == v
        and not m["passive"],
        quality=r["expert_training"]["checks"],
    )


def run_checks(name, rows, fn=check, workers=2):
    validate_identifier(name)
    folder = ROOT / "runs/_checks" / name
    folder.mkdir(exist_ok=False, parents=True)
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    (folder / "plan.json").write_text(
        json.dumps(dict(commit=commit, rows=rows), indent=2), encoding="utf8"
    )
    good = 0
    with (folder / "results.jsonl").open("x") as f, ThreadPoolExecutor(workers) as pool:
        jobs = {pool.submit(fn, folder, k, v): k for k, v in rows.items()}
        for n, job in enumerate(as_completed(jobs), 1):
            k = jobs[job]
            try:
                rec = job.result()
            except Exception as exc:
                rec = dict(error=repr(exc), passed=False)
            good += int(rec["passed"])
            print(json.dumps(dict(rec, key=k), allow_nan=False), file=f, flush=True)
            print(
                n, len(rows), k, good, rec.get("failed", rec.get("error")), flush=True
            )
    return int(good != len(rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True)
    parser.add_argument("--only", nargs="+")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    rows = design()
    if args.only:
        rows = {k: rows[k] for k in args.only}
    if args.execute:
        sys.exit(run_checks(args.name, rows))
    print(json.dumps(rows, indent=2))
