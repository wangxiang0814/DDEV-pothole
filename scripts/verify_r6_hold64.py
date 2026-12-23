"""Local-only 64-case R6 check. Each episode runs in its own TruckSim process."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

from plan_shallow_hold_validation import design
from plan_shallow_press_batch import ROOT, case_args
from ddevsim.runtime.run_workspace import validate_identifier, sha256_file

SEED = 646363


def position(case, row):
    length, width, depth, y, station = row
    return (
        length,
        width,
        depth,
        (y if case == "wide" else (63 + y) * (1 if case == "left_track" else -1)),
        station,
    )


def scene_key(scene):
    return tuple(
        round(scene[k] * factor, 6)
        for k, factor in zip(
            ("length_m", "width_m", "depth_m", "center_y_m", "start_station_m"),
            (100, 100, 100, 100, 1),
        )
    )


def cases():
    rows = design(SEED, n=32)
    if Counter(c for c, r, g in rows.values()) != {
        "wide": 32,
        "left_track": 16,
        "right_track": 16,
    }:
        raise ValueError("wrong side balance")
    for wide, n in ((False, 8), (True, 6)):
        if {r[2] for c, r, g in rows.values() if (c == "wide") == wide} != set(
            range(1, n + 1)
        ):
            raise ValueError("missing depth")
    if len({position(c, r) for c, r, g in rows.values()}) != 64:
        raise ValueError("duplicate geometry")
    return rows


def prior_check(rows):
    prior = set()
    for p in (ROOT / "runs/shallow_press").glob("*/*/result.json"):
        r = json.loads(p.read_text(encoding="utf8"))
        if "scene" in r:
            prior.add(scene_key(r["scene"]))
    overlap = [key for key, (c, row, v) in rows.items() if position(c, row) in prior]
    if overlap:
        raise ValueError("prior geometry: " + str(overlap))
    return len(prior)


def run(folder, key, spec):
    case, row, speed = spec
    name = folder.name + "_" + key
    path = ROOT / "runs/shallow_press" / case / name
    if path.exists():
        raise FileExistsError(path)
    if shutil.disk_usage(ROOT).free < 1250000000:
        raise RuntimeError("insufficient free space")
    argv = [
        "scripts/run_strategy.py",
        "--strategy",
        "shallow_press",
        "--case",
        case,
        "--run-id",
        name,
        *case_args(case, row),
        "--hold-speed-kph",
        str(speed),
    ]
    start = time.monotonic()
    with (folder / (key + ".log")).open("x") as f:
        proc = subprocess.run(
            [sys.executable, *argv],
            cwd=ROOT,
            stdout=f,
            stderr=subprocess.STDOUT,
            env=dict(
                os.environ,
                OPENBLAS_NUM_THREADS="1",
                MKL_NUM_THREADS="1",
                OMP_NUM_THREADS="1",
            ),
        )
    if proc.returncode not in (0, 1):
        raise RuntimeError("solver launcher returned " + str(proc.returncode))
    result = json.loads((path / "result.json").read_text(encoding="utf8"))
    if (
        scene_key(result["scene"]) != position(case, row)
        or result["config"]["crossing_kph"] != speed
    ):
        raise ValueError("wrong physical scene or target")
    from compare_shallow_hold import measure

    rec = measure(path)
    if rec["target_kph"] != speed or rec["passive"] or rec["case"] != case:
        raise ValueError("incorrect mode")
    rec.update(
        key=key,
        worker_args=argv[1:],
        result_sha256=sha256_file(path / "result.json"),
        elapsed_s=round(time.monotonic() - start, 2),
        solver_s=result["native"]["final_time_s"],
        launch_exit=proc.returncode,
        ref_error=result["metrics"]["hold_reference_peak_error_kph"],
    )
    rec["passed"] = bool(
        rec["eligible"]
        and rec["status"] == "SIMULATION_PASS"
        and not rec["failed"]
        and proc.returncode == 0
    )
    return rec


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--name", required=True)
    p.add_argument("--execute", action="store_true")
    p.add_argument("--workers", type=int, choices=(1, 2, 3), default=2)
    p.add_argument(
        "--only", nargs="+", help="recheck selected keys, with a fresh run name"
    )
    args = p.parse_args()
    validate_identifier(args.name)
    rows = cases()
    keys = sorted(rows, key=lambda k: (-rows[k][1][2], int(k[1:]), k[0]))
    if args.only:
        if not set(args.only) <= set(keys) or len(set(args.only)) != len(args.only):
            p.error("invalid keys")
        keys = args.only
    if not args.execute:
        print(json.dumps(rows, indent=2))
        return 0
    prior = prior_check(rows) if not args.only else None
    folder = ROOT / "runs/_checks" / args.name
    folder.mkdir(parents=True, exist_ok=False)
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    plan = dict(rows=rows, seed=SEED, order=keys, previous_unique=prior, commit=commit)
    (folder / "plan.json").write_text(json.dumps(plan, indent=2), encoding="utf8")
    print("frozen", SEED, len(keys), "prior", prior, commit, flush=True)
    good = 0
    with (folder / "results.jsonl").open("x") as stream, ThreadPoolExecutor(
        args.workers
    ) as pool:
        jobs = {pool.submit(run, folder, k, rows[k]): k for k in keys}
        for i, job in enumerate(as_completed(jobs), 1):
            k = jobs[job]
            try:
                rec = job.result()
            except Exception as exc:
                rec = dict(key=k, error=repr(exc), passed=False)
            good += int(rec["passed"])
            print(json.dumps(rec, allow_nan=False), file=stream, flush=True)
            print(
                f"[{i}/{len(keys)}] {k} {rows[k]} pass={good} {rec.get('status', 'ERROR')}",
                rec.get("failed", rec.get("error")),
                flush=True,
            )
    return int(good != len(keys))


if __name__ == "__main__":
    sys.exit(main())
