"""Small independent local validation. No uploader, no training or plan dispatch."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from plan_shallow_press_batch import ROOT, case_args, lhs, limits
from plan_wheel_lift_batch import LiftScene, sample_cases
from ddevsim.runtime.run_workspace import validate_identifier, sha256_file

SEED = 531769


def design(seed):
    rng = np.random.default_rng(seed + 1)
    rows = sample_cases(8, seed)
    cap = limits()
    single = lhs(4, rng, [], wide=False, maximum=cap["single_max_depth_cm"])
    wide = lhs(4, rng, [], wide=True, maximum=cap["wide_max_depth_cm"])
    result = []
    for i, row in enumerate(rows):
        result.append(("D%02d" % (i + 1), ("right", "left")[i % 2], row))
        if i % 2 == 0:
            result.append(
                (
                    "S%02d" % (i + 1),
                    ("left_track", "right_track")[(i // 2) % 2],
                    single[i // 2],
                )
            )
        else:
            result.append(("S%02d" % (i + 1), "wide", wide[i // 2]))
    return result


def physical_key(scene):
    return tuple(
        round(scene[k], 6)
        for k in ("length_m", "width_m", "depth_m", "start_station_m", "center_y_m")
    )


def scene_key(side, row):
    l, w, d, y, x = row
    return (
        l / 100,
        w / 100,
        d / 100,
        x,
        y / 100
        if side == "wide"
        else ((63 + y) / 100) * (1 if side.startswith("left") else -1),
    )


def execute(folder, item):
    key, side, row = item
    name = folder.name + "_" + key
    if key.startswith("D"):
        scene = folder / (key + ".json")
        scene.write_text(json.dumps(vars(LiftScene(side, *row[:4]))), encoding="utf8")
        extra = [
            "--lift-scene",
            str(scene),
            "--approach-distance-m",
            str(row[-1]),
            "--lift-training-capture",
        ]
        expert, case = "wheel_lift", "seed_repeat"
    else:
        expert, case = "shallow_press", side
        extra = case_args(side, row)
    path = ROOT / "runs" / expert / case / name
    if path.exists():
        raise FileExistsError(path)
    command = [
        sys.executable,
        "scripts/run_strategy.py",
        "--strategy",
        expert,
        "--case",
        case,
        "--run-id",
        name,
        *extra,
    ]
    with (folder / (key + ".log")).open("x") as out:
        code = subprocess.run(
            command, cwd=ROOT, stdout=out, stderr=subprocess.STDOUT
        ).returncode
    f = path / "result.json"
    if not f.exists():
        raise RuntimeError("worker error " + str(path))
    r = json.loads(f.read_text(encoding="utf8"))
    scene = r["scenario" if key.startswith("D") else "scene"]
    if physical_key(scene) != scene_key(side, row):
        raise ValueError("scene mismatch")
    return dict(
        id=key,
        run=path.relative_to(ROOT).as_posix(),
        exit_code=code,
        status=r["status"],
        vehicle=r["engineering"]["vehicle_key"],
        engineering=r["engineering"]["passed"],
        failed=[k for k, v in r["criteria"].items() if not v],
        sha256=sha256_file(f),
        eligible=r.get("expert_training", {}).get("eligible"),
    )


def tracking(folder, result):
    # Use the same spatial mask as shallow assessment. TruckSim exports Vx in km/h.
    scene, m = result["scene"], result["metrics"]
    path = folder / "native_1ms.csv"
    with path.open(encoding="utf8") as stream:
        header = stream.readline().strip().split(",")
    fields = ["time_s", "exp_Vx", "exp_X_L1", "exp_X_R1", "exp_X_L2", "exp_X_R2"]
    t, vx, fl, fr, rl, rr = np.loadtxt(
        path, delimiter=",", skiprows=1, usecols=[header.index(col) for col in fields]
    ).T
    near = scene["start_station_m"]
    mask = (
        (t >= result["config"]["settle_s"])
        & (np.maximum(fl, fr) > near - 0.5)
        & (np.minimum(rl, rr) < near + scene["length_m"] + 0.6)
    )
    diagnostics = json.loads(
        (folder / "control_diagnostics.json").read_text(encoding="utf8")
    )
    ts = np.array([v["time_s"] for v in diagnostics])
    ref = np.array([v["speed_reference_m_s"] for v in diagnostics]) * 3.6
    if (
        not mask.any()
        or np.any(np.diff(ts) <= 0)
        or ts[0] > t[mask][0]
        or ts[-1] < t[mask][-1]
        or not np.isclose(vx[mask].mean(), m["crossing_mean_kph"], atol=1e-5)
    ):
        raise ValueError("incomplete or inconsistent speed records")
    target = ref[np.searchsorted(ts, t[mask] + 1e-9, side="right") - 1]
    error = abs(vx[mask] - target)
    return dict(
        cruise_kph=result["config"]["crossing_kph"],
        ref_mean_kph=float(target.mean()),
        tracking_mae_kph=float(error.mean()),
        tracking_p95_kph=float(np.percentile(error, 95)),
        crossing_std_kph=m["crossing_speed_std_kph"],
        az_rms_m_s2=m["az_rms_m_s2"],
        longest_loss_s=max(m["longest_contact_loss_s"]),
        pause_s=max(v["longest_pause_s"] for v in result["exit_progress"]),
        roll_deg=m["roll_peak_deg"],
        pitch_deg=m["pitch_peak_deg"],
        peak_load_ratio=max(m["wheel_load_peak_ratio_to_static"]),
    )


def review(folder, key, side, row):
    from audit_shared_tandem import read, verify_episode

    result = read(folder / "result.json")
    metadata = read(folder / "training.json")
    info = verify_episode(folder)
    deep = key.startswith("D")
    scene = result["scenario" if deep else "scene"]
    if physical_key(scene) != scene_key(side, row) or not metadata["full_quality_pass"]:
        raise ValueError("scene or quality mismatch")
    if metadata["side"] != ("both" if side == "wide" else side.split("_")[0]):
        raise ValueError("incorrect physical side")
    n = info["samples"]
    with np.load(folder / "training.npz", allow_pickle=False) as data:
        for field, width in (
            ("state_si", 23),
            ("actions_mean_si", 9),
            ("actions_commanded_si", 9),
            ("target_next_si", 18),
            ("pit_ego", 8),
        ):
            x = data[field]
            if x.shape != (n, width) or not np.isfinite(x).all():
                raise ValueError(field)
        if (
            metadata["native_step_s"] != 0.0005
            or metadata["sample_period_s"] != 0.02
            or not np.allclose(data["t1_s"] - data["t0_s"], 0.02, rtol=0, atol=1e-8)
            or not np.allclose(data["t1_s"][:-1], data["t0_s"][1:], rtol=0, atol=1e-8)
        ):
            raise ValueError("sample timing mismatch")
        native = data["actions_native_si"]
        if (
            native.shape != (n, 40, 9)
            or not np.array_equal(native[:, 0], data["actions_commanded_si"])
            or not np.allclose(native.mean(axis=1), data["actions_mean_si"])
            or not np.array_equal(
                data["state_before_native"][1:], data["state_after_native"][:-1]
            )
        ):
            raise ValueError("inconsistent state/action transitions")
        expected = (
            []
            if side == "wide"
            else (["FL", "RL"] if side.startswith("left") else ["FR", "RR"])
        )
        stages, wheels = data["stage"], data["target_wheel"]
        if set(stages) != {b"approach", b"front", b"rear"} or any(
            len(a) != n for a in (stages, wheels, data["phase"])
        ):
            raise ValueError("missing stage or phase")
        for i, stage in enumerate((b"front", b"rear")):
            labels = set(wheels[stages == stage]) - {b""}
            if labels != ({expected[i].encode()} if expected else set()):
                raise ValueError("physical wheel mismatch")
    info.update(
        id=key,
        side=side,
        geometry=row,
        native_step_s=metadata["native_step_s"],
        sample_period_s=metadata["sample_period_s"],
    )
    if deep:
        info.update(
            rear_min_zmp_lambda=result["rr_min_zmp_lambda"],
            rear_min_com_lambda=result["rr_min_com_lambda"],
        )
    else:
        if not info["eligible"] or not metadata["mission_pass"]:
            raise ValueError("ineligible shallow episode")
        info.update(tracking(folder, result))
    return info


def report(folder):
    from audit_shared_tandem import read, recipe

    plan = read(folder / "design.json")
    completed = [
        json.loads(line) for line in (folder / "results.jsonl").read_text().splitlines()
    ]
    if any("error" in v for v in completed):
        raise ValueError(
            "failed workers: " + str([v for v in completed if "error" in v])
        )
    jobs = {v["id"]: v for v in completed}
    expected = {key for key, _, _ in plan["rows"]}
    if set(jobs) != expected or len(completed) != len(expected):
        raise ValueError("incomplete results or duplicate job")
    episodes = []
    for key, side, row in plan["rows"]:
        job = jobs[key]
        info = review(ROOT / job["run"], key, side, row)
        if job["exit_code"] or job["sha256"] != info["result_sha256"]:
            raise ValueError("worker failure or result changed: " + key)
        episodes.append(info)
    if len({v["trajectory_sha256"] for v in episodes}) != len(episodes):
        raise ValueError("duplicate archive")
    if len({(v["vehicle_key"], v["tire_sha256"]) for v in episodes}) != 1:
        raise ValueError("inconsistent vehicle or tire")
    return dict(
        seed=plan["seed"], commit=plan["commit"], contact=recipe(), episodes=episodes
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True)
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--only", nargs="+")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument(
        "--audit",
        action="store_true",
        help="review existing runs from the named plan only",
    )
    args = parser.parse_args()
    validate_identifier(args.name)
    if args.audit:
        if args.only:
            parser.error("--audit reviews the entire saved plan")
        print(
            json.dumps(
                report(ROOT / "runs/_checks" / args.name), indent=2, allow_nan=False
            )
        )
        return 0
    rows = design(args.seed)
    if args.only:
        rows = [v for v in rows if v[0] in args.only]
        if len(rows) != len(args.only):
            parser.error("unknown or duplicated case")
    keys = {scene_key(side, row) for _, side, row in rows}
    if len(keys) != len(rows):
        raise ValueError("duplicate scenes")
    for row in rows:
        print(*row, flush=True)
    if not args.execute:
        return 0
    folder = ROOT / "runs/_checks" / args.name
    folder.mkdir(parents=True, exist_ok=False)
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    (folder / "design.json").write_text(
        json.dumps(dict(seed=args.seed, commit=commit, rows=rows), indent=2),
        encoding="utf8",
    )
    good = True
    with ThreadPoolExecutor(2) as workers, (folder / "results.jsonl").open(
        "x"
    ) as stream:
        futures = {workers.submit(execute, folder, row): row[0] for row in rows}

        for i, f in enumerate(as_completed(futures), 1):
            try:
                r = f.result()
                good &= (
                    r["exit_code"] == 0
                    and r["engineering"]
                    and not r["failed"]
                    and (
                        r["status"] == "PASS"
                        if r["id"].startswith("D")
                        else r["status"] == "SIMULATION_PASS" and r["eligible"] is True
                    )
                )
            except Exception as exc:
                r = dict(id=futures[f], error=repr(exc))
                good = False
            print(json.dumps(r), file=stream, flush=True)
            print(
                i,
                len(rows),
                r.get("id"),
                r.get("status"),
                r.get("failed"),
                r.get("error", ""),
                flush=True,
            )
    return int(not good)


if __name__ == "__main__":
    sys.exit(main())
