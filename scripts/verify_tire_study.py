"""Isolated same-speed, single-factor TruckSim diagnostics. No upload, no training."""

import argparse
import sys
import subprocess
from verify_handoff import run_checks
from audit_shared_tandem import ROOT, read, sha256_file
from plan_shallow_press_batch import case_args
from ddevsim.vehicle_profiles.tandem.study import VARIANTS, geometry
from dataclasses import asdict


def design():
    cases = {
        "W": ("wide", [86, 208, 4, -7, 13], 2.18),
        "S": ("right_track", [50, 50, 9, 5, 10], 0.75),
    }
    return {
        prefix + "_" + variant: (case, row, v, variant)
        for prefix, (case, row, v) in cases.items()
        for variant in VARIANTS
        if prefix == "W" or variant in ("reference", "k180", "k260", "d500")
    }


def check(folder, key, spec):
    case, row, v, variant = spec
    name = folder.name + "_" + key
    args = case_args(case,row) + ["--hold-speed-kph",str(v),"--sampling-r7","--tire-study",variant]
    path = ROOT / "runs/shallow_press" / case / name
    if path.exists():
        raise FileExistsError(path)
    with (folder / (key + ".log")).open("x") as stream:
        proc = subprocess.run(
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
    cb = read(path / "contact_callback.json")
    eng = r["engineering"]
    plant = eng["plant"]
    cam = asdict(geometry(variant))
    cam["weights"] = list(cam["weights"])
    if not (
        r["scope"] == "TIRE_SENSITIVITY_ONLY"
        and not r["expert_training"]["eligible"]
        and not (path / "training.npz").exists()
        and eng["profile"] == "sensitivity_only"
        and r["plant"]["comparison"]["geometry"] == cam
        and eng["variant"] == variant
        and r["scene"]["edge_transition_m"]
        == VARIANTS[variant].get("edge_transition_m", 0.05)
        and r["config"]["crossing_kph"] == v
        and cb["interface_valid"]
        and cb["active_wheel_steps"] > 0
        and cb["query_count"] == 16 * round(r["native"]["final_time_s"] / 0.0005)
        and r["native"]["reached_configured_stop"]
        and not r["native"]["error_message"]
        and plant["echo_verified"]
        and plant["tire_sha256"] == sha256_file(path / "model/tire_comparison.tir")
    ):
        raise ValueError("diagnostic identity or solver log mismatch")
    m = r["metrics"]
    return dict(
        id=name,
        variant=variant,
        passed=proc.returncode == 0
        and r["simulation_pass"]
        and all(r["criteria"].values()),
        failed=[k for k, v in r["criteria"].items() if not v],
        geometry=cam,
        scene=r["scene"],
        plant=plant["tire_sha256"],
        result_sha256=sha256_file(path / "result.json"),
        queries=cb["query_count"],
        **{
            k: m[k]
            for k in (
                "hold_target_kph",
                "hold_mae_kph",
                "hold_p95_error_kph",
                "hold_peak_error_kph",
                "loaded_slip_proxy_peak_m_s",
                "az_rms_m_s2",
                "az_10ms_peak_m_s2",
                "path_peak_m",
                "max_wheel_load_n",
                "longest_contact_loss_s",
            )
        },
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--name", required=True)
    p.add_argument("--execute", action="store_true")
    p.add_argument("--only", nargs="+")
    p.add_argument("--workers", choices=[1, 2], type=int, default=1)
    a = p.parse_args()
    d = design()
    if a.only:
        d = {k: d[k] for k in a.only}
    if a.execute:
        sys.exit(run_checks(a.name, d, check, a.workers))
    print(d)
