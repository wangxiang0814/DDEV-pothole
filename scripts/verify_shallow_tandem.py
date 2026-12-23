"""Replay one frozen local R4 case, with no uploader or planner loop."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
from datetime import datetime
from plan_shallow_press_batch import ROOT, case_args, limits, inspect_case


def main():
    matrix = json.loads(
        (ROOT / "evidence/shallow_tandem_r4.json").read_text(encoding="utf-8")
    )
    rows = {r["id"]: r for r in matrix["cases"]}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case_id", choices=sorted(rows))
    parser.add_argument(
        "--execute",
        action="store_true",
        help="otherwise check the setup without starting TruckSim",
    )
    args = parser.parse_args()
    row = rows[args.case_id]
    name = "r4_" + args.case_id + "_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    cfg = limits()
    if cfg["contact_revision"] != matrix["contact_revision"]:
        raise ValueError("validation scope has changed")
    options = case_args(row["case"], row["geometry"], cfg)
    if options != row["arguments"]:
        raise ValueError("frozen arguments have changed")
    setup = inspect_case(row["case"], name, options)
    print(
        row["case"],
        row["geometry"],
        setup["contact_recipe"]["contact_revision"],
        flush=True,
    )
    if not args.execute:
        return
    subprocess.run(
        [
            sys.executable,
            "scripts/run_strategy.py",
            "--strategy",
            "shallow_press",
            "--case",
            row["case"],
            "--run-id",
            name,
            *options,
        ],
        cwd=ROOT,
        check=True,
    )
    path = ROOT / "runs/shallow_press" / row["case"] / name
    result = json.loads((path / "result.json").read_text(encoding="utf-8"))
    cb = result["contact_callback"]
    if not (
        result["simulation_pass"]
        and all(result["criteria"].values())
        and result["engineering"]["passed"]
        and result["engineering"]["vehicle_key"] == row["metrics"]["vehicle"]
        and result["native"]["reached_configured_stop"]
        and cb["interface_valid"]
        and cb["query_count"] == row["metrics"]["queries"]
        and result["plant"]["recipe_sha256"] == cfg["plant_recipe_sha256"]
        and result["aligned_training"]["contact_revision"] == matrix["contact_revision"]
    ):
        raise RuntimeError("R4 validation failed, see " + str(path))
    print(result["status"], path)
    for key in (
        "pit_loaded_slip_peak_m_s",
        "path_peak_m",
        "roll_peak_deg",
        "pitch_peak_deg",
    ):
        print(key, result["metrics"][key], "reference", row["metrics"][key])


if __name__ == "__main__":
    main()
