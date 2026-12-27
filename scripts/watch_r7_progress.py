"""Read-only R7 progress across native prefetch, local QA and remote receipts."""

import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import time

ROOT = Path(__file__).resolve().parents[1]
PLANS = ROOT / "runs/_plans/r7_2048"
BATCHES = ROOT / "runs/_batches"
LOGS = ROOT / "runs/_checks/r7_full"


def load(p):
    if not p.exists():
        return {}
    return json.loads(p.read_text(encoding="utf8"))


def locate(row):
    strategy = row["expert"]
    case = (
        "seed_repeat"
        if strategy == "wheel_lift"
        else "wide"
        if row["side"] == "both"
        else row["side"] + "_track"
    )
    return ROOT / "runs" / strategy / case / row["episode_id"]


def counter(name, n, total):
    k = int(28 * n / total)
    return f"{name:14} [{'#' * k}{'.' * (28 - k)}]  {n:4d} / {total}   {n * 100 / total:5.1f}%"


class Progress:
    def __init__(self):
        with (PLANS / "episodes.csv").open(encoding="utf-8-sig", newline="") as f:
            self.rows = list(csv.DictReader(f))
        self.paths = {r["episode_id"]: locate(r) for r in self.rows}
        if len(self.rows) != 2048 or len(self.paths) != 2048:
            raise ValueError("Expected all R7 IDs")
        self.completed = {}
        self.bad = set()
        self.pending = set(self.paths)
        self.local = set()
        self.parts = {r["part"] for r in self.rows}

    def read(self):
        active = []
        now = time.time()
        for key in list(self.pending):
            p = self.paths[key]
            f = p / "run_manifest.json"
            if not f.exists():
                continue
            state = load(f)
            if state.get("run_status") == "COMPLETED":
                passed = (
                    (
                        state.get("simulation_pass")
                        and state.get("task_status") == "SIMULATION_PASS"
                    )
                    if p.parents[1].name == "shallow_press"
                    else (
                        state.get("acceptance_pass")
                        and state.get("task_status") == "PASS"
                    )
                )
                if not passed or state.get("process_exit_code", 0) != 0:
                    self.bad.add(key)
                self.completed[key] = f.stat().st_mtime
                self.pending.remove(key)
            elif state.get("run_status") == "RUNNING":
                active.append(key)
        good = set()
        bad = set(self.bad)
        verified = set()
        for part in self.parts:
            b = BATCHES / ("r7_2048_" + part)
            for key, x in load(b / "training_batch.json").get("episodes", {}).items():
                if x.get("error") or not x.get("imitation_trainable"):
                    bad.add(key)
                else:
                    good.add(key)
            verified.update(load(b / "delivery.json").get("verified", {}))
        for path in (LOGS / "independent_qa").glob("r7_2048_*.json"):
            if path.stem not in self.local:
                entry = load(path)
                if (
                    entry.get("episode_id") != path.stem
                    or not entry.get("proof")
                    or path.stem not in self.paths
                ):
                    raise ValueError("inconsistent offline result")
                self.local.add(path.stem)
        good.update(self.local)
        good -= bad
        if not verified <= good or not good <= self.paths.keys():
            raise ValueError("check receipts against QA ledger")
        n = len(self.paths)
        speed = sum(now - 3600 <= t <= now for t in self.completed.values())
        counts = {
            part: sum(
                r["episode_id"] in self.completed and r["part"] == part
                for r in self.rows
            )
            for part in self.parts
        }
        disk = shutil.disk_usage(ROOT).free / 1e9
        lines = [
            "TRUCKSIM    /    R7   ALL NATIVE WORKERS    /    "
            + datetime.now().strftime("%m-%d %H:%M:%S"),
            "=" * 76,
            counter("SIMULATED", len(self.completed), n),
            counter("LOCAL QA", len(good), n),
            counter("SERVER VERIFIED", len(verified), n),
            "-" * 76,
            "Native:  "
            + "   ".join(
                f"{k.upper()} {counts[k]:3d}/512" for k in ("p1", "l1", "p2", "l2")
            ),
            f"Last 60 min: {speed} solved    Active: {len(active)}    Free: {disk:.1f} GB",
            f"Awaiting QA: {len(set(self.completed) - good - bad)}   Rejected: {len(bad)}   Passed awaiting delivery: {len(good - verified)}",
            "Running: " + ", ".join(sorted(active)),
            "Rejected: " + ", ".join(sorted(bad)[:2]),
        ]
        log = LOGS / "collector.log"
        if log.exists():
            with log.open("rb") as f:
                f.seek(max(0, f.seek(0, 2) - 80000))
                text = f.read().decode("utf8", errors="replace")
            retry = max(text.rfind("Transfer interrupted"), text.rfind("[offline]"))
            success = max(
                text.rfind("Read back and verified"), text.rfind("[uploaded]")
            )
            if retry > success and len(verified) < n:
                lines.append(
                    "Server delivery: last transfer interrupted; see collector log."
                )
        lines += [
            "-" * 76,
            "P = shallow   L = lift   |   read only; close this window to stop the monitor",
        ]
        return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--once", action="store_true")
    args = parser.parse_args()
    panel = Progress()
    while True:
        try:
            view = panel.read()
        except (OSError, ValueError) as exc:
            if args.once:
                raise
            view = f"Waiting for a consistent snapshot: {exc}"
        if not args.once and os.name == "nt":
            os.system("cls")
        print(view, flush=True)
        if args.once:
            break
        time.sleep(10)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
