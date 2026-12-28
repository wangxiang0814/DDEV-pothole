"""Recheck the short-wide R7 controller without touching the frozen campaign."""

import argparse
import shutil
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
import run_r7_campaign as c
from ddevsim.strategies.shallow_press.short_exit import weight
from r7_scene_audit import check_native_scene
from run_sampling_chunks import exclusive

P = ROOT / "runs/_plans"
B = ROOT / "runs/_batches"
VALIDATION = [
    ([50, 174, 4, -3, 10], 2.30),
    ([54, 202, 4, 14, 11], 2.06),
    ([52, 186, 4, -8, 14], 1.99),
    ([56, 194, 4, 10, 15], 2.20),
]


def design(tag):
    if (
        c.sha256_file(P / "r7_2048/episodes.csv")
        != "3f2d8a269096bdb806ec5083276c7c678f185b988b0a58cb8f21d8cda8d9f889"
    ):
        raise ValueError("plan mismatch")
    data = c.read(P / "r7_2048/campaign.json")["rows"]
    rows = {}
    for part in ("p1", "p2"):
        for key, row in c.expand(data, "r7_2048", part).items():
            l, w, d, *_ = row["geometry"]
            if row["kind"] != "wide" or not weight(
                l / 100, w / 100, d / 100, row["target_kph"]
            ):
                continue
            row.pop("split")
            row.update(campaign=tag, replaces=key)
            rows[tag + "_" + row["run_id"]] = row
    for i, (g, v) in enumerate(VALIDATION):
        if any(r["geometry"] == g for r in data):
            raise ValueError("validation overlap")
        rid = "ind_%02d" % i
        _, opt = c.press.hold_job("wide", rid, g, v)
        rows[tag + "_" + rid] = dict(
            kind="wide",
            geometry=g,
            target_kph=v,
            side="both",
            campaign=tag,
            revision=c.REVISION,
            expert="shallow_press",
            run_id=rid,
            cap=opt["approach_speed_cap_kph"],
            group_id=tag + "_" + rid,
        )
    return rows


def solve(tag):
    rows = design(tag)
    plan = P / tag
    if not plan.exists():
        c.make_part(plan, rows)
        c.write(plan / "sampling.json", rows)
    if c.read(plan / "sampling.json") != rows:
        raise ValueError("revision mismatch")
    batch = B / tag
    batch.mkdir(exist_ok=True)
    jobs, identity = c.chunks.shallow.load_jobs(plan / "plan.json", tag)
    if (batch / "identity.json").exists():
        if c.read(batch / "identity.json") != identity:
            raise ValueError("source changed")
    else:
        c.write(batch / "identity.json", identity)

    def run(job):
        k, p, command, case = job
        if not p.exists():
            if (
                shutil.disk_usage(ROOT).free < 29e9
                or (batch / (k + ".launcher.log")).exists()
            ):
                raise RuntimeError("reserve/claim")
            print("start", k, rows[k]["geometry"], rows[k]["target_kph"], flush=True)
            c.r7_runtime.run_one(job, ROOT, batch)
        r = c.read(p / "result.json")
        check_native_scene(p, rows[k])
        print(
            "finished",
            k,
            r["simulation_pass"],
            {
                i: round(r["metrics"][i], 5)
                for i in [
                    "loaded_slip_proxy_peak_m_s",
                    "az_rms_m_s2",
                    "crossing_mean_kph",
                    "path_peak_m",
                ]
            },
            [x for x, y in r["criteria"].items() if not y],
            flush=True,
        )
        return r["simulation_pass"]

    order = ["w04_000_both", "w04_002_both", "w04_042_both", "w04_040_both"]
    jobs.sort(
        key=lambda j: order.index(j[3]["run_id"]) if j[3]["run_id"] in order else 10
    )
    print("plan", len(jobs), flush=True)
    with ThreadPoolExecutor(2) as pool:
        for start in range(0, len(jobs), 2):
            if not all(list(pool.map(run, jobs[start : start + 2]))):
                raise RuntimeError("screen failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("tag")
    a = parser.parse_args()
    c.validate_identifier(a.tag)
    if not a.tag.startswith("r7short"):
        raise ValueError("expected fresh short campaign")
    with exclusive(P / "r7_2048/campaign.lock"):
        solve(a.tag)
