"""Local-only R7 wave 2 prefetch for a disconnected, stalled wave 1.
No controller edits, registration, upload, archiving or receipt changes.
Run with --execute only when the stream owner is blocked on delivery in P1.
"""

from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
import argparse
import json
import os
import shutil
import time
import datetime
from pathlib import Path
import subprocess
import psutil
import run_r7_stream as stream
from run_sampling_chunks import exclusive
from r7_scene_audit import check_native_scene
from ddevsim.dynamics_data.lift_training import validate_release_capture

c = stream.c
ROOT = stream.ROOT
P = ROOT / "runs/_plans/r7_2048"
D = ROOT / "runs/_checks/r7_full"
BASE = ROOT / "runs/_batches"
FIRST = BASE / "r7_2048_p1"
PLAN_SHA = "3f2d8a269096bdb806ec5083276c7c678f185b988b0a58cb8f21d8cda8d9f889"


def load(path):
    return json.loads(path.read_text(encoding="utf8"))


def log(event, **kw):
    kw.update(at=datetime.datetime.now().isoformat(timespec="seconds"), event=event)
    text = json.dumps(kw)
    with (D / "wave2_prefetch.jsonl").open("a", encoding="utf8") as f:
        f.write(text + "\n")
    print(text, flush=True)


def owner_waiting(pid):
    s = load(D / "status.json")
    if s.get("collector") != pid or s["phase"] != "collecting" or s["failed"]:
        return False
    proc = psutil.Process(pid)
    if proc.ppid() != s["owner"] or "scripts/run_r7_stream.py" not in proc.cmdline():
        return False
    live = load(FIRST / "live.json")
    if live["active"] or time.time() - live["time"] > 60:
        return False
    for f in (P / "campaign.lock", FIRST / "dispatch.lock"):
        if not f.is_file():
            return False
        try:
            with exclusive(f):
                return False
        except PermissionError:
            pass
    status = load(FIRST / "training_batch.json")
    receipts = load(FIRST / "delivery.json")
    # Allow only a full offline queue and exclusively unopened later partitions.
    return (
        len(status["episodes"]) - len(receipts["verified"]) >= 64
        and len(status["episodes"]) <= 400
    )


def pack(p):
    if os.name != "nt" or not p.is_file() or p.stat().st_file_attributes & 0x800:
        return
    if p.resolve() != p or p.parents[3] != ROOT / "runs" or p.stat().st_nlink != 1:
        raise ValueError("unsafe native file")
    digest = c.sha256_file(p)
    subprocess.run(
        ["compact.exe", "/C", "/Q", str(p)],
        check=True,
        capture_output=True,
        timeout=240,
    )
    if digest != c.sha256_file(p):
        raise ValueError("native log mismatch " + str(p))


def finish(job, row, elapsed):
    key, p, *_ = job
    m = load(p / "run_manifest.json")
    t = load(p / "training.json")
    if m["run_status"] != "COMPLETED" or m.get("process_exit_code") != 0:
        raise RuntimeError("worker incomplete " + key)
    check_native_scene(p, row)
    lift = t["expert_strategy"] == "wheel_lift"
    passed = (
        (m.get("acceptance_pass") and t["task_status"] == "PASS")
        if lift
        else (
            m.get("simulation_pass")
            and t["task_status"] == "SIMULATION_PASS"
            and t["imitation_trainable"]
        )
    )
    if not passed:
        log("ineligible", episode=key)
        return False
    if lift:
        validate_release_capture(p / "training.npz", t)
    log(
        "prefetched",
        episode=key,
        seconds=round(elapsed, 2),
        samples=t["samples"],
        files={
            f: c.sha256_file(p / f)
            for f in (
                "training.npz",
                "training.json",
                "actuator.npz",
                "run_manifest.json",
                "result.json",
            )
        },
    )
    pack(p / ("native_5ms.csv" if lift else "native_1ms.csv"))
    return True


def initialize(part, ready, b):
    (strategy, jobs, identity, _), records = ready[part]
    if (
        b.resolve() != b
        or len(jobs) != 512
        or len(records) != 512
        or (b / "training_batch.json").exists()
    ):
        raise ValueError("unexpected batch")
    dest = dict(
        host="ddev-pi",
        remote_dir=c.chunks.REMOTE + "r7_2048/" + strategy,
        remote_python="python3",
    )
    expected = dict(destination=dest, identity=identity, verified={})
    record = b / "delivery.json"
    if record.exists():
        if load(record) != expected:
            raise ValueError("partition already in use")
    elif any(j[1].exists() for j in jobs):
        raise ValueError("unexpected existing output")
    stream.pin_scheduler(b, identity)
    if not record.exists():
        c.chunks.shallow.write(record, expected)
    return jobs, records


def run(part, ready, pid, headroom):
    b = BASE / ("r7_2048_" + part)
    if not owner_waiting(pid):
        return False
    b.mkdir(exist_ok=True)
    if b.resolve() != b:
        raise ValueError("linked batch")
    active = {}
    post = {}
    errors = 0
    index = 0
    with exclusive(b / "dispatch.lock"), exclusive(
        b / "batch.lock"
    ), ThreadPoolExecutor(4) as pool, ThreadPoolExecutor(1) as checks:
        jobs, records = initialize(part, ready, b)
        while True:
            for future, job in list(active.items()):
                if not future.done():
                    continue
                elapsed = future.result()
                del active[future]
                post[checks.submit(finish, job, records[job[0]], elapsed)] = job
            for future in list(post):
                if future.done():
                    if not future.result():
                        errors += 1
                    del post[future]
            integrations = sum(
                not stream.native_stopped(job[1]) for job in active.values()
            )
            while (
                index < len(jobs)
                and integrations < 2
                and len(active) < 4
                and len(post) < 4
                and errors < 5
            ):
                if shutil.disk_usage(ROOT).free < headroom or not owner_waiting(pid):
                    break
                job = jobs[index]
                k, p, *_ = job
                index += 1
                if (
                    p.name != k
                    or p.resolve() != p
                    or p.parents[2] != ROOT / "runs"
                    or not k.startswith(b.name + "_")
                ):
                    raise ValueError("unexpected path")
                if p.exists():
                    if load(p / "run_manifest.json")["run_status"] != "COMPLETED":
                        raise ValueError("incomplete " + k)
                    continue
                if (b / (k + ".launcher.log")).exists():
                    raise ValueError("existing attempt " + k)
                log("start", index=(1024 if part == "p2" else 1536) + index, episode=k)
                active[pool.submit(c.r7_runtime.run_one, job, ROOT, b)] = job
                integrations += 1
            if not active and not post:
                log("drained", part=part, through=index, failed=errors)
                return index == len(jobs) and errors < 5
            wait(list(active) + list(post), timeout=0.3, return_when=FIRST_COMPLETED)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if c.sha256_file(P / "episodes.csv") != PLAN_SHA:
        raise ValueError("changed plan")
    if (
        c.sha256_file(Path(stream.__file__))
        != load(FIRST / "stream_version_v2.json")["scheduler_sha256"]
    ):
        raise ValueError("changed scheduler")
    ready = c.preflight(P, "r7_2048", 20261226)
    if ready["p1"][0][2] != load(FIRST / "delivery.json")["identity"]:
        raise ValueError("identity mismatch")
    pid = load(D / "status.json")["collector"]
    if not owner_waiting(pid):
        print("Primary queue active or no longer blocked. No extra work.")
        return
    if not args.execute:
        print("Dry run OK. No solves or transfers.")
        return
    with exclusive(D / "p1_prefetch.lock"):
        for _, path, *_ in ready["l1"][0][1]:
            if load(path / "run_manifest.json").get("run_status") != "COMPLETED":
                raise ValueError("L1 not finished")
        for part in ("p2", "l2"):
            if not run(part, ready, pid, 32 * 10**9):
                break


if __name__ == "__main__":
    main()
