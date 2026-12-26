"""Bounded native job queue. One independent Python process and simfile per run."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
import json
import os
import shutil
import subprocess
import sys
import threading
import time


def capacity():
    try:
        import psutil

        cores = psutil.cpu_count(logical=False) or os.cpu_count() or 1
        usable_gb = max(1, int(psutil.virtual_memory().available / 1e9) - 4)
        return max(1, min(cores, len(psutil.Process().cpu_affinity()), usable_gb))
    except (ImportError, AttributeError, OSError):
        return 2


def format_bar(n, total):
    f = min(1, n / max(1, total))
    cells = int(f * 22)
    return f"[{'#' * cells}{'.' * (22 - cells)}] {n:>4}/{total} {100 * f:5.1f}%"


def ledger(path):
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf8"))
    except (OSError, ValueError):
        return {}


def read_status(root, tag):
    totals = []
    for suffix in ("p1", "l1", "p2", "l2"):
        batch = root / "runs/_batches" / f"{tag}_{suffix}"
        entries = ledger(batch / "training_batch.json").get("episodes", {})
        sent = ledger(batch / "delivery.json").get("verified", {})
        live = ledger(batch / "live.json")
        active = (
            live.get("active", {}) if time.time() - live.get("time", 0) < 60 else {}
        )
        good = sum(
            bool(v.get("imitation_trainable")) and not v.get("error")
            for v in entries.values()
        )
        totals.append((suffix, len(entries), good, len(sent), active))
    return totals


def summary(root, tag, detail=True, total=2048):
    info = read_status(root, tag)
    counts = [sum(r[i] for r in info) for i in range(1, 4)]
    done, good, sent = counts
    free = shutil.disk_usage(root).free / 1e9
    lines = [
        f"{tag}  |  checked {format_bar(done, total)}  |  qualified {good}  |  failed {done - good}  |  verified {sent}  |  disk {free:.1f} GB"
    ]
    if detail:
        for name, n, ok, ack, active in info:
            lines.append(
                f" {name}  {format_bar(n, 512)}  |  OK {ok:3}   FAIL {n - ok:3}   verified {ack:3}   running {len(active):2}"
            )
            for key, seconds in active.items():
                lines.append(f"      {key:<40}  TruckSim {seconds:7.2f} s")
    return "\n".join(lines)


def watch(root, tag):
    print("Read only. Ctrl+C stops this monitor, not the campaign.", flush=True)
    try:
        while True:
            print(
                ("\033[2J\033[H" if sys.stdout.isatty() else "") + summary(root, tag),
                flush=True,
            )
            time.sleep(5)
    except KeyboardInterrupt:
        return 0


def clock(folder):
    for name in ("native_1ms.csv", "native_5ms.csv"):
        try:
            with (folder / name).open("rb") as f:
                f.seek(-min(f.seek(0, 2), 16384), 2)
                return float(f.read().splitlines()[-2].split(b",", 1)[0])
        except (ValueError, IndexError, OSError):
            pass
    return 0.0


def run_one(job, root, batch):
    eid, folder, cmd, _ = job
    if folder.exists():
        raise RuntimeError("unexpected existing output " + eid)
    env = dict(
        os.environ,
        PYTHONUTF8="1",
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
    )
    start = time.monotonic()
    with (batch / (eid + ".launcher.log")).open("a", encoding="utf8") as stream:
        proc = subprocess.run(
            cmd, cwd=root, stdout=stream, stderr=subprocess.STDOUT, env=env
        )
    if (
        proc.returncode not in (0, 1)
        or not (folder / "result.json").exists()
        or not (folder / "run_manifest.json").exists()
    ):
        raise RuntimeError(
            f"{eid} solver failed; retained output. See {batch / (eid + '.launcher.log')}"
        )
    return time.monotonic() - start


class NativeWindow:
    """Solve ahead while the main thread audits, transfers and archives prior jobs.

    Admission in max mode grows only after every currently active solver
    shows simultaneous progress in its own native CSV. No license probing.
    """

    def __init__(self, root, batch, jobs, args, records, existing):
        self.root = root
        self.batch = batch
        self.jobs = jobs
        self.args = args
        self.records = records
        self.skip = set(existing)
        self.limit = args.workers
        self.growing = getattr(args, "adaptive", False)
        self.slots = min(2, self.limit) if self.growing else self.limit
        self.stop = threading.Event()
        self.condition = threading.Condition()
        self.finished = set()
        self.end = 0
        self.error = None
        self.thread = threading.Thread(target=self._serve, name="r7-admission")
        self.timing = {}
        self.live_path = batch / "live.json"

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, typ, exc, tb):
        self.stop.set()
        self.thread.join()
        if self.error and exc is None:
            raise self.error

    def wait_group(self, start, count):
        with self.condition:
            # At most one group plus one solver pool waiting for upload.
            self.end = min(len(self.jobs), start + count + max(count, self.limit))
            targets = {j[0] for j in self.jobs[start : start + count]}
            while not targets <= self.finished:
                if self.error:
                    raise self.error
                self.condition.wait(1)

    def _report(self, now, active):
        payload = dict(
            time=time.time(), slots=self.slots, limit=self.limit, active=active
        )
        tmp = self.live_path.with_suffix(".tmp")
        try:
            tmp.write_text(json.dumps(payload), encoding="utf8")
            tmp.replace(self.live_path)
        except OSError:
            pass
        print(
            summary(
                self.root,
                self.args.campaign,
                False,
                getattr(self.args, "total_episodes", 2048),
            )
            + f" | native {len(active)}/{self.slots} | ceiling {self.limit}",
            flush=True,
        )
        if active:
            print(
                "  " + "  ".join(f"{key} {sec:.1f}s" for key, sec in active.items()),
                flush=True,
            )

    def _serve(self):
        with ThreadPoolExecutor(max_workers=self.limit) as pool:
            active = {}
            last = {}
            tick = 0
            idx = 0
            try:
                while not self.stop.is_set():
                    for eid, (future, folder) in list(active.items()):
                        if future.done():
                            duration = future.result()
                            self.timing[eid] = duration
                            del active[eid]
                            with self.condition:
                                self.finished.add(eid)
                                self.condition.notify_all()
                            print(
                                f"[solver exit] {eid}  {duration:.1f}s | pending quality checks",
                                flush=True,
                            )
                    while (
                        idx < self.end
                        and len(active) < self.slots
                        and not self.stop.is_set()
                    ):
                        job = self.jobs[idx]
                        eid, folder, cmd, _ = job
                        idx += 1
                        if eid in self.skip or folder.exists():
                            with self.condition:
                                self.finished.add(eid)
                                self.condition.notify_all()
                            continue
                        if (
                            shutil.disk_usage(self.root).free
                            < self.args.reserve_gb * 10**9
                            + (len(active) + 1) * 300_000_000
                        ):
                            raise RuntimeError(
                                "disk reserve reached; sync or free space before resuming"
                            )
                        row = self.records[eid]
                        length, width, depth, y, x = row["geometry"]
                        print(
                            f"[start {idx}/{len(self.jobs)}] {eid} {row['side']} L/W/D={length}/{width}/{depth}cm offset={y:+}cm approach={x}m target={row['target_kph'] or 'FSM'}",
                            flush=True,
                        )
                        active[eid] = (
                            pool.submit(run_one, job, self.root, self.batch),
                            folder,
                        )
                    now = time.monotonic()
                    if now - tick >= 10:
                        clocks = {k: clock(folder) for k, (_, folder) in active.items()}
                        if (
                            self.growing
                            and self.slots < self.limit
                            and len(active) == self.slots
                            and all(
                                k in last and t > last[k] and last[k] > 0
                                for k, t in clocks.items()
                            )
                        ):
                            self.slots += 1
                        self._report(now, clocks)
                        tick = now
                        last = clocks
                    self.stop.wait(0.35)
            except BaseException as exc:
                with self.condition:
                    self.error = exc
                    self.condition.notify_all()
            finally:
                self._report(time.monotonic(), {})


def native_window(root, batch, jobs, args, records, existing):
    if args.sync_only or not getattr(args, "pipeline", False):
        return nullcontext()
    return NativeWindow(root, batch, jobs, args, records, existing)
