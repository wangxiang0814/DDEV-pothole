"""Isolated R7 scheduling layer. The frozen solver and receipt formats are unchanged."""

from concurrent.futures import ThreadPoolExecutor
from collections import deque
from pathlib import Path
import argparse
import json
import shutil
import time
import threading
import subprocess
import run_r7_campaign as c
from run_sampling_chunks import (
    ROOT,
    shallow,
    lift,
    exclusive,
    prepare,
    record_trajectories,
    transfer,
    archive_logs,
    sha256_file,
    validate_identifier,
)
from ddevsim.dynamics_data.verified_delivery import readback


# The V1 sidecar remains immutable. A transition only accepts the released V1
# digest and exactly the same campaign and solver identity.
V1 = "31219a4c0b82d0b9a3ad9984a7608d4f116dc17299b418205cb95e2078a44388"


def pin_scheduler(batch, identity):
    old = batch / "stream_version.json"
    if old.exists() and shallow.read(old) != dict(
        scheduler_sha256=V1, identity=identity
    ):
        raise ValueError("changed scheduler or identity")
    path = batch / "stream_version_v2.json"
    version = dict(scheduler_sha256=sha256_file(Path(__file__)), identity=identity)
    if path.exists():
        if shallow.read(path) != version:
            raise ValueError("changed scheduler or identity")
    else:
        shallow.write(path, version)


def native_stopped(folder):
    """A finalized native output releases capacity, never a quality or upload gate."""
    output = folder / "model" / "output"
    for prefix in ("shallow_preview", "contact_mpc_stationary_probe"):
        end = output / (prefix + "_end.par")
        log = output / (prefix + "_log.txt")
        try:
            if not end.is_file():
                continue
            with end.open("rb") as f:
                f.seek(-64, 2)
                if f.read().splitlines()[-1:] != [b"END"]:
                    continue
            with log.open("rb") as f:
                f.seek(-min(f.seek(0, 2), 1024), 2)
                tail = f.read()
            if b"Run stopped at t = " in tail and b"Computational time ratio:" in tail:
                return True
        except OSError:
            pass  # absent, short or still open for writing: keep the slot
    return False


class OverlapWindow(c.r7_runtime.NativeWindow):
    """Two integrations and up to two finished integrations still packaging data."""

    def _serve(self):
        rt = c.r7_runtime
        active = {}
        packing = set()
        tick = idx = 0
        try:
            with ThreadPoolExecutor(max_workers=2 * self.limit) as pool:
                while not self.stop.is_set():
                    for eid, (future, path) in list(active.items()):
                        if future.done():
                            self.timing[eid] = future.result()
                            del active[eid]
                            packing.discard(eid)
                            with self.condition:
                                self.finished.add(eid)
                                self.condition.notify_all()
                            print(
                                f"[solver exit] {eid}  {self.timing[eid]:.1f}s | pending quality checks",
                                flush=True,
                            )
                        elif eid not in packing and native_stopped(path):
                            packing.add(eid)
                            print(f"[native stopped] {eid} | packaging", flush=True)

                    while (
                        idx < self.end
                        and len(active) - len(packing) < self.slots
                        and len(active) < 2 * self.limit
                        and not self.stop.is_set()
                    ):
                        job = self.jobs[idx]
                        eid, folder, *_ = job
                        idx += 1
                        if eid in self.skip or folder.exists():
                            with self.condition:
                                self.finished.add(eid)
                                self.condition.notify_all()
                            continue
                        required = (
                            self.args.reserve_gb * 10**9
                            + (len(active) + 1) * 300_000_000
                        )
                        if shutil.disk_usage(self.root).free < required:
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
                            pool.submit(rt.run_one, job, self.root, self.batch),
                            folder,
                        )
                    now = time.monotonic()
                    if now - tick >= 10:
                        self._report(
                            now,
                            {
                                k: rt.clock(path)
                                for k, (_, path) in active.items()
                                if k not in packing
                            },
                        )
                        tick = now
                    self.stop.wait(0.25)
        except BaseException as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()
        finally:
            self._report(time.monotonic(), {})


def native_window(root, batch, jobs, args, records, existing):
    if args.sync_only or not args.pipeline:
        return c.r7_runtime.native_window(root, batch, jobs, args, records, existing)
    if args.workers != 2 or getattr(args, "adaptive", False):
        raise ValueError("R7 stream requires two fixed native lanes")
    return OverlapWindow(root, batch, jobs, args, records, existing)


def transient(exc):
    return isinstance(exc, subprocess.TimeoutExpired) or any(
        part in str(exc).lower()
        for part in (
            "timed out",
            "connection refused",
            "connection closed",
            "connection reset",
            "network is unreachable",
            "broken pipe",
            "could not resolve hostname",
            "no route to host",
            "connection aborted",
            "connection lost",
        )
    )


def require_remote(expected, dest):
    if readback(expected, **dest) != expected:
        raise ValueError("prior server proof mismatch")


def retry_connection(fn, *args):
    # Only transport failures are retryable. A remote conflict remains fatal.
    while True:
        try:
            return fn(*args)
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
            if not transient(exc):
                raise
            print(
                f"[offline] {exc} | local files retained, retrying in 60s", flush=True
            )
            time.sleep(60)


class DeliveryLane:
    """Two independent transfers. One ordered publisher owns both receipt and archive."""

    def __init__(self, batch, args, jobs, dest, state):
        self.batch, self.args, self.jobs, self.dest, self.state = (
            batch,
            args,
            jobs,
            dest,
            state,
        )
        self.pending = deque()
        self.prior = None
        self.io = ThreadPoolExecutor(
            max_workers=args.upload_groups, thread_name_prefix="transfer"
        )
        self.publisher = ThreadPoolExecutor(max_workers=1, thread_name_prefix="receipt")
        self.journal_lock = threading.Lock()

    def defer_remote(self, expected):
        if expected:
            self.prior = self.io.submit(
                retry_connection, require_remote, expected, self.dest
            )

    def log(self, event, **kw):
        with self.journal_lock, (self.batch / "stream_times.jsonl").open(
            "a", encoding="utf8"
        ) as f:
            f.write(json.dumps(dict(time=time.time(), event=event, **kw)) + "\n")

    def __enter__(self):
        return self

    def __exit__(self, typ, exc, tb):
        try:
            if self.prior is not None:
                self.prior.result()
            while self.pending:
                self.pending.popleft().result()
        finally:
            self.io.shutdown(wait=True)
            self.publisher.shutdown(wait=True)

    def capacity(self):
        # Bound all pending transfers by disk headroom and the group count. NativeWindow adds at most
        # the current and next group. Reserve for both raw data and ZIP copies.
        group_bytes = self.args.chunk_size * 320_000_000
        spare = shutil.disk_usage(ROOT).free - self.args.reserve_gb * 10**9
        return min(self.args.buffer_groups, max(0, int(spare // group_bytes) - 2))

    def admit(self):
        if self.prior is not None and self.prior.done():
            self.prior.result()
        while self.pending and (
            self.pending[0].done() or len(self.pending) >= self.capacity()
        ):
            self.pending.popleft().result()
        if self.capacity() == 0:
            raise RuntimeError(
                "disk reserve insufficient for current and prefetched groups"
            )

    def submit(self, proofs, whole):
        key = proofs[0][2]["episode_id"]
        self.log("queue", group=key, size=len(proofs))

        def send():
            if self.prior is not None:
                self.prior.result()
            self.log("send", group=key)
            verified = retry_connection(
                transfer, proofs, self.dest, self.args.retries, self.args.upload_workers
            )
            if verified != {k: proof for k, _, _, proof in proofs}:
                raise ValueError("delivery proof mismatch")
            self.log("verified", group=key)
            return verified

        sender = self.io.submit(send)
        prior = self.pending[-1] if self.pending else None

        def commit():
            if prior is not None:
                prior.result()
            verified = sender.result()
            cache = dict(self.state["verified"])
            for k, path, meta, proof in proofs:
                digest = sha256_file(path)
                header = dict(
                    c.chunks.shallow.read(
                        path.with_name("training_batch_metadata.json")
                    )
                )
                if header != meta:
                    raise ValueError("local metadata changed during transfer")
                import hashlib
                from ddevsim.dynamics_data.lift_upload import remote_metadata

                h = dict(
                    remote_metadata(header),
                    sha256=digest,
                    byte_count=path.stat().st_size,
                )
                if (
                    hashlib.sha256(
                        json.dumps(h, sort_keys=True, allow_nan=False).encode()
                    ).hexdigest()
                    != proof
                ):
                    raise ValueError("local archive changed during transfer")
                for name, spec in {
                    "actuator.npz": meta["actuator_trace"],
                    **meta["acceptance_files"],
                }.items():
                    if sha256_file(path.with_name(name)) != spec["sha256"]:
                        raise ValueError("local evidence changed during transfer")
                cache[meta["episode_id"]] = dict(
                    remote_id=k,
                    proof=verified[k],
                    sha256=digest,
                    samples=meta["samples"],
                    trajectory_sha256=meta["trajectory_sha256"],
                    actuator_sha256=meta["actuator_trace"]["sha256"],
                )
            shallow.write(
                self.batch / "delivery.json", dict(self.state, verified=cache)
            )
            self.state["verified"] = cache
            self.log("commit", group=key, count=len(cache))
            print(f"Read back and verified {len(cache)}/{len(self.jobs)}", flush=True)
            if whole:
                saved = sum(
                    archive_logs(path.parent, ROOT / "runs")
                    for _, path, meta, _ in proofs
                    if meta["episode_id"] != self.jobs[0][0]
                    and meta["episode_id"] not in self.args.keep
                )
                print(f"Lossless log savings: {saved / 1e6:.1f} MB", flush=True)
                self.log("archive", group=key, saved=saved)

        self.pending.append(self.publisher.submit(commit))


def verify_prior(batch, jobs, sampling, identity, dest, cache, registry):
    if not cache:
        return
    ledger = shallow.read(batch / "training_batch.json")
    by_id = {j[0]: j[1] for j in jobs}
    hashes = shallow.read(registry)
    if ledger["identity"] != identity or not cache.keys() <= by_id.keys():
        raise ValueError("prior ledger mismatch")
    expected = {}
    for eid, ack in cache.items():
        info = ledger["episodes"][eid]
        p = by_id[eid]
        if (
            not info.get("imitation_trainable")
            or info.get("error")
            or Path(info["local"]) != p
            or p.resolve() != p.absolute()
            or info["local_sha256"] != ack["sha256"]
            or info["actuator_sha256"] != ack["actuator_sha256"]
            or hashes.get(ack["trajectory_sha256"]) != eid
        ):
            raise ValueError("invalid prior receipt: " + eid)
        from r7_scene_audit import check_native_scene

        check_native_scene(p, sampling[eid])
        k, _, meta, proof = prepare(
            p,
            eid,
            ack["sha256"],
            sampling=sampling[eid],
            actuator_sha=ack["actuator_sha256"],
        )
        if (
            ack["proof"] != proof
            or ack["remote_id"] != k
            or meta["trajectory_sha256"] != ack["trajectory_sha256"]
            or meta["samples"] != ack["samples"]
            or k in expected
        ):
            raise ValueError("prior metadata mismatch: " + eid)
        expected[k] = proof
    try:
        require_remote(expected, dest)
    except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
        if not transient(exc):
            raise
        print(
            "[offline] Prior local files checked. Server receipts must be rechecked before any transfer.",
            flush=True,
        )
        return expected
    print(
        f"Verified existing local and remote receipts: {len(expected)}. No rerun.",
        flush=True,
    )


def dispatch(args, *, prepared, sampling, registry):
    validate_identifier(args.batch_id)
    strategy, jobs, identity, legacy = prepared
    remote = args.remote_dir
    dest = dict(host=args.ssh_host, remote_dir=remote, remote_python=args.remote_python)
    print(
        f"{strategy} | {len(jobs)} episodes | chunk={args.chunk_size} | {remote}",
        flush=True,
    )
    if not args.execute:
        return 0
    batch = ROOT / "runs/_batches" / args.batch_id
    batch.mkdir(parents=True, exist_ok=True)
    if batch.resolve() != batch.absolute():
        raise ValueError("linked batch")
    progress = batch / "delivery.json"
    record_path = batch / "training_batch.json"
    with exclusive(batch / "dispatch.lock"):
        state = (
            shallow.read(progress)
            if progress.exists()
            else dict(destination=dest, identity=identity, verified={})
        )
        if state["identity"] != identity or state["destination"] != dest:
            raise ValueError("changed inputs or destination; choose a fresh batch ID")
        if not progress.exists():
            if args.sync_only:
                raise ValueError("sync requires an existing delivery record")
            if record_path.exists() or any(job[1].exists() for job in jobs):
                raise ValueError("existing batch or episode: choose fresh identifiers")
        elif state["verified"] and not record_path.exists():
            raise ValueError("missing verified batch record")
        pin_scheduler(batch, identity)
        shallow.write(progress, state)
        cache = state["verified"]
        failed = []
        existing = set(cache)
        if record_path.exists():
            existing.update(shallow.read(record_path)["episodes"])
        deferred = verify_prior(batch, jobs, sampling, identity, dest, cache, registry)
        with DeliveryLane(batch, args, jobs, dest, state) as lane, native_window(
            ROOT, batch, jobs, args, sampling, existing
        ) as window:
            lane.defer_remote(deferred)
            for start in range(0, len(jobs), args.chunk_size):
                chunk = jobs[start : start + args.chunk_size]
                if all(j[0] in cache for j in chunk):
                    continue
                lane.admit()
                lane.log("admit", group=chunk[0][0])
                print(
                    f"[{start + 1}-{start + len(chunk)}/{len(jobs)}] verifying",
                    flush=True,
                )
                prev = (
                    shallow.read(record_path)
                    if record_path.exists()
                    else {"identity": identity, "episodes": {}}
                )
                if prev["identity"] != identity:
                    raise ValueError("collector record changed")
                pending = [
                    j
                    for j in chunk
                    if j[0] not in cache
                    and (
                        not prev["episodes"].get(j[0], {}).get("imitation_trainable")
                        or prev["episodes"][j[0]].get("error")
                    )
                ]
                if pending and not args.sync_only:
                    if window is not None:
                        window.wait_group(start, len(chunk))
                        lane.log(
                            "solved",
                            group=chunk[0][0],
                            workers=window.slots,
                            seconds=[window.timing.get(j[0]) for j in chunk],
                        )
                    elif (
                        shutil.disk_usage(ROOT).free
                        < args.reserve_gb * 10**9 + len(pending) * 300_000_000
                    ):
                        raise RuntimeError(
                            "free space below reserve; verify/upload completed captures first"
                        )
                    local = argparse.Namespace(
                        batch_id=args.batch_id,
                        limit=None,
                        workers=min(2, args.workers)
                        if window is not None
                        else args.workers,
                        local_only=True,
                        compact_logs=False,
                        sync_only=False,
                    )
                    if strategy == "shallow_press":
                        code = shallow.execute(pending, identity, local)
                    else:
                        with exclusive(batch / "batch.lock"):
                            code = lift.collect(local, pending, identity, legacy, batch)
                    if code and sampling is None:
                        raise RuntimeError(
                            "failed local qualification; group retained, see training_batch.json"
                        )
                if window is not None and pending and record_path.is_file():
                    ledger = shallow.read(record_path)
                    for eid, *_ in pending:
                        if eid in window.timing and eid in ledger["episodes"]:
                            ledger["episodes"][eid]["solver_wall_s"] = window.timing[
                                eid
                            ]
                    ledger["planned"] = len(jobs)
                    shallow.write(record_path, ledger)
                entries = (
                    shallow.read(record_path)["episodes"]
                    if record_path.exists()
                    else {}
                )
                # Individual failures remain in the ledger; never upload or archive
                # them. Stop on a completely failed group (e.g. unavailable license).
                if sampling is not None and pending and not args.sync_only and code:
                    if not any(
                        entries.get(j[0], {}).get("imitation_trainable")
                        and not entries[j[0]].get("error")
                        for j in pending
                    ):
                        raise RuntimeError(
                            "no qualified captures in pending group; see training_batch.json"
                        )
                proofs = []
                for episode, folder, _, _ in chunk:
                    info = entries.get(episode)
                    if not info:
                        if args.sync_only and episode not in cache:
                            continue
                        raise ValueError("missing episode " + episode)
                    if (
                        sampling is not None
                        and episode not in cache
                        and (info.get("error") or not info.get("imitation_trainable"))
                    ):
                        failed.append(episode)
                        print(f"INELIGIBLE {episode} | retained locally", flush=True)
                        continue
                    if (
                        not info.get("imitation_trainable")
                        or info.get("error")
                        or Path(info["local"]) != folder
                        or folder.name != episode
                        or folder.resolve() != folder.absolute()
                    ):
                        raise ValueError("ineligible or unsafe record " + episode)
                    if sampling is None:
                        proof = prepare(folder, episode, info["local_sha256"])
                    else:
                        if sampling[episode].get("revision") == "r7_lhs2048_v1":
                            from r7_scene_audit import check_native_scene

                            check_native_scene(folder, sampling[episode])
                        proof = prepare(
                            folder,
                            episode,
                            info["local_sha256"],
                            sampling=sampling[episode],
                            actuator_sha=info["actuator_sha256"],
                        )
                    if episode in cache and cache[episode]["proof"] != proof[3]:
                        raise ValueError("local metadata changed")
                    proofs.append(proof)
                if not proofs:
                    continue
                if sampling is not None:
                    record_trajectories(registry, proofs)
                    for _, path, meta, _ in proofs:
                        shallow.write(
                            path.with_name("training_batch_metadata.json"), meta
                        )
                    print(
                        f"{args.batch_id} | qualified {sum(bool(e.get('imitation_trainable')) for e in entries.values())}/{len(jobs)} | {sum(p[2]['samples'] for p in proofs)} frames checked",
                        flush=True,
                    )
                if args.local_only:
                    continue
                lane.submit(proofs, len(proofs) == len(chunk))
        if failed or len(state["verified"]) != len(jobs):
            print("Incomplete partition; failures retained", failed, flush=True)
            return 1
        return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--upload-groups", type=int, choices=[1, 2], default=2)
    parser.add_argument(
        "--buffer-groups", type=int, choices=[2, 3, 4, 8, 16], default=16
    )
    args = parser.parse_args()
    tag = "r7_2048"
    plan = ROOT / "runs/_plans" / tag
    if (
        plan.resolve() != plan.absolute()
        or sha256_file(plan / "episodes.csv")
        != "3f2d8a269096bdb806ec5083276c7c678f185b988b0a58cb8f21d8cda8d9f889"
    ):
        raise ValueError("changed campaign")
    ready = c.preflight(plan, tag, 20261226)
    if not args.execute:
        print("Dry run. No solver or upload.")
        return 0
    with exclusive(plan / "campaign.lock"):
        rc = 0
        for part in c.PARTS:
            loaded, records = ready[part]
            opt = argparse.Namespace(
                **vars(args),
                batch_id=tag + "_" + part,
                campaign=tag,
                remote_dir=c.chunks.REMOTE + tag + "/" + loaded[0],
                ssh_host="ddev-pi",
                remote_python="python3",
                reserve_gb=20,
                adaptive=False,
                pipeline=True,
                workers=2,
                chunk_size=4,
                upload_workers=2,
                retries=5,
                archive_logs=True,
                keep=[],
                sync_only=False,
                local_only=False,
            )
            rc |= dispatch(
                opt,
                prepared=loaded,
                sampling=records,
                registry=plan / "trajectory_hashes.json",
            )
        print(c.r7_runtime.summary(ROOT, tag), flush=True)
        return rc


if __name__ == "__main__":
    raise SystemExit(main())
