"""Bounded R7 dispatch: verify local records -> deliver -> read back -> optional archive."""

import argparse
import os
import shutil
import subprocess
import time
import sys
from pathlib import Path
from contextlib import contextmanager
from r7_runtime import native_window
import collect_shallow_press_batch as shallow
import collect_wheel_lift_batch as lift
from ddevsim.dynamics_data.verified_delivery import archive_logs, deliver, prepare
from ddevsim.scenarios.sampling import expert_for
from ddevsim.runtime.run_workspace import validate_identifier, sha256_file

ROOT = shallow.ROOT
REMOTE = "/home/ps/wangxiang/ddev-dynamics/datasets/raw/"


def load(plan, batch_id):
    raw = shallow.read(plan)
    strategies = {r["strategy"] for r in raw["runs"]}
    if strategies == {"shallow_press"} and raw["version"] == 2:
        jobs, identity = shallow.load_jobs(plan, batch_id)
        return "shallow_press", jobs, identity, None
    if strategies != {"wheel_lift"}:
        raise ValueError("expected a single R7 expert per plan")
    jobs, identity, legacy = lift.jobs_for(plan, batch_id)
    for episode, folder, command, side in jobs:
        scene = shallow.read(Path(command[command.index("--lift-scene") + 1]))
        if (
            folder.parent.name != "seed_repeat"
            or Path(command[command.index("--manifest") + 1]).resolve()
            != (ROOT / "configs/wheel_lift/centered_payload_release.json").resolve()
        ):
            raise ValueError("not the centered lift release")
        row = [scene[k] for k in ("length_cm", "width_cm", "depth_cm", "offset_cm")]
        row.append(int(command[command.index("--approach-distance-m") + 1]))
        if expert_for(side + "_track", row) != "wheel_lift":
            raise ValueError("lift routing error")
    return "wheel_lift", jobs, identity, legacy


@contextmanager
def exclusive(path):
    import msvcrt

    with path.open("a+b") as lock:
        lock.seek(0)
        msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        yield


def record_trajectories(path, proofs):
    hashes = shallow.read(path) if path.exists() else {}
    by_name = {eid: digest for digest, eid in hashes.items()}
    for _, _, meta, _ in proofs:
        digest = meta["trajectory_sha256"]
        episode = meta["episode_id"]
        if digest in hashes and hashes[digest] != episode:
            raise ValueError(
                f"duplicate state and action trajectory: {episode} and {hashes[digest]}"
            )
        if by_name.get(episode, digest) != digest:
            raise ValueError("changed trajectory: " + episode)
        hashes[digest] = episode
        by_name[episode] = digest
    shallow.write(path, hashes)


def transfer(proofs, dest, retries, workers=1):
    for attempt in range(retries + 1):
        try:
            return deliver(proofs, dest, workers=workers)
        except (OSError, subprocess.TimeoutExpired, RuntimeError) as exc:
            if attempt >= retries:
                raise
            delay = 5 * (2**attempt)
            print(
                f"Transfer interrupted: {exc}. Recheck remote files in {delay}s.",
                flush=True,
            )
            time.sleep(delay)


def dispatch(args, *, prepared=None, sampling=None, registry=None):
    validate_identifier(args.batch_id)
    strategy, jobs, identity, legacy = prepared or load(
        args.plan.resolve(), args.batch_id
    )
    remote = args.remote_dir or REMOTE + strategy + "_tandem_3114_v1_e1_50hz_r7"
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
        shallow.write(progress, state)
        cache = state["verified"]
        failed = []
        existing = set(cache)
        if record_path.exists():
            existing.update(shallow.read(record_path)["episodes"])
        with native_window(ROOT, batch, jobs, args, sampling, existing) as window:
            for start in range(0, len(jobs), args.chunk_size):
                chunk = jobs[start : start + args.chunk_size]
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
                verified = transfer(
                    proofs,
                    dest,
                    getattr(args, "retries", 0),
                    getattr(args, "upload_workers", 1),
                )
                for key, path, meta, proof in proofs:
                    cache[meta["episode_id"]] = dict(
                        remote_id=key,
                        proof=verified[key],
                        sha256=sha256_file(path),
                        samples=meta.get("samples"),
                        trajectory_sha256=meta.get("trajectory_sha256"),
                        actuator_sha256=meta.get("actuator_trace", {}).get("sha256"),
                    )
                shallow.write(progress, state)
                print(f"Read back and verified {len(cache)}/{len(jobs)}", flush=True)
                if args.archive_logs and len(proofs) == len(chunk):
                    saved = 0
                    for _, path, meta, _ in proofs:
                        if (
                            meta["episode_id"] == jobs[0][0]
                            or meta["episode_id"] in args.keep
                        ):
                            continue
                        saved += archive_logs(path.parent, ROOT / "runs")
                    print(f"Lossless log savings: {saved / 1e6:.1f} MB", flush=True)
        if failed:
            print(f"{len(failed)} unqualified episodes; see {record_path}", flush=True)
            return 1
        if args.sync_only and len(cache) != len(jobs):
            print("Some episodes have not been collected. No simulations started.")
            return 1
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--plan", required=True, type=Path)
    p.add_argument("--batch-id", required=True)
    p.add_argument("--chunk-size", type=int, default=8)
    p.add_argument("--reserve-gb", type=int, default=20)
    p.add_argument("--workers", type=int, choices=[1, 2], default=2)
    p.add_argument("--ssh-host", default=os.getenv("DDEV_DYNAMICS_SSH_HOST", "ddev-pi"))
    p.add_argument("--remote-dir")
    p.add_argument("--remote-python", default="python3")
    p.add_argument("--execute", action="store_true")
    p.add_argument("--local-only", action="store_true")
    p.add_argument("--sync-only", action="store_true")
    p.add_argument("--archive-logs", action="store_true")
    p.add_argument("--keep", nargs="*", default=[])
    args = p.parse_args()
    if (
        args.chunk_size < 1
        or args.reserve_gb < 1
        or args.local_only
        and (args.archive_logs or args.sync_only)
    ):
        p.error("invalid chunk, space reserve, or local-only transfer options")
    return dispatch(args)


if __name__ == "__main__":
    sys.exit(main())
