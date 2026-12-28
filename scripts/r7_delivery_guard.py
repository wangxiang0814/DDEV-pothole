"""Helpers for supervising the R7 delivery thread, independent of the frozen solver."""

import json
import time
from functools import wraps
from pathlib import Path


def retry_writer(write):
    """Only retry a local atomic rename interrupted by a Windows sharing conflict."""

    @wraps(write)
    def robust(path, data):
        try:
            return write(path, data)
        except PermissionError as error:
            if (
                getattr(error, "winerror", None) not in (5, 32, 33)
                or not error.filename2
            ):
                raise
            temp = Path(error.filename)
            if Path(error.filename2) != path or temp not in (
                path.with_suffix(".tmp"),
                path.with_suffix(".json.tmp"),
            ):
                raise
            for delay in (0.05, 0.1, 0.2, 0.4, 0.8, 1.6):
                print("Retry ledger rename", path.name, error, flush=True)
                time.sleep(delay)
                if temp.is_symlink() or json.dumps(
                    json.loads(temp.read_text(encoding="utf8")),
                    sort_keys=True,
                    allow_nan=False,
                ) != json.dumps(data, sort_keys=True, allow_nan=False):
                    raise ValueError("staged ledger changed") from error
                try:
                    temp.replace(path)
                    return
                except PermissionError as exc:
                    if getattr(exc, "winerror", None) not in (5, 32, 33):
                        raise
            raise

    return robust


def completed_only(prepared):
    """Fail closed on a partial partition. Discard all native command lines."""
    strategy, jobs, identity, legacy = prepared
    checked = []
    for key, p, _, side in jobs:
        if (
            p.name != key
            or p.resolve() != p
            or not all(
                (p / name).is_file() and not (p / name).is_symlink()
                for name in (
                    "training.json",
                    "training.npz",
                    "actuator.npz",
                    "result.json",
                    "run_manifest.json",
                )
            )
        ):
            raise ValueError("missing capture " + key)
        m = json.loads((p / "run_manifest.json").read_text(encoding="utf8"))
        if (
            m.get("run_id", key) != key
            or m["run_status"] != "COMPLETED"
            or m.get("process_exit_code", 0) != 0
        ):
            raise ValueError("incomplete capture " + key)
        checked.append((key, p, [], side))
    return strategy, checked, identity, legacy


def finish_timestamp(batch, key):
    """Recover a final training_batch.tmp only if it differs by one UTC timestamp."""
    from datetime import datetime, timezone

    current = batch / "training_batch.json"
    temp = batch / "training_batch.tmp"
    prior = json.loads(current.read_text(encoding="utf8"))
    staged = json.loads(temp.read_text(encoding="utf8"))
    stamp = staged["episodes"][key]["updated_utc"]
    if (
        datetime.fromisoformat(stamp).tzinfo != timezone.utc
        or "updated_utc" in prior["episodes"][key]
    ):
        raise ValueError("unexpected timestamp")
    prior["episodes"][key]["updated_utc"] = stamp
    if json.dumps(prior, sort_keys=True, allow_nan=False) != json.dumps(
        staged, sort_keys=True, allow_nan=False
    ):
        raise ValueError("unexpected ledger differences")
    temp.replace(current)


def main():
    """Standalone replay of delivery only after a campaign owner has released its locks."""
    import argparse
    import run_r7_stream as stream
    from contextlib import ExitStack

    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument("--part", choices=stream.c.PARTS, required=True)
    ap.add_argument("--execute", action="store_true")
    args = ap.parse_args()
    tag = "r7_2048"
    plan = stream.ROOT / "runs/_plans" / tag
    logs = stream.ROOT / "runs/_checks/r7_full"
    batch_id = tag + "_" + args.part
    batch = stream.ROOT / "runs/_batches" / batch_id
    if (
        plan.resolve() != plan
        or stream.sha256_file(plan / "episodes.csv")
        != "3f2d8a269096bdb806ec5083276c7c678f185b988b0a58cb8f21d8cda8d9f889"
    ):
        raise ValueError("changed campaign")
    with ExitStack() as locks:
        if args.execute:
            for path in (
                logs / "owner.lock",
                plan / "campaign.lock",
                logs / "p1_prefetch.lock",
            ):
                locks.enter_context(stream.exclusive(path))
        prepared, records = stream.c.preflight(plan, tag, 20261226)[args.part]
        prepared = completed_only(prepared)
        if (
            not (batch / "delivery.json").is_file()
            or (logs / "pause.request").exists()
            or list(batch.glob("*.tmp"))
            or len(prepared[1]) != 512
        ):
            raise ValueError(
                "review paused, incomplete or staged batch before recovery"
            )
        if not args.execute:
            print("Complete partition. Dry run only; no transfer or solver.")
            return 0
        opt = argparse.Namespace(
            execute=True,
            batch_id=batch_id,
            campaign=tag,
            remote_dir=stream.c.chunks.REMOTE + tag + "/" + prepared[0],
            ssh_host="ddev-pi",
            remote_python="python3",
            reserve_gb=25,
            adaptive=False,
            pipeline=False,
            workers=2,
            chunk_size=4,
            upload_groups=2,
            buffer_groups=16,
            upload_workers=2,
            retries=5,
            archive_logs=True,
            keep=[],
            sync_only=False,
            local_only=False,
        )
        # In this isolated process only, retry ledger renames. No scheduler changes.
        for module in (stream.lift, stream.shallow):
            original = module.write
            locks.callback(setattr, module, "write", original)
            module.write = retry_writer(original)
        return stream.dispatch(
            opt,
            prepared=prepared,
            sampling=records,
            registry=plan / "trajectory_hashes.json",
        )


if __name__ == "__main__":
    raise SystemExit(main())
