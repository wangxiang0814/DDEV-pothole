"""Read-only R7 delivery watchdog. Never take a dispatch lock or mutate a ledger."""

import argparse
import json
import os
import time
import sys
from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / "runs/_checks/r7_full"
BATCHES = ROOT / "runs/_batches"


def shared_bytes(path):
    """Allow a Windows writer to atomically replace a snapshot during a read."""
    if os.name != "nt":
        return path.read_bytes()
    import ctypes
    from ctypes import wintypes as w
    import msvcrt

    create = ctypes.WinDLL("kernel32", use_last_error=True).CreateFileW
    create.argtypes = (
        w.LPCWSTR,
        w.DWORD,
        w.DWORD,
        w.LPVOID,
        w.DWORD,
        w.DWORD,
        w.HANDLE,
    )
    create.restype = w.HANDLE
    h = create(str(path), 0x80000000, 1 | 2 | 4, None, 3, 0, None)
    if h == w.HANDLE(-1).value:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        fd = msvcrt.open_osfhandle(h, os.O_RDONLY | os.O_BINARY)
    except BaseException:
        ctypes.windll.kernel32.CloseHandle(w.HANDLE(h))
        raise
    with os.fdopen(fd, "rb") as f:
        return f.read()


def load(path):
    try:
        return json.loads(shared_bytes(path))
    except FileNotFoundError:
        return {}


def partition(folder, now, timeout):
    ack = load(folder / "delivery.json").get("verified", {})
    rows = load(folder / "training_batch.json").get("episodes", {})
    qualified = {
        k
        for k, row in rows.items()
        if row.get("imitation_trainable") and not row.get("error")
    }
    pending = [k for k in rows if k in qualified and k not in ack]
    warnings = []
    if not ack.keys() <= qualified:
        warnings.append("receipt without eligible registration")
    journal = folder / "stream_times.jsonl"
    event = {}
    if journal.exists():
        data = shared_bytes(journal)
        for line in reversed(data.split(b"\n")[:-1]):
            if line:
                event = json.loads(line)
                break
    unresolved = bool(pending) or (bool(rows or event) and len(rows) < 512)
    age = None
    if unresolved:
        modified = max(
            [event.get("time", 0)]
            + [
                p.stat().st_mtime
                for p in (folder / "training_batch.json", folder / "delivery.json")
                if p.exists()
            ]
        )
        age = int(now - modified)
        if age >= timeout:
            warnings.append("no registration or delivery progress")
    for name in ("training_batch.tmp", "training_batch.json.tmp", "delivery.json.tmp"):
        try:
            if now - (folder / name).stat().st_mtime > 60:
                warnings.append("uncommitted " + name)
        except FileNotFoundError:
            pass
    if not rows and not event and (folder / "delivery.json").exists():
        # Offline-first owners defer registration until the last native pair is done.
        # An empty prefetch queue alone says nothing about qualification.
        if len(list(folder.glob("*.launcher.log"))) == 512:
            latest = max(f.stat().st_mtime for f in folder.glob("*.launcher.log"))
            if now - latest >= timeout:
                warnings.append(
                    "all launchers present; check native completion and dispatch"
                )
    return dict(
        registered=len(rows),
        qualified=len(qualified),
        verified=len(ack),
        pending=len(pending),
        first_pending=next(iter(pending), None),
        stage=event.get("event"),
        group=event.get("group"),
        idle_s=age,
        warnings=warnings,
    )


def inspect(timeout, errors):
    now = time.time()
    owner = load(LOG / "status.json")
    parts = {
        part: partition(BATCHES / ("r7_2048_" + part), now, timeout)
        for part in ("p1", "l1", "p2", "l2")
    }
    warnings = [
        part + " " + msg for part, item in parts.items() for msg in item["warnings"]
    ]
    for f in errors:
        if f.exists() and f.stat().st_size:
            warnings.append(
                f.name
                + " "
                + shared_bytes(f).decode("utf8", errors="replace").strip()[-240:]
            )
    if owner.get("phase") == "needs_review":
        warnings.append("owner requested review")
    qa = LOG / "independent_qa"
    last = max((f.stat().st_mtime for f in qa.glob("r7_2048_*.json")), default=0)
    if owner.get("phase") == "collecting" and now - last >= timeout:
        warnings.append("no recent independent QA result; check backlog")
    return dict(
        at=datetime.now().isoformat(timespec="seconds"),
        phase=owner.get("phase"),
        native_part=owner.get("part"),
        parts=parts,
        warnings=warnings,
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--follow", action="store_true")
    ap.add_argument("--timeout", type=int, default=600)
    ap.add_argument("--errors", nargs="*", type=Path, default=[])
    opt = ap.parse_args()
    last = None
    while True:
        try:
            state = inspect(opt.timeout, opt.errors)
            print(json.dumps(state), flush=True)
            if state["warnings"] and state["warnings"] != last:
                print(
                    state["at"], "ALERT", state["warnings"], file=sys.stderr, flush=True
                )
            last = state["warnings"]
            if not opt.follow or state["phase"] in (
                "complete",
                "review_exceptions",
                "paused",
                "needs_review",
            ):
                return int(bool(last))
        except (OSError, ValueError) as exc:
            if not opt.follow:
                raise
            print(datetime.now(), "snapshot error", exc, file=sys.stderr, flush=True)
        time.sleep(30)


if __name__ == "__main__":
    raise SystemExit(main())
