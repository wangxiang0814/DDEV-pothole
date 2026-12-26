"""Isolated queue tests. No SSH or native solver."""

from argparse import Namespace
from pathlib import Path
from threading import Event
import hashlib
import json
import pytest


@pytest.fixture
def stream(monkeypatch):
    import sys

    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import run_r7_stream

    return run_r7_stream


def fixture(stream, root, monkeypatch):
    jobs = []
    proofs = []
    state = {"verified": {}}
    monkeypatch.setattr(
        stream.shutil, "disk_usage", lambda _: Namespace(free=40 * 10**9)
    )
    for i in range(3):
        k = f"lift_v5_test_{i}"
        folder = root / k
        folder.mkdir()
        jobs.append((k, folder, [], None))

        def spec(file):
            p = folder / file
            p.write_bytes(k.encode())
            return {"sha256": stream.sha256_file(p), "byte_count": len(k)}

        m = dict(
            episode_id=k,
            expert_strategy="wheel_lift",
            samples=50,
            trajectory_sha256=k,
            actuator_trace=spec("actuator.npz"),
            acceptance_files={n: spec(n) for n in ("result.json", "run_manifest.json")},
        )
        stream.shallow.write(folder / "training_batch_metadata.json", m)
        h = dict(m, **spec("training.npz"))
        proof = hashlib.sha256(json.dumps(h, sort_keys=True).encode()).hexdigest()
        proofs.append([(k, folder / "training.npz", m, proof)])
    args = Namespace(
        upload_groups=2,
        upload_workers=2,
        buffer_groups=3,
        chunk_size=4,
        retries=0,
        reserve_gb=20,
        keep=[],
    )
    return stream.DeliveryLane(root, args, jobs, {}, state), proofs, state


def test_pipeline_order_and_backpressure(stream, monkeypatch, tmp_path):
    lane, proofs, state = fixture(stream, tmp_path, monkeypatch)
    archived = []
    second = Event()
    release = Event()

    def transfer(group, *args):
        if group == proofs[0]:
            assert release.wait(5)
        if group == proofs[1]:
            second.set()
        return {k: h for k, _, _, h in group}

    monkeypatch.setattr(stream, "transfer", transfer)
    monkeypatch.setattr(
        stream, "archive_logs", lambda path, root: archived.append(path.name) or 0
    )
    with lane:
        for group in proofs:
            lane.admit()
            lane.submit(group, True)
        assert second.wait(4) and not state["verified"] and not archived
        assert len(lane.pending) == 3
        release.set()
        lane.admit()
    cache = stream.shallow.read(tmp_path / "delivery.json")["verified"]
    assert list(cache) == [p[0][0] for p in proofs]
    assert archived == list(cache)[1:]
    monkeypatch.setattr(
        stream.shutil, "disk_usage", lambda _: Namespace(free=21 * 10**9)
    )
    with pytest.raises(RuntimeError, match="disk reserve"):
        lane.admit()


@pytest.mark.parametrize("error", ["network", "proof", "file"])
def test_failed_group_blocks_receipt_and_archive(error, stream, monkeypatch, tmp_path):
    lane, proofs, state = fixture(stream, tmp_path, monkeypatch)

    def transfer(group, *args):
        if group == proofs[0]:
            if error == "network":
                raise RuntimeError("offline")
            if error == "proof":
                return {}
            group[0][1].with_name("result.json").write_bytes(b"changed")
        return {k: h for k, _, _, h in group}

    monkeypatch.setattr(stream, "transfer", transfer)
    monkeypatch.setattr(
        stream, "archive_logs", lambda *a: pytest.fail("archive of unverified records")
    )
    with pytest.raises((RuntimeError, ValueError)):
        with lane:
            for group in proofs:
                lane.submit(group, True)
    assert not state["verified"] and not (tmp_path / "delivery.json").exists()


def test_resume_skips_verified_and_does_not_resolve_prefetch(
    stream, tmp_path, monkeypatch
):
    rt = stream.c.r7_runtime
    monkeypatch.setattr(stream, "ROOT", tmp_path)
    batch = tmp_path / "runs/_batches/test_p1"
    batch.mkdir(parents=True)
    lane, all_proofs, state = fixture(stream, tmp_path, monkeypatch)
    lane.io.shutdown()
    lane.publisher.shutdown()
    jobs = lane.jobs
    pre, existing, absent = [job[0] for job in jobs]
    fake = jobs[-1][1]
    assert fake.resolve().parent == tmp_path.resolve()
    for f in fake.iterdir():
        f.unlink()
    fake.rmdir()
    args = Namespace(
        execute=True,
        batch_id="test_p1",
        campaign="test",
        remote_dir="/raw",
        ssh_host="host",
        remote_python="python3",
        sync_only=False,
        local_only=False,
        pipeline=True,
        workers=2,
        chunk_size=1,
        buffer_groups=2,
        upload_groups=2,
        upload_workers=2,
        retries=0,
        keep=[],
        reserve_gb=1,
    )
    identity = {"frozen": 1}
    state.update(
        identity=identity,
        destination=dict(host="host", remote_dir="/raw", remote_python="python3"),
    )
    state["verified"][pre] = dict(proof=all_proofs[0][0][3])
    stream.shallow.write(batch / "delivery.json", state)
    stream.shallow.write(
        batch / "training_batch.json",
        dict(identity=identity, episodes={pre: dict(imitation_trainable=True)}),
    )
    resolved = []
    sent = []

    def solve(job, *a):
        assert job[0] == absent
        resolved.append(job[0])
        q = job[1]
        q.mkdir()
        for f in ("training.npz", "actuator.npz", "result.json", "run_manifest.json"):
            (q / f).write_bytes(job[0].encode())
        return 1.2

    def qualify(pending, *a):
        ledger = stream.shallow.read(batch / "training_batch.json")
        for k, q, *_ in pending:
            assert k != pre and q.is_dir()
            ledger["episodes"][k] = dict(
                imitation_trainable=True,
                local=str(q),
                local_sha256="test",
                actuator_sha256="test",
            )
        stream.shallow.write(batch / "training_batch.json", ledger)
        return 0

    def send(proofs, *a):
        sent.append(proofs[0][0])
        return {k: h for k, _, _, h in proofs}

    monkeypatch.setattr(rt, "run_one", solve)
    monkeypatch.setattr(stream, "verify_prior", lambda *a: None)
    monkeypatch.setattr(stream, "transfer", send)
    monkeypatch.setattr(stream, "archive_logs", lambda *a: 0)
    monkeypatch.setattr(stream.shallow, "execute", qualify)
    monkeypatch.setattr(
        stream,
        "prepare",
        lambda q, k, *a, **kw: next(p[0] for p in all_proofs if p[0][0] == k),
    )
    row = dict(geometry=[80, 90, 9, 12, 12], target_kph=0.75, side="left")

    def go():
        return stream.dispatch(
            args,
            prepared=("shallow_press", jobs, identity, None),
            sampling={k: row for k, *_ in jobs},
            registry=tmp_path / "registry.json",
        )

    assert go() == go() == 0
    assert resolved == [absent] and sorted(sent) == sorted([existing, absent])
    assert len(stream.shallow.read(batch / "delivery.json")["verified"]) == 3


def test_offline_gate_preserves_evidence_and_delays_transfer(
    stream, tmp_path, monkeypatch
):
    lane, groups, state = fixture(stream, tmp_path, monkeypatch)
    started, release, transfer_started = Event(), Event(), Event()
    calls = []

    def readback(previous, **dest):
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("ssh: Connection timed out")
        started.set()
        assert release.wait(5)
        return previous

    def send(proofs, *a):
        transfer_started.set()
        return {k: p for k, _, _, p in proofs}

    monkeypatch.setattr(stream, "readback", readback)
    monkeypatch.setattr(stream.time, "sleep", lambda n: None)
    monkeypatch.setattr(stream, "transfer", send)
    monkeypatch.setattr(stream, "archive_logs", lambda *a: 0)
    with lane:
        lane.defer_remote({"prior": "digest"})
        assert started.wait(3)
        lane.submit(groups[0], True)
        try:
            assert not transfer_started.wait(0.15)
            assert not state["verified"]
        finally:
            release.set()
    assert transfer_started.is_set() and len(state["verified"]) == 1 and len(calls) == 2


def test_remote_conflict_cannot_pass_as_network_error(stream, tmp_path, monkeypatch):
    lane, groups, state = fixture(stream, tmp_path, monkeypatch)
    monkeypatch.setattr(stream, "readback", lambda *a, **kw: {"prior": "changed"})
    monkeypatch.setattr(
        stream, "transfer", lambda *a: pytest.fail("upload must be blocked")
    )
    with pytest.raises(ValueError, match="prior server proof mismatch"):
        with lane:
            lane.defer_remote({"prior": "digest"})
            lane.submit(groups[0], True)
    assert not state["verified"]
