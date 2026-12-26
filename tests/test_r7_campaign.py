"""R7 offline regression, including failure and resume paths without a solver or SSH."""

from argparse import Namespace
from collections import Counter
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import pytest
from ddevsim.dynamics_data import verified_delivery as delivery
from ddevsim.dynamics_data.lift_upload import RECEIVER


@pytest.fixture
def campaign(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import run_r7_campaign as c
    import r7_design as d

    monkeypatch.setattr(d, "cap", lambda case, g: 6.622 if g[2] == 2 else 8)
    return c, d


def test_campaign_quota(campaign):
    c, d = campaign
    rows = d.design(20261226)
    assert rows == d.design(20261226)
    flat = []
    for part in c.PARTS:
        eps = c.expand(rows, "dry", part)
        assert len(eps) == 512
        assert Counter(r["split"] for r in eps.values()) == dict(
            train=384, validation=64, test=64
        )
        flat += list(eps.values())
    assert len(flat) == 2048 and len({r["group_id"] for r in flat}) == 1136
    assert Counter(r["side"] for r in flat) == dict(left=864, right=864, both=320)
    for kind, expected in [
        ("single", [64, 64, 64, 80, 80, 80, 80, 96, 96]),
        ("wide", [40, 48, 56, 80, 64, 32]),
        (
            "lift",
            [96, 48] + [24] * 14 + [64] * 2 + [32] * 3 + [40] * 4 + [24] * 5 + [40],
        ),
    ]:
        subset = [r for r in flat if r["kind"] == kind]
        counts = Counter(r["geometry"][2] for r in subset)
        assert [v for k, v in sorted(counts.items())] == expected
        for level in counts:
            layer = [r for r in subset if r["geometry"][2] == level]
            assert sum(r["wave"] == 1 for r in layer) * 2 == len(layer)
    for r in flat:
        if r["geometry"][2] != 9:
            continue
        pair = [t for t in flat if t["group_id"] == r["group_id"]]
        assert len(pair) == 4
        assert (
            len(
                {
                    (t["wave"], t["split"], *t["geometry"][:2], *t["geometry"][3:])
                    for t in pair
                }
            )
            == 1
        )
        assert {t["geometry"][2] for t in pair} == {9, 10}
    with pytest.raises(ValueError, match="historical"):
        d.validate(rows, [d.key(rows[0]["geometry"])])
    row = next(t for t in rows if t["geometry"][2] == 10)
    row["wave"] = 3 - row["wave"]
    with pytest.raises(ValueError, match="leakage"):
        d.validate(rows)


def test_registry(campaign, tmp_path):
    c, _ = campaign
    path = tmp_path / "hash.json"

    def register(name, digest):
        c.chunks.record_trajectories(
            path, [(None, None, dict(episode_id=name, trajectory_sha256=digest), None)]
        )

    register("A", "digest")
    register("A", "digest")
    with pytest.raises(ValueError):
        register("B", "digest")
    with pytest.raises(ValueError):
        register("A", "other")


def test_server_frame(tmp_path):
    # Execute the real receiver with a local stdin using a non-persistent fsync
    # stand-in only for Windows directory handles.
    code = (
        RECEIVER.replace(
            "os.open(directory, os.O_RDONLY)", "os.open(os.devnull, os.O_RDONLY)"
        )
        .replace("os.open(root, os.O_RDONLY)", "os.open(os.devnull, os.O_RDONLY)")
        .replace("os.fsync(fd)", "pass")
    )

    def spec(data):
        return dict(sha256=hashlib.sha256(data).hexdigest(), byte_count=len(data))

    meta = dict(episode_id="qa", **spec(b"abc"), actuator_trace=spec(b"xyz"))

    def receiver(payload):
        return subprocess.run(
            [sys.executable, "-c", code, str(tmp_path)],
            input=json.dumps(meta).encode() + b"\n" + payload,
            capture_output=True,
        )

    for bad in [b"abcxy", b"abcXYZ", b"abcxyz0", b"AAaxyz"]:
        assert receiver(bad).returncode and not (tmp_path / "qa").exists()
    assert json.loads(receiver(b"abcxyz").stdout)["status"] == "stored"
    assert (tmp_path / "qa/actuator.npz").read_bytes() == b"xyz"
    cmd = [sys.executable, "-c", delivery.READBACK, str(tmp_path)]
    assert subprocess.run(cmd, input=b'["qa"]', capture_output=True).returncode == 0
    (tmp_path / "qa/actuator.npz").write_bytes(b"bad")
    assert subprocess.run(cmd, input=b'["qa"]', capture_output=True).returncode != 0


@pytest.mark.parametrize("expert", ["shallow_press", "wheel_lift"])
def test_dispatch_resume(campaign, tmp_path, monkeypatch, expert):
    c, _ = campaign
    chunks = c.chunks
    monkeypatch.setattr(chunks, "ROOT", tmp_path)
    monkeypatch.setattr(chunks.shutil, "disk_usage", lambda _: Namespace(free=10**12))
    args = Namespace(
        batch_id="offline",
        chunk_size=2,
        reserve_gb=1,
        execute=True,
        workers=1,
        local_only=False,
        sync_only=False,
        archive_logs=True,
        keep=[],
        remote_dir="/qa",
        remote_python="python3",
        ssh_host="stub",
    )
    batch = tmp_path / "runs/_batches/offline"
    jobs = [
        (str(i), tmp_path / "runs" / expert / "demo" / str(i), [], {}) for i in range(4)
    ]
    calls = []

    def capture(subset, identity, *rest):
        p = batch / "training_batch.json"
        rec = c.read(p) if p.exists() else dict(identity=identity, episodes={})
        for eid, folder, *_ in subset:
            calls.append(eid)
            folder.mkdir(parents=True)
            (folder / "training.npz").write_bytes(eid.encode())
            (folder / "actuator.npz").write_bytes(b"diag")
            (folder / "native_1ms.csv").write_bytes(b"log" * 1000)
            c.write(
                folder / "training_batch_metadata.json",
                dict(
                    episode_id=eid,
                    expert_strategy=expert,
                    samples=2,
                    mission_pass=True,
                    full_quality_pass=True,
                    imitation_trainable=True,
                    dynamics_candidate=True,
                ),
            )
            rec["episodes"][eid] = dict(
                local=str(folder),
                imitation_trainable=True,
                local_sha256=c.sha256_file(folder / "training.npz"),
                actuator_sha256=c.sha256_file(folder / "actuator.npz"),
            )
        c.write(p, rec)
        return 0

    monkeypatch.setattr(chunks.shallow, "execute", capture)
    monkeypatch.setattr(chunks.lift, "collect", lambda a, j, i, *rest: capture(j, i))
    monkeypatch.setattr(
        delivery, "audit_capture", lambda p, m: m["episode_id"] + "traj"
    )
    received = {}
    monkeypatch.setattr(
        delivery,
        "readback",
        lambda keys, **kw: {k: received[k] for k in keys if k in received},
    )

    def send(data, meta, **kw):
        header = dict(
            delivery.remote_metadata(meta),
            sha256=c.sha256_file(data),
            byte_count=data.stat().st_size,
        )
        k = header["episode_id"]
        if received and not getattr(send, "enabled", False):
            raise RuntimeError("network down")
        assert k not in received
        received[k] = hashlib.sha256(
            json.dumps(header, sort_keys=True).encode()
        ).hexdigest()

    monkeypatch.setattr(delivery, "upload", send)

    def go():
        return chunks.dispatch(
            args,
            prepared=(expert, jobs, {"name": "fixture"}, None),
            sampling={k: dict(split="train") for k, *_ in jobs},
            registry=tmp_path / "registry.json",
        )

    with pytest.raises(RuntimeError, match="network"):
        go()
    assert (jobs[1][1] / "native_1ms.csv").exists()
    send.enabled = True
    args.sync_only = True
    assert go() == 1 and calls == ["0", "1"]
    args.sync_only = False
    assert go() == 0 and calls == ["0", "1", "2", "3"] and len(received) == 4
    assert (jobs[0][1] / "native_1ms.csv").exists()
    assert (jobs[1][1] / "verified_logs.zip").exists()
    assert not (jobs[1][1] / "native_1ms.csv").exists()
    assert go() == 0 and len(calls) == 4
    (jobs[1][1] / "actuator.npz").write_bytes(b"changed")
    with pytest.raises(ValueError, match="actuator"):
        go()
