"""Isolated QA and Windows journal regression tests. No solver or SSH."""

from pathlib import Path
import sys
import json
import zipfile
import pytest


@pytest.fixture
def api(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import check_r7_local, r7_delivery_guard, watch_r7_delivery

    return check_r7_local, r7_delivery_guard, watch_r7_delivery


def dump(path, value):
    path.write_text(json.dumps(value), encoding="utf8")


def test_audit_stable_and_strict(tmp_path, monkeypatch, api):
    qa, _, _ = api
    monkeypatch.setattr(qa, "ROOT", tmp_path)
    monkeypatch.setattr(qa, "D", tmp_path / "scratch")
    original = tmp_path / "runs/wheel_lift/seed_repeat/episode"
    original.mkdir(parents=True)
    result = []
    for tag in ("qa_a", "qa_b"):
        snap = qa.D / tag / "episode"
        snap.mkdir(parents=True)
        meta = snap / "training_batch_metadata.json"
        dump(snap / "run_manifest.json", {"run_id": "episode"})
        dump(
            meta,
            dict(
                episode_id="episode",
                physical_audit=dict(run=str(snap), physical_pass=False),
            ),
        )
        qa.bind_lift_source(snap, original)
        result.append(qa.read(meta))
        assert result[-1]["physical_audit"] == dict(
            run=str(original), physical_pass=False
        )
        with pytest.raises(ValueError):
            qa.bind_lift_source(snap, original)
    assert result[0] == result[1] and not list(original.iterdir())
    with pytest.raises(ValueError):
        qa.bind_lift_source(original, original)


def test_archive_csv_only(api, tmp_path):
    qa, _, _ = api
    out = tmp_path / "out"
    out.mkdir()
    with zipfile.ZipFile(tmp_path / "verified_logs.zip", "w") as z:
        z.writestr("native_5ms.csv", b"abc")
        z.writestr("result.json", b"no")
    qa.copy_input(tmp_path, out, "native_5ms.csv")
    assert (out / "native_5ms.csv").read_bytes() == b"abc"
    with pytest.raises(FileNotFoundError):
        qa.copy_input(tmp_path, out, "result.json")


def test_guard_blocks_partial_and_disables_launch(api, tmp_path):
    _, guard, _ = api
    args = ("wheel_lift", [(tmp_path.name, tmp_path, ["run.exe"], "right")], {}, None)
    with pytest.raises(ValueError):
        guard.completed_only(args)
    for name in (
        "training.json",
        "training.npz",
        "actuator.npz",
        "result.json",
        "run_manifest.json",
    ):
        dump(tmp_path / name, dict(run_status="COMPLETED"))
    assert guard.completed_only(args)[1][0][2] == []
    dump(tmp_path / "run_manifest.json", dict(run_status="RUNNING"))
    with pytest.raises(ValueError):
        guard.completed_only(args)


def test_timestamp_recovery_rejects_any_other_change(api, tmp_path):
    _, guard, watch = api
    curr = tmp_path / "training_batch.json"
    temp = curr.with_suffix(".tmp")
    dump(curr, {"episodes": {"x": {"physical_pass": False}}})
    obj = {
        "episodes": {
            "x": {"physical_pass": True, "updated_utc": "2026-12-27T09:44:50+00:00"}
        }
    }
    dump(temp, obj)
    with pytest.raises(ValueError):
        guard.finish_timestamp(tmp_path, "x")
    assert not watch.load(curr)["episodes"]["x"]["physical_pass"]
    obj["episodes"]["x"]["physical_pass"] = False
    dump(temp, obj)
    guard.finish_timestamp(tmp_path, "x")
    assert watch.load(curr) == obj


def test_only_retries_exact_atomic_rename(api, tmp_path):
    _, guard, watch = api
    path = tmp_path / "training_batch.json"
    temp = path.with_suffix(".tmp")

    def conflict(p, data):
        exc = PermissionError("sharing")
        exc.filename, exc.filename2, exc.winerror = str(temp), str(p), 32
        raise exc

    dump(temp, {"pass": False})
    with pytest.raises(ValueError):
        guard.retry_writer(conflict)(path, {"pass": True})
    guard.retry_writer(conflict)(path, {"pass": False})
    assert watch.load(path) == {"pass": False}


def test_watch_warns_on_stall_but_not_ineligible(api, tmp_path):
    _, _, watch = api
    curr = tmp_path / "training_batch.json"
    dump(
        curr,
        dict(episodes={str(i): dict(imitation_trainable=i == 0) for i in range(512)}),
    )
    now = curr.stat().st_mtime + 650
    assert watch.partition(tmp_path, now, 600)["first_pending"] == "0"
    assert watch.partition(tmp_path, now, 600)["warnings"]
    dump(tmp_path / "delivery.json", dict(verified={"0": {}}))
    assert not watch.partition(tmp_path, now, 600)["warnings"]


@pytest.mark.skipif(sys.platform != "win32", reason="Windows delete sharing")
def test_real_windows_sharing_conflict(tmp_path, api, monkeypatch):
    qa, guard, watch = api
    path = tmp_path / "training_batch.json"
    qa.lift.write(path, {"episodes": {}})
    target = {"episodes": {"id": {"updated_utc": "2026-12-27T09:44:50+00:00"}}}
    with path.open("rb") as reader:
        with pytest.raises(PermissionError):
            qa.lift.write(path, target)
        assert watch.load(path.with_suffix(".tmp")) == target
        assert watch.load(path) == {"episodes": {}}
        monkeypatch.setattr(guard.time, "sleep", lambda _: reader.close())
        guard.retry_writer(qa.lift.write)(path, target)
    assert watch.load(path) == target and not path.with_suffix(".tmp").exists()
