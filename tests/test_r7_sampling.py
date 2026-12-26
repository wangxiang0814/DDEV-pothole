"""Offline guards for the preflight. Never request a native solver or contact SSH."""

import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

import pytest
from ddevsim.dynamics_data import verified_delivery as delivery
from ddevsim.scenarios.sampling import expert_for, offset_limit, SPEED_BANDS
from ddevsim.vehicle_profiles.mf52 import make_mf52_tir, TIRE_SHA256
from ddevsim.vehicle_profiles.tandem.study import geometry, tir_variant

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("case", ["left_track", "right_track"])
def test_integer_handoff(case):
    for d in range(1, 41):
        for l, w in [(50, 50), (50, 100), (100, 50), (100, 100)]:
            for sign in (-1, 1):
                y = offset_limit(w) * sign
                assert expert_for(case, [l, w, d, y, 15]) == (
                    "shallow_press" if d <= 9 else "wheel_lift"
                )
                with pytest.raises(ValueError):
                    expert_for(case, [l, w, d, y + sign, 15])
    for invalid in (0, 41, 9.5, True):
        with pytest.raises(ValueError):
            expert_for(case, [50, 50, invalid, 0, 10])


def test_wide_has_no_single_tire_fallback():
    assert expert_for("wide", [80, 180, 6, 0, 12]) == "shallow_press"
    for d in [6, 7, 10, 40]:
        with pytest.raises(ValueError):
            expert_for("wide", [50, 210, d, 0, 12])


def test_hold_plan(monkeypatch):
    monkeypatch.setattr(sys, "path", [str(ROOT / "scripts"), *sys.path])
    import plan_shallow_press_batch as planner

    a, rows = planner.hold_plan("dry", 7, pairs=12, wide_count=1)
    assert (a, rows) == planner.hold_plan("dry", 7, pairs=12, wide_count=1)
    assert len(rows) == 25 and any(r["geometry"][2] == 9 for r in rows)
    for left, right in zip(rows[1:24:2], rows[:24:2]):
        assert left["geometry"] == right["geometry"]
        lo, hi = SPEED_BANDS[left["geometry"][2]]
        assert lo <= left["target_kph"] == right["target_kph"] <= hi
        assert left["controller_revision"] and right["controller_revision"]
    for bad in ([50, 50, 9, 0, 10], [50, 50, 10, 0, 10]):
        with pytest.raises(ValueError):
            planner.hold_job("left_track", "guard", bad, 2.5)


def test_variant_parent_identity():
    par = (ROOT / "evidence/static_fr_ii/model/run_all.par").read_text(
        encoding="latin1"
    )
    tir, _ = make_mf52_tir(par)
    assert tir_variant(tir, "reference") == (tir, TIRE_SHA256)
    for name, k in [("k180", "180000"), ("k260", "260000"), ("d500", "500")]:
        out, digest = tir_variant(tir, name)
        assert digest != TIRE_SHA256 and f" = {k}\n" in out
        assert sum(x != y for x, y in zip(tir.splitlines(), out.splitlines())) == 1
        with pytest.raises(ValueError):
            tir_variant(out, name)
    assert geometry("bands3").strips == 3 and geometry("bands7").strips == 7
    assert geometry("reference").strips == 5


def test_verified_delivery(monkeypatch, tmp_path):
    p = tmp_path / "training.npz"
    p.write_bytes(b"capture")
    digest = delivery.sha256_file(p)
    m = dict(
        episode_id="example",
        expert_strategy="wheel_lift",
        mission_pass=True,
        full_quality_pass=True,
        imitation_trainable=True,
        dynamics_candidate=True,
    )
    meta = tmp_path / "training_batch_metadata.json"
    meta.write_text(json.dumps(m))
    rec = delivery.prepare(tmp_path, "example", digest)
    k = rec[0]
    dest = {}
    sent = []
    monkeypatch.setattr(delivery, "readback", lambda *a, **kw: dest.copy())

    def receive(*a, **kw):
        sent.append(k)
        dest[k] = rec[3]

    monkeypatch.setattr(delivery, "upload", receive)
    assert delivery.deliver([rec], {}) == dest
    assert delivery.deliver([rec], {}) == dest and sent == [k]
    with pytest.raises(ValueError, match="duplicate"):
        delivery.deliver([rec, rec], {})
    dest[k] = "different"
    with pytest.raises(ValueError, match="conflict"):
        delivery.deliver([rec], {})
    dest.clear()
    monkeypatch.setattr(delivery, "upload", lambda *a, **kw: None)
    with pytest.raises(ValueError, match="readback"):
        delivery.deliver([rec], {})
    p.write_bytes(b"bad")
    with pytest.raises(ValueError, match="changed"):
        delivery.prepare(tmp_path, "example", digest)
    meta.write_text(json.dumps(dict(m, mission_pass=False)))
    with pytest.raises(ValueError, match="eligible"):
        delivery.prepare(tmp_path, "example", digest)


def test_server_rehash(tmp_path):
    p = tmp_path / "sample"
    p.mkdir()
    (p / "training.npz").write_bytes(b"test")
    m = dict(
        episode_id="sample", byte_count=4, sha256=hashlib.sha256(b"test").hexdigest()
    )
    (p / "training.json").write_text(json.dumps(m))
    args = [sys.executable, "-c", delivery.READBACK, str(tmp_path)]
    ok = subprocess.run(args, input=b'["sample"]', capture_output=True, check=True)
    assert (
        json.loads(ok.stdout)["sample"]
        == hashlib.sha256(json.dumps(m, sort_keys=True).encode()).hexdigest()
    )
    (p / "training.npz").write_bytes(b"fail")
    assert subprocess.run(args, input=b'["sample"]', capture_output=True).returncode


def test_archive_guard(tmp_path):
    root = tmp_path / "runs"
    folder = root / "shallow_press/right_track/test"
    folder.mkdir(parents=True)
    log = folder / "native_1ms.csv"
    log.write_bytes(b"abc" * 1000)
    raw = folder / "training.npz"
    raw.write_bytes(b"important")
    with pytest.raises(ValueError):
        delivery.archive_logs(folder, tmp_path)
    assert delivery.archive_logs(folder, root) > 0
    assert not log.exists() and raw.read_bytes() == b"important"
    with zipfile.ZipFile(folder / "verified_logs.zip") as z:
        assert z.read(log.name) == b"abc" * 1000
    assert delivery.archive_logs(folder, root) == 0
    log.write_bytes(b"new")
    with pytest.raises(ValueError, match="differs"):
        delivery.archive_logs(folder, root)
    assert log.read_bytes() == b"new"


@pytest.mark.parametrize(
    "side,depth,strategy",
    [
        ("left", 9, "shallow_press"),
        ("right", 10, "wheel_lift"),
        ("left", 10, "wheel_lift"),
        ("right", 6, "shallow_press"),
    ],
)
def test_auto_handoff(side, depth, strategy):
    args = [
        sys.executable,
        "scripts/run_strategy.py",
        "--strategy",
        "auto",
        "--case",
        side + "_track",
        "--depth-m",
        str(depth / 100),
        "--dry-run",
    ]
    r = json.loads(subprocess.check_output(args, cwd=ROOT))
    route = r["scene_route"]
    assert route["selected_strategy"] == strategy
    assert route["geometry"] == [80, 90, depth, 0, 12]
    if strategy == "wheel_lift":
        assert r["lift_scene"]["side"] == side
    else:
        assert r["config"]["crossing_kph"] == SPEED_BANDS[depth][0]
