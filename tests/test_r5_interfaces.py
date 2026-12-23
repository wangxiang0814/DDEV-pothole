"""Local-only contract tests for the frozen R5 validation and upload path."""

import hashlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from ddevsim.dynamics_data import lift_upload as client


def test_independent_plan(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import verify_r5_random as check

    rows = check.design(check.SEED)
    assert rows == check.design(check.SEED)
    assert len({check.scene_key(side, row) for _, side, row in rows}) == len(rows) == 16
    assert len({tuple(row) for _, _, row in rows}) == 16
    assert [side for _, side, _ in rows[::2]] == ["right", "left"] * 4
    assert [side for _, side, _ in rows[1::2]] == [
        "left_track",
        "wide",
        "right_track",
        "wide",
    ] * 2


@pytest.mark.parametrize(
    "expert,prefix",
    [("wheel_lift", "lift_v"), ("shallow_press", "shallow_mf52_prod_v2_")],
)
def test_remote_discovery_and_resume(monkeypatch, tmp_path, expert, prefix):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import collect_shallow_press_batch as shallow
    import collect_wheel_lift_batch as deep

    local = {"episode_id": "experiment_01", "expert_strategy": expert}
    remote = client.remote_metadata(local)
    eid = remote["episode_id"]
    assert remote["local_episode_id"] == local["episode_id"] == "experiment_01"
    assert eid.startswith(prefix)
    assert client.remote_metadata(remote) == remote
    assert client.remote_episode_id(prefix + "old", expert) == prefix + "old"
    long_ids = {client.remote_episode_id("a" * 95 + x, expert) for x in "12"}
    assert len(long_ids) == 2 and all(len(x) <= 96 for x in long_ids)
    with pytest.raises(ValueError):
        client.remote_episode_id("../error", expert)
    data = tmp_path / "training.npz"
    data.write_bytes(b"fixture")
    digest = hashlib.sha256(data.read_bytes()).hexdigest()
    receipt = dict(episode_id=eid, sha256=digest, status="duplicate")

    def send(argv, input, **kwargs):
        header, payload = input.split(b"\n", 1)
        assert json.loads(header) == dict(
            remote, sha256=digest, byte_count=len(payload)
        )
        assert payload == data.read_bytes()
        return SimpleNamespace(returncode=0, stdout=json.dumps(receipt).encode())

    monkeypatch.setattr(client.subprocess, "run", send)
    args = SimpleNamespace(ssh_host="test", remote_dir="/remote")
    destination = [args.ssh_host, args.remote_dir]

    def send_data():
        return client.upload(
            data,
            local,
            host=args.ssh_host,
            remote_dir=args.remote_dir,
            remote_python="python3",
        )

    assert send_data() == receipt

    def valid():
        entry = dict(
            remote_episode_id=eid,
            local_sha256=digest,
            uploaded_to=destination,
            ack=receipt,
        )
        if expert == "wheel_lift":
            return deep.has_receipt(entry, local["episode_id"], destination)
        return shallow.has_receipt(entry, args)

    assert valid()
    for key, bad in (
        ("episode_id", "experiment_01"),
        ("sha256", "wrong"),
        ("status", "error"),
    ):
        previous = receipt[key]
        receipt[key] = bad
        assert not valid()
        with pytest.raises(RuntimeError, match="acknowledgement"):
            send_data()
        receipt[key] = previous


def test_speed_audit_uses_active_reference_and_window(monkeypatch, tmp_path):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    from verify_r5_random import tracking

    (tmp_path / "native_1ms.csv").write_text(
        "time_s,exp_Vx,exp_X_L1,exp_X_R1,exp_X_L2,exp_X_R2\n"
        "3,9,8,8,6,6\n3.01,3.6,10,10,8,8\n3.02,1.8,11,11,9,9\n3.03,0,15,15,13,13\n"
    )
    path = tmp_path / "control_diagnostics.json"
    rows = [
        dict(time_s=t, speed_reference_m_s=v)
        for t, v in [(3.0, 1.0), (3.02, 0.5), (3.04, 0.0)]
    ]
    path.write_text(json.dumps(rows))
    result = dict(
        scene=dict(start_station_m=10, length_m=1),
        config=dict(settle_s=3, crossing_kph=9),
        metrics=dict(
            crossing_mean_kph=2.7,
            crossing_speed_std_kph=0.9,
            az_rms_m_s2=1,
            longest_contact_loss_s=[0] * 4,
            roll_peak_deg=1,
            pitch_peak_deg=1,
            wheel_load_peak_ratio_to_static=[1] * 4,
        ),
        exit_progress=[dict(longest_pause_s=0)],
    )
    values = tracking(tmp_path, result)
    assert values["ref_mean_kph"] == pytest.approx(2.7)
    assert values["tracking_mae_kph"] == 0
    path.write_text(json.dumps(rows[:1]))
    with pytest.raises(ValueError, match="incomplete"):
        tracking(tmp_path, result)
