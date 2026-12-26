"""Substep collection must be passive and evidence must survive SSH transport."""

import hashlib
import json
import subprocess
import sys
import numpy as np
import pytest

from ddevsim.vehicle_profiles import engineering as eng
from ddevsim.dynamics_data.request_trace import RecordingEngineering, validate_requests
from ddevsim.dynamics_data.lift_upload import RECEIVER
from ddevsim.dynamics_data.verified_delivery import READBACK


@pytest.mark.parametrize("tail", [0, 1, 39])
def test_passive_tap(monkeypatch, tmp_path, tail):
    monkeypatch.setattr(eng, "fingerprint", lambda *a: "fixture")
    monkeypatch.setattr(eng, "verify_dynamic_plant", lambda *a: {})
    names = [
        p + w
        for p in ("AVy_", "Jnc_", "JncR_", "CmpS_", "Fs_")
        for w in ("L1", "R1", "L2", "R2")
    ]
    model = tmp_path / "model"
    model.mkdir()
    (model / "run_all.par").write_text("DELFT_TYRE_DATA trial\n" * 4)
    values = np.random.default_rng(37).normal(size=(80 + tail, 9)) * np.array(
        [500.0] * 4 + [18000.0] * 4 + [1.0]
    )
    source = iter(values)
    observe = RecordingEngineering(lambda *args: next(source), names, model, "e1")
    ref_values = iter(values)
    reference = eng.Engineering(lambda *args: next(ref_values), names, model, "e1")
    for i in range(len(values)):
        args = (0.0005 * (i + 1), [0.0] * 20)
        assert observe(*args) == reference(*args)
    observe.finish()
    with np.load(tmp_path / "actuator.npz", allow_pickle=False) as z:
        validate_requests(z, 2, tail)
        np.testing.assert_array_equal(
            z["request_substeps_native"], values[:80].reshape(2, 40, 9)
        )
        np.testing.assert_array_equal(z["request_tail_native"], values[80:])
        data = dict(z)
    with pytest.raises(ValueError):
        validate_requests(data, 2, (tail + 1) % 40)
    data["request_substeps_native"][1, 0, 1] += 1
    with pytest.raises(ValueError):
        validate_requests(data, 2, tail)
    data["request_substeps_native"][0, 15, 1] = np.nan
    with pytest.raises(ValueError):
        validate_requests(data, 2, tail)


@pytest.mark.parametrize(
    "corrupt", ["run_manifest.json", "result.json", "actuator.npz"]
)
def test_atomic_five_files(tmp_path, corrupt):
    def spec(b):
        return dict(byte_count=len(b), sha256=hashlib.sha256(b).hexdigest())

    docs = {
        "result.json": b'{"status":"PASS"}',
        "run_manifest.json": b'{"run_status":"COMPLETED"}',
    }
    header = dict(
        episode_id="pilot",
        **spec(b"data"),
        actuator_trace=spec(b"trace"),
        acceptance_files={k: spec(v) for k, v in docs.items()},
    )
    payload = (
        json.dumps(header).encode() + b"\n" + b"datatrace" + b"".join(docs.values())
    )

    def run(script, b):
        # Windows cannot open directory descriptors for the Linux fsync calls.
        if sys.platform == "win32" and script == RECEIVER:
            script = script.replace(
                "fd = os.open(directory, os.O_RDONLY)",
                "fd = os.open(staging/'training.json', os.O_RDWR)",
            ).replace(
                "fd = os.open(root, os.O_RDONLY)",
                "fd = os.open(target/'training.json', os.O_RDWR)",
            )
        return subprocess.run(
            [sys.executable, "-c", script, str(tmp_path)], input=b, capture_output=True
        )

    assert run(RECEIVER, payload[:-1]).returncode != 0
    assert not (tmp_path / "pilot").exists()
    for status in ("stored", "duplicate"):
        ack = run(RECEIVER, payload)
        assert ack.returncode == 0, ack.stderr
        assert json.loads(ack.stdout)["status"] == status
    assert run(READBACK, b'["pilot"]').returncode == 0
    (tmp_path / "pilot" / corrupt).write_bytes(b"changed")
    assert run(READBACK, b'["pilot"]').returncode != 0
    assert run(RECEIVER, payload).returncode != 0
