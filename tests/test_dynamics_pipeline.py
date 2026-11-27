import hashlib
import io
import json
from pathlib import Path
import sys

import numpy as np
import pytest

from ddevsim.dynamics_data.collector import EpisodeBuffer
from ddevsim.dynamics_data.expert_capture import ExpertCapture, prune_native_output
from ddevsim.dynamics_data.schema import action_to_si

def test_transition_buffer_preserves_pre_action_post_alignment():
    buffer = EpisodeBuffer(2, max_samples=1)
    buffer.append(0., .0005, (1., 2.), (0.,) * 8 + (180.,), (3., 4.))
    arrays = buffer.arrays()
    assert arrays["state_before_native"].tolist() == [[1., 2.]]
    assert arrays["state_after_native"].tolist() == [[3., 4.]]
    assert arrays["actions_commanded_si"][0, 8] == pytest.approx(np.pi)
    with pytest.raises(BufferError):
        buffer.append(.0005, .001, (1., 2.), (0.,) * 9, (3., 4.))


def test_receiver_atomic_store_and_duplicate(tmp_path):
    try:
        import h5py  # noqa: F401
    except Exception:
        pytest.skip("local h5py/Numpy ABI incompatible; Ubuntu receiver is exercised remotely")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "server" / "ddev_dynamics"))
    from receive_episode import receive
    arrays = dict(t0_s=np.array([0., .01]), t1_s=np.array([.0005, .0105]),
                  state_before_native=np.ones((2, 2)),
                  state_after_native=np.ones((2, 2)) * 2,
                  actions_commanded_si=np.zeros((2, 9)))
    payload = io.BytesIO()
    np.savez_compressed(payload, **arrays)
    data = payload.getvalue()
    meta = dict(episode_id="test_01", byte_count=len(data),
                sha256=hashlib.sha256(data).hexdigest(),
                channels={"schema_version": 1, "export_names": ["a", "b"],
                          "export_units_native": ["N", "N"]})
    wire = json.dumps(meta).encode() + b"\n" + data
    result = receive(io.BytesIO(wire), tmp_path)
    assert result["status"] == "stored"
    assert result["samples"] == 2
    assert receive(io.BytesIO(wire), tmp_path)["status"] == "duplicate"
    assert list(tmp_path.rglob("*.part")) == []
    wrong = dict(meta, sha256="0" * 64)
    with pytest.raises(ValueError, match="SHA256"):
        receive(io.BytesIO(json.dumps(wrong).encode() + b"\n" + data), tmp_path)


def test_expert_capture_uses_bounded_ram_and_structured_assessment_log():
    imports = ("IMP_MYUSM_L1", "IMP_MYUSM_R1", "IMP_MYUSM_L2", "IMP_MYUSM_R2",
               "IMP_FS_L1", "IMP_FS_R1", "IMP_FS_L2", "IMP_FS_R2", "IMP_STEER_SW")
    capture = ExpertCapture(imports, ("Vx",), native_log_period_s=.001,
                            max_duration_s=.02, keep_assessment_log=True)
    for i in range(11):
        capture.on_transition(i * .001, i * .001 + .0005, (1.,), (0.,) * 9, (2.,))
        capture.on_log(i * .001 + .0005, (0.,) * 9, (2.,))
    assert len(capture.buffer.rows) == 2
    values = capture.structured_log()
    assert values.dtype.names == ("time_s",) + tuple("imp_" + n for n in imports) + ("exp_Vx",)
    assert values["exp_Vx"].tolist() == [2.] * 11


def test_capture_prunes_only_its_native_output(tmp_path):
    output = tmp_path / "model" / "output"
    output.mkdir(parents=True)
    (output / "history.vs").write_bytes(b"native")
    (tmp_path / "result.json").write_text("{}")
    assert prune_native_output(tmp_path) == 1
    assert not (output / "history.vs").exists()
    assert (tmp_path / "result.json").exists()
