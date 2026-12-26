"""Offline native/admission checks. Never start a TruckSim instance."""

from argparse import Namespace
from pathlib import Path
from threading import Event, Thread
import pytest


@pytest.fixture
def stream(monkeypatch):
    import sys

    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import run_r7_stream

    assert (
        Path(run_r7_stream.__file__).resolve().parent
        == Path(__file__).resolve().parents[1] / "scripts"
    )
    return run_r7_stream


def markers(path, prefix="shallow_preview", complete=True):
    folder = path / "model/output"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / (prefix + "_end.par")).write_bytes(b"X" * 80 + b"\r\nEND\r\n")
    (folder / (prefix + "_log.txt")).write_bytes(
        b"Run stopped at t = 50.0\n"
        + (b"Computational time ratio: 1.2\n" if complete else b"")
    )


@pytest.mark.parametrize("prefix", ["shallow_preview", "contact_mpc_stationary_probe"])
def test_need_final_native_outputs(stream, tmp_path, prefix):
    markers(tmp_path, prefix, False)
    assert not stream.native_stopped(tmp_path)
    markers(tmp_path, prefix)
    assert stream.native_stopped(tmp_path)
    (tmp_path / "model/output" / (prefix + "_end.par")).write_bytes(b"END")
    assert not stream.native_stopped(tmp_path)


def test_early_reuse_never_publishes_partial_or_starts_three(
    stream, tmp_path, monkeypatch
):
    starts = [Event() for i in range(6)]
    pack = Event()
    begin = Event()
    done = Event()
    jobs = [(str(i), tmp_path / str(i), [], None) for i in range(6)]
    records = {
        k: dict(geometry=[50, 60, 7, 1, 10], side="left", target_kph=3)
        for k, *_ in jobs
    }

    def fake(job, *args):
        i = int(job[0])
        starts[i].set()
        if i < 2:
            assert begin.wait(6)
        markers(job[1])
        assert pack.wait(8)
        return 7

    monkeypatch.setattr(stream.c.r7_runtime, "run_one", fake)
    args = Namespace(
        workers=2, campaign="test", reserve_gb=0, sync_only=False, pipeline=True
    )
    with stream.native_window(tmp_path, tmp_path, jobs, args, records, set()) as w:

        def wait():
            w.wait_group(0, 4)
            done.set()

        caller = Thread(target=wait, daemon=True)
        caller.start()
        try:
            assert starts[0].wait(3) and starts[1].wait(3)
            assert not starts[2].wait(0.4)
            begin.set()
            assert starts[2].wait(3) and starts[3].wait(3)
            assert not starts[4].wait(0.5)
            assert not done.is_set()
        finally:
            begin.set()
            pack.set()
        caller.join(6)
        assert done.is_set()
        w.wait_group(4, 2)
        assert w.finished == set(records)


def test_scheduler_transition_rejects_any_drift(stream, tmp_path):
    legacy = tmp_path / "stream_version.json"
    ident = {"run": "frozen"}
    stream.shallow.write(legacy, dict(scheduler_sha256="changed", identity=ident))
    with pytest.raises(ValueError):
        stream.pin_scheduler(tmp_path, ident)
    stream.shallow.write(legacy, dict(scheduler_sha256=stream.V1, identity=ident))
    old = legacy.read_bytes()
    stream.pin_scheduler(tmp_path, ident)
    stream.pin_scheduler(tmp_path, ident)
    assert old == legacy.read_bytes()
    with pytest.raises(ValueError):
        stream.pin_scheduler(tmp_path, {})
    stream.shallow.write(tmp_path / "stream_version_v2.json", {})
    with pytest.raises(ValueError):
        stream.pin_scheduler(tmp_path, ident)
