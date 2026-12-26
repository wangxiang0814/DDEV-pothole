"""No real solver, production run directory or SSH during these tests."""

from argparse import Namespace
from pathlib import Path
import sys
import threading
import pytest


@pytest.fixture
def rt(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import r7_runtime

    return r7_runtime


def test_rolling_window(rt, tmp_path, monkeypatch):
    root = tmp_path
    batch = root / "runs/_batches/test_p1"
    batch.mkdir(parents=True)
    jobs = [(str(i), root / str(i), [], None) for i in range(8)]
    args = Namespace(
        workers=2, reserve_gb=1, campaign="test", sync_only=False, pipeline=True
    )
    monkeypatch.setattr(rt.shutil, "disk_usage", lambda root: Namespace(free=10**11))
    row = dict(geometry=[80, 90, 9, 12, 12], target_kph=0.75, side="left")
    rows = {item[0]: row for item in jobs}
    seen = []
    both = threading.Barrier(2, timeout=4)
    ahead = threading.Event()

    def launch(job, root, batch):
        seen.append(job[0])
        if job[0] in ("0", "1"):
            both.wait()
        if job[0] == "3":
            ahead.set()
        return 0.1

    monkeypatch.setattr(rt, "run_one", launch)
    with rt.native_window(root, batch, jobs, args, rows, {"6"}) as q:
        q.wait_group(0, 2)
        assert ahead.wait(4)
        assert set(seen) == set("0123")
        q.wait_group(2, 2)
        q.wait_group(4, 2)
        q.wait_group(6, 2)
    assert sorted(seen) == list("0123457")
    assert "0/2048" in rt.summary(root, "test")
    args.sync_only = True
    with rt.native_window(root, batch, jobs, args, rows, {}) as q:
        assert q is None


def test_queue_failure(rt, tmp_path, monkeypatch):
    jobs = [("a", tmp_path / "missing", [], None)]
    row = dict(geometry=[80, 90, 10, 0, 12], side="right", target_kph=None)
    args = Namespace(workers=1, reserve_gb=2, campaign="demo")
    monkeypatch.setattr(rt.shutil, "disk_usage", lambda _: Namespace(free=1))
    with pytest.raises(RuntimeError, match="disk reserve"):
        with rt.NativeWindow(tmp_path, tmp_path, jobs, args, {"a": row}, set()) as q:
            q.wait_group(0, 1)


def test_sim_clock(rt, tmp_path):
    (tmp_path / "native_1ms.csv").write_bytes(b"t,x\n1.5,14\n2.5,17\n3.5")
    assert rt.clock(tmp_path) == 2.5


@pytest.mark.parametrize(
    "side,offset,center,width",
    [("left", -9, 0.54, 86), ("right", -9, -0.54, 86), ("both", -8, -0.08, 190)],
)
def test_grid(rt, side, offset, center, width):
    from r7_scene_audit import check_plan_scene, verify_grid
    from ddevsim.scenarios.approach import place_pit_from_origin
    from ddevsim.pothole_case import _procedure_block, corner_module_scenario

    row = dict(geometry=[79, width, 3, offset, 13], side=side)
    case = "wide" if side == "both" else side + "_track"
    cmd = [
        "--case",
        case,
        "--approach-distance-m",
        "13",
        "--length-m",
        ".79",
        "--width-m",
        str(width / 100),
        "--depth-m",
        ".03",
        "--center-y-m",
        str(center),
    ]
    check_plan_scene(row, cmd)
    scene = place_pit_from_origin(
        corner_module_scenario(
            length_m=0.79, width_m=width / 100, depth_m=0.03, center_y_m=center
        ),
        13,
    )
    table = _procedure_block(scene)
    verify_grid(table, row)
    with pytest.raises(ValueError):
        verify_grid(table.replace("13.79,", "13.78,"), row)
    with pytest.raises(ValueError):
        verify_grid(table, dict(row, geometry=[79, width, 3, offset + 1, 13]))


def test_parallel_transfer(monkeypatch, tmp_path):
    from ddevsim.dynamics_data import verified_delivery as v

    barrier = threading.Barrier(2, timeout=4)
    received = {"done": "done"}

    def upload(path, meta, **kw):
        assert meta not in received
        barrier.wait()
        received[meta] = meta

    monkeypatch.setattr(v, "upload", upload)
    monkeypatch.setattr(v, "readback", lambda *a, **kw: dict(received))
    records = [(k, tmp_path, k, k) for k in ("done", "x", "y")]
    assert v.deliver(records, {}, workers=2) == {"done": "done", "x": "x", "y": "y"}
