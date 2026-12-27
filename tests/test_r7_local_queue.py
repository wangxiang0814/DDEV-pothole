"""Synthetic queue checks without solver or network access."""

from pathlib import Path
import json
import sys
import pytest


@pytest.fixture
def modules(monkeypatch):
    monkeypatch.setattr(
        sys, "path", [str(Path(__file__).resolve().parents[1] / "scripts"), *sys.path]
    )
    import watch_r7_progress as panel
    import prefetch_r7_local as local

    return panel, local


def put(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value))


def test_offline_panel_counts_each_id_once(modules, monkeypatch, tmp_path):
    panel, _ = modules
    monkeypatch.setattr(panel, "BATCHES", tmp_path / "b")
    monkeypatch.setattr(panel, "LOGS", tmp_path / "logs")
    view = panel.Progress.__new__(panel.Progress)
    view.paths = {}
    view.rows = []
    view.parts = {"p1", "p2", "l1", "l2"}
    view.bad, view.local = set(), set()
    view.completed = {}
    for i in range(3):
        k = "r7_2048_" + str(i)
        p = tmp_path / "shallow_press/wide" / k
        view.paths[k] = p
        view.rows.append({"episode_id": k, "part": "p1"})
        put(
            p / "run_manifest.json",
            dict(
                run_status="COMPLETED",
                simulation_pass=i != 2,
                acceptance_pass=False,
                task_status="FAIL" if i == 2 else "SIMULATION_PASS",
            ),
        )
        if i != 2:
            put(
                panel.LOGS / "independent_qa" / (k + ".json"),
                dict(episode_id=k, proof="checked"),
            )
    view.pending = set(view.paths)
    put(
        panel.BATCHES / "r7_2048_p1/training_batch.json",
        dict(episodes={"r7_2048_0": dict(imitation_trainable=True)}),
    )
    put(panel.BATCHES / "r7_2048_p1/delivery.json", dict(verified={"r7_2048_0": {}}))
    for _ in range(2):
        lines = view.read().splitlines()
        assert all(f"{n} / 3" in lines[i] for i, n in [(2, 3), (3, 2), (4, 1)])
        assert "Rejected: 1" in lines[8]


def test_prefetch_no_work_when_owner_active(modules, monkeypatch, tmp_path):
    _, local = modules
    monkeypatch.setattr(local, "BASE", tmp_path)
    monkeypatch.setattr(local, "owner_waiting", lambda pid: False)
    assert not local.run("p2", {}, 1, 0)
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("headroom,expected", [(0, ["b", "c"]), (10**20, [])])
def test_skip_completed_stop_at_reserve(
    modules, tmp_path, monkeypatch, headroom, expected
):
    _, local = modules
    monkeypatch.setattr(local, "ROOT", tmp_path)
    monkeypatch.setattr(local, "BASE", tmp_path / "runs/_batches")
    local.BASE.mkdir(parents=True)
    monkeypatch.setattr(local, "owner_waiting", lambda pid: True)
    jobs = []
    for name in "abc":
        k = "r7_2048_p2_" + name
        jobs.append((k, tmp_path / "runs/shallow_press/wide" / k, [], {}))
    put(jobs[0][1] / "run_manifest.json", dict(run_status="COMPLETED"))
    monkeypatch.setattr(
        local, "initialize", lambda *args: (jobs, {j[0]: {} for j in jobs})
    )
    monkeypatch.setattr(local, "log", lambda *args, **kw: None)
    done = []

    def worker(job, *args):
        assert not job[1].exists()
        return 1

    def finish(job, *args):
        done.append(job[0][-1])
        return True

    monkeypatch.setattr(local.c.r7_runtime, "run_one", worker)
    monkeypatch.setattr(local, "finish", finish)
    assert local.run("p2", {}, 1, headroom) == bool(expected)
    assert sorted(done) == expected
