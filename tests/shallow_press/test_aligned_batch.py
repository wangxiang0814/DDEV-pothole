import importlib
import json
from dataclasses import asdict
from pathlib import Path
import sys
from threading import Barrier, Event
from types import SimpleNamespace

import numpy as np

from ddevsim.runtime.run_workspace import claim_run
from ddevsim.runtime.contracts import StrategyContext
from ddevsim.scenarios.builder import prepare_case
from ddevsim.scenarios.pit import load_case
from ddevsim.strategies.shallow_press.aligned_capture import AlignedCapture, CHANNELS_SHA256, channels_digest
from ddevsim.strategies.shallow_press.adaptive_speed import AdaptiveSpeedStrategy
from ddevsim.strategies.shallow_press.controller import REQUIRED, WHEELS
from ddevsim.strategies.shallow_press.event_phases import required_wheels
from ddevsim.strategies.shallow_press.native import NativePreviewBridge, release_constant_brake
from ddevsim.units import si_factor
from ddevsim.vehicle_profiles.tuned_ii import CENTERED_PAYLOAD_PROFILE

ROOT = Path(__file__).resolve().parents[2]


def test_real_generated_model_and_synthetic_50hz_episode(tmp_path):
    case = load_case(ROOT / "scenarios/shallow_press/left_track.json", depth_m=.10,
                     length_m=.8, width_m=.9, center_y_m=.63, approach_distance_m=12,
                     fixed_origin=True, profile=CENTERED_PAYLOAD_PROFILE)
    assert case.wheel_sequence == (("FL",), ("RL",))
    assert required_wheels("left_track").tolist() == [True, False, True, False]
    run = claim_run(tmp_path / "runs", "shallow_press", "left_track", "schema")
    manifest = prepare_case(case, run, CENTERED_PAYLOAD_PROFILE)
    model = run / "model"
    text = model / "run_all.par"
    text.write_text(release_constant_brake(text.read_text(encoding="utf-8")), encoding="utf-8")
    capture = AlignedCapture(model, manifest, case)
    assert channels_digest(capture.channels) == CHANNELS_SHA256
    assert capture.scenario["vehicle_start_station_m"] == 0
    assert capture.scenario["start_station_m"] == capture.scenario["approach_distance_m"] == 12
    for i in range(80):
        capture.on_transition(i / 2000., (i + 1) / 2000., [float(i)] * 141,
                              [1.] * 8 + [180.], [float(i + 1)] * 141)
    capture.write(run, dict(status="FAIL", expert_training={"eligible": False}, criteria={}))
    metadata = json.loads((run / "training.json").read_text())
    with np.load(run / "training.npz") as arrays:
        assert arrays["actions_native_si"].shape == (2, 40, 9)
        assert arrays["state_before_native"].shape == (2, 133)
        assert arrays["state_si"].shape == (2, 23)
        assert arrays["target_next_si"].shape == (2, 18)
        assert arrays["pit_ego"].shape == (2, 8)
        assert np.allclose(arrays["actions_native_si"][:, :, -1], np.pi)
        assert np.array_equal(arrays["state_after_native"][:-1], arrays["state_before_native"][1:])
    assert metadata["imitation_trainable"] is False
    assert "speed_command" not in metadata
    held = tmp_path / "held"
    held.mkdir()
    capture.write(held, dict(status="FAIL", expert_training={"eligible": False}, criteria={},
                  speed_selection=dict(constant_speed=True, requested_kph=2.,
                                       controller_revision="hold_test", damper_fraction=.25)))
    assert json.loads((held / "training.json").read_text())["speed_command"] == dict(
        mode="hold", target_kph=2., revision="hold_test", damper_fraction=.25)


def test_plan_covers_mirrors_wide_cases_and_nominal_depth_boundary(monkeypatch):
    monkeypatch.setattr(sys, "path", [str(ROOT / "scripts"), *sys.path])
    planner = importlib.import_module("plan_shallow_press_batch")
    plan, rows = planner.make_plan("aligned_test", 20261127)
    assert len(plan["runs"]) == len(rows) == 512
    assert sum(row["sampling"] == "boundary" for row in rows) == 32
    by_case = {case: {tuple(r["geometry"]) for r in rows if r["case"] == case}
               for case in ("right_track", "left_track", "wide")}
    assert by_case["right_track"] == by_case["left_track"]
    assert len(by_case["right_track"]) == 172 and len(by_case["wide"]) == 168
    scope = planner.limits()
    assert {g[2] for g in by_case["right_track"]} == set(range(1, scope["single_max_depth_cm"] + 1))
    assert {g[2] for g in by_case["wide"]} == set(range(1, scope["wide_max_depth_cm"] + 1))
    assert {g[4] for r in by_case.values() for g in r} == set(range(10, 16))
    assert all(.6 <= r["target_kph"] <= r["approach_speed_cap_kph"] < 25 for r in rows)
    for row in rows:
        length, width, depth, _, _ = row["geometry"]
        wide = row["case"] == "wide"
        kind = "wide" if wide else "single"
        assert depth <= planner.geometry_depth_limit(length, width, scope[kind + "_max_depth_cm"], wide=wide)
        assert row["target_kph"] <= scope.get("speed_caps_kph", {}).get(kind, {}).get(str(depth), 25.)


def test_batch_dispatches_two_workers_and_persists_receipts(monkeypatch, tmp_path):
    monkeypatch.setattr(sys, "path", [str(ROOT / "scripts"), *sys.path])
    collector = importlib.import_module("collect_shallow_press_batch")
    monkeypatch.setattr(collector, "ROOT", tmp_path)
    barrier = Barrier(2, timeout=5)

    def fake_collect(job, previous, identity, args, batch):
        barrier.wait()
        return {"task_status": "SIMULATION_PASS", "imitation_trainable": True,
                "ack": {"episode_id": job[0]}}

    monkeypatch.setattr(collector, "collect_one", fake_collect)
    jobs = [(f"test_{i}", tmp_path / f"job_{i}", [], {"geometry": [80, 90, 2, 0, 10], "target_kph": 3})
            for i in range(2)]
    args = SimpleNamespace(batch_id="demo", workers=2, limit=None, local_only=True, sync_only=False)
    assert collector.execute(jobs, {"plan_sha256": "mock"}, args) == 0
    batch = tmp_path / "runs/_batches/demo"
    summary = json.loads((batch / "training_batch.json").read_text())
    assert set(summary["episodes"]) == {"test_0", "test_1"}
    assert not (batch / "collector.lock").exists()


def test_transfer_allows_next_solver_to_start_and_resume_skips_ack(monkeypatch, tmp_path):
    monkeypatch.setattr(sys, "path", [str(ROOT / "scripts"), *sys.path])
    collector = importlib.import_module("collect_shallow_press_batch")
    monkeypatch.setattr(collector, "ROOT", tmp_path)
    next_solver = Event()
    transferred = []

    def fake_collect(job, previous, identity, args, batch):
        if job[0] == "second":
            next_solver.set()
        return dict(previous, local_sha256=job[0], remote_episode_id=job[0], task_status="SIMULATION_PASS", samples=10,
                    imitation_trainable=True)

    def fake_sync(output, entry, args):
        assert next_solver.wait(5)
        digest = entry["local_sha256"]
        transferred.append(digest)
        return dict(ack={"sha256": digest, "status": "stored", "episode_id": digest},
                    uploaded_to=[args.ssh_host, args.remote_dir])

    monkeypatch.setattr(collector, "collect_one", fake_collect)
    monkeypatch.setattr(collector, "sync_one", fake_sync)
    jobs = [(episode, tmp_path / episode, [], {"geometry": [80, 90, 2, 0, 10], "target_kph": 4})
            for episode in ("first", "second")]
    args = SimpleNamespace(batch_id="pipe", workers=1, limit=None, local_only=False, sync_only=False,
                           ssh_host="test", remote_dir="/remote")
    identity = {"plan_sha256": "mock"}
    assert collector.execute(jobs, identity, args) == 0
    assert collector.execute(jobs, identity, args) == 0
    assert transferred == ["first", "second"]


def test_centered_strategy_uses_settled_axle_loads_in_both_feedback_loops():
    case = load_case(ROOT / "scenarios/shallow_press/left_track.json", depth_m=.06,
                     length_m=.8, width_m=.9, approach_distance_m=12, fixed_origin=True,
                     profile=CENTERED_PAYLOAD_PROFILE)
    strategy = AdaptiveSpeedStrategy()
    config = dict(policy="adaptive_speed", cruise_kph=.975, crossing_kph=.975,
                  fast_load_gain=.5, body_leveling_s=2., body_modal_blend=1.)
    strategy.reset(StrategyContext("shallow_press", case.vehicle_profile_id, case.case_id, .02,
                                   dict(scenario=asdict(case.geometry), controller=config), {}))
    bridge = NativePreviewBridge(strategy, REQUIRED, delay_s=0., motor_delay_s=0.)
    state = dict.fromkeys(REQUIRED, 0.)
    state.update(Zo=.7, Pitch=.025, XCG_TM=-1.)
    static_load = [3500., 3500., 3150., 3150.]
    for i, w in enumerate(WHEELS):
        state.update({"Fz_"+w:static_load[i], "Y_"+w:.63 * (1 if i % 2 == 0 else -1),
                      "X_"+w:0. if i < 2 else -1.925, "Jnc_"+w:.015 if i < 2 else .02,
                      "RRE_"+w+"i":.263, "CmpT_"+w+"i":.014})
    for tick in range(151):
        sample = dict(state, Fz_L1=5000.) if tick == 149 else state
        bridge(tick * .02 + .0005, [sample[name] / si_factor(name) for name in REQUIRED])
    assert strategy.static_reference_ready and bridge.centered_reference_synced
    np.testing.assert_allclose(strategy.fz0, static_load)
    np.testing.assert_allclose(bridge.actuation.load_loop.anchor, static_load)
    assert np.isclose(strategy.records[-1]["body_reference_rad"][1], .025)
    assert np.isclose(strategy.summary()["centered_static_reference"]["settled_attitude"]["Pitch"], .025)
