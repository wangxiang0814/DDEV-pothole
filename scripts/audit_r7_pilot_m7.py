"""Read-only audit. Run with the server's M7 Python from ST-VDiD-m7 via stdin."""

import hashlib
import json
from pathlib import Path
import numpy as np
from m7 import data, history


def require(condition, label):
    if not condition:
        raise ValueError(label)


def replay(request, applied, engineering):
    """Independent E1 lag and slew replay when no dynamic cap was active."""
    spec = engineering["specification"]
    require(
        engineering["limit_steps"] == 0, "power/amplitude cap: needs full E1 replay"
    )
    gain = np.r_[
        -np.expm1(-0.0005 / np.repeat([spec["motor_tau"], spec["force_tau"]], 4)), 1.0
    ]
    delta = np.asarray(spec["slew"]) * 0.0005
    # Both arrays use degrees here. Only the stored training action uses radians.
    actual = data.action(applied, inverse=True)
    prev = np.vstack((np.zeros(9), actual[:-1, -1]))
    hold = prev.copy()
    mean = np.zeros_like(hold)
    err = np.zeros(9)
    for i in range(40):
        prev = prev + np.clip((request[:, i] - prev) * gain, -delta, delta)
        err = np.maximum(err, np.abs(prev - actual[:, i]).max(0))
        hold = hold + np.clip((request[:, 0] - hold) * gain, -delta, delta)
        mean += hold / 40
    require(err.max() < 1e-8, "substep mismatch")
    diff = np.abs(mean - actual.mean(1))
    slices = [slice(0, 4), slice(4, 8), slice(8, 9)]
    return dict(
        max_replay_error=[float(err[k].max()) for k in slices],
        hold_mae=[float(diff[:, k].mean()) for k in slices],
        hold_peak=[float(diff[:, k].max()) for k in slices],
    )


def audit(path):
    require({p.name for p in path.iterdir()} == set(data.FILES), "five files")
    j = data.read(path / "training.json")
    row = j["sampling"]
    require(
        j["episode_id"] == path.name
        and row["split"] == "qa"
        and row["wave"] == 0
        and j["delivery_version"] == 2,
        "pilot identity",
    )
    specs = {
        "training.npz": j,
        "actuator.npz": j["actuator_trace"],
        **j["acceptance_files"],
    }
    hashes = {}
    for key in data.FILES:
        f = path / key
        hashes[key] = data.digest(f)
        if key != "training.json":
            require(
                hashes[key] == specs[key]["sha256"]
                and f.stat().st_size == specs[key]["byte_count"],
                key,
            )
    r = data.read(path / "result.json")
    m = data.read(path / "run_manifest.json")
    require(
        r["native"]["status"] == m["run_status"] == "COMPLETED"
        and r["status"] == m["task_status"] == j["task_status"],
        "solver/task",
    )
    e = data.load(path)
    n = len(e["vehicle"])
    t = np.arange(25, n, 5)
    obs = history.windows(history.visible(e), t, 5)
    future = data.targets(e, t)
    require(
        np.array_equal(obs["request"][:, -1], e["request"][t - 1])
        and np.array_equal(future["expert_req"][:, 0], e["request"][t]),
        "history shift",
    )
    with np.load(path / "training.npz", allow_pickle=False) as x, np.load(
        path / "actuator.npz", allow_pickle=False
    ) as a:
        q = a["request_substeps_native"]
        tail = a["request_tail_native"]
        require(
            q.shape == (n, 40, 9)
            and tail.shape == (j["excluded_tail_steps"], 9)
            and np.array_equal(np.vstack((q[:, 0], tail[:1])), a["request_native"]),
            "substep alignment",
        )
        for archive in (a, x):
            for key in archive.files:
                v = archive[key]
                if v.dtype.kind == "f":
                    require(np.isfinite(v).all(), key)
        trajectory = hashlib.sha256()
        for name in ("state_before_native", "actions_native_si", "state_after_native"):
            trajectory.update(x[name].tobytes())
        require(trajectory.hexdigest() == j["trajectory_sha256"], "trajectory")
        require(
            len(tail) < 40
            and n == j["samples"]
            and np.array_equal(data.action(q[:, 0]), e["request"]),
            "M7 request",
        )
        require(
            r["status"] in ("SIMULATION_PASS", "PASS") and all(r["criteria"].values()),
            "criteria",
        )
        checks = replay(q, x["actions_native_si"], r["engineering"])
        wheels = sorted(set(x["target_wheel"].astype(str)) - {""})
        require(
            wheels
            == {"left": ["FL", "RL"], "right": ["FR", "RR"], "both": []}[row["side"]],
            "wheel labels",
        )
        if row["expert"] == "shallow_press":
            require(
                j["speed_command"]["target_kph"] == row["target_kph"], "target speed"
            )
        return dict(
            id=path.name,
            geometry=row["geometry"],
            side=row["side"],
            target_kph=row["target_kph"],
            status=r["status"],
            solver=r["native"]["status"],
            n=n,
            tail=len(tail),
            wheels=wheels,
            end_phase=str(x["phase"][-1].decode()),
            end_speed_mps=float(e["vehicle"][-1, 0]),
            criteria_passed=sum(map(bool, r["criteria"].values())),
            criteria_count=len(r["criteria"]),
            controls=len(t),
            full_horizons=int(future["action_valid"].all(1).sum()),
            sha256=hashes,
            trajectory=j["trajectory_sha256"],
            **checks,
        )


if __name__ == "__main__":
    root = Path("../datasets/_qa/r7_review02")
    rows = [audit(p.parent) for p in sorted(root.glob("*/*/training.json"))]
    require(
        len(rows) == len({r["trajectory"] for r in rows}) == 8,
        "pilot incomplete or duplicate",
    )
    print(
        json.dumps(
            dict(
                remote_root=str(root.resolve()),
                error_units=["N*m", "N", "deg"],
                episodes=rows,
            ),
            indent=2,
        )
    )
