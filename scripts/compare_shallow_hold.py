"""Audit command-matched active/passive runs on the same R5 plant, without uploading."""

import argparse
import copy
import hashlib
import json
from pathlib import Path
import numpy as np
from audit_shared_tandem import read, verify_episode
from ddevsim.runtime.run_workspace import sha256_file
from ddevsim.units import si_factor


def comparison_digest(folder, manifest, result):
    """Bind the pair to the same plant, feedback delays and longitudinal gains."""
    path = folder / "model/run_all.par"
    if sha256_file(path) != manifest["final_model_sha256"]:
        raise ValueError("edited solver input")
    # Local TIR paths are unique per run. Substitute the verified tire digest.
    model = [
        "DELFT_TYRE_DATA " + result["engineering"]["plant"]["tire_sha256"]
        if line.startswith("DELFT_TYRE_DATA ")
        else line
        for line in path.read_text(encoding="utf8").splitlines()
    ]
    config = copy.deepcopy(result["config"])
    config["event"].pop("edge_damper_compensation", None)
    options = manifest["diagnostic_options"]
    identity = [
        model,
        config,
        manifest["lip_preview"],
        manifest.get("initial_state"),
        [options[k] for k in ("delay_s", "motor_delay_s", "step_s")],
    ]
    return hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()


def measure(folder):
    result = read(folder / "result.json")
    metadata = read(folder / "training.json")
    manifest = read(folder / "run_manifest.json")
    settings = result["speed_selection"]
    passive = settings.get("passive_reference", False)
    target = settings["requested_kph"]
    if not settings["constant_speed"] or result["config"]["crossing_kph"] != target:
        raise ValueError("missing or changed constant-speed setpoint")
    if (
        not result["native"]["reached_configured_stop"]
        or result["native"]["error_message"]
    ):
        raise ValueError("incomplete native episode")
    if (
        not result["engineering"]["passed"]
        or not result["contact_callback"]["interface_valid"]
    ):
        raise ValueError("invalid vehicle or tire execution")
    for name, key in [
        ("result.json", "result_sha256"),
        ("training.npz", "training_npz_sha256"),
        ("training.json", "training_json_sha256"),
    ]:
        if sha256_file(folder / name) != manifest[key]:
            raise ValueError("digest mismatch: " + name)
    with np.load(folder / "training.npz", allow_pickle=False) as data:
        applied = data["actions_native_si"]
        if (
            applied.shape != (metadata["samples"], 40, 9)
            or not np.isfinite(applied).all()
            or not np.array_equal(applied[:, 0], data["actions_commanded_si"])
            or not np.array_equal(
                data["state_before_native"][1:], data["state_after_native"][:-1]
            )
            or not np.allclose(data["t1_s"] - data["t0_s"], 0.02, atol=1e-8, rtol=0)
        ):
            raise ValueError("misaligned or incomplete capture")
        force = float(np.max(abs(applied[:, :, 4:8])))
    if passive != bool(metadata.get("passive_reference")) or passive != (force == 0.0):
        raise ValueError("suspension mode does not match applied forces")
    if passive and (
        metadata["imitation_trainable"]
        or metadata["dynamics_candidate"]
        or metadata["full_quality_pass"]
        or result["expert_training"]["eligible"]
    ):
        raise ValueError("passive comparison must be excluded from expert data")
    if result["simulation_pass"]:
        verify_episode(folder)
    log = folder / "native_1ms.csv"
    with log.open(encoding="utf8") as stream:
        fields = stream.readline().strip().split(",")
    keys = ["time_s", "exp_Vx", "exp_Az_SM"] + [
        "exp_X_" + w for w in ("L1", "R1", "L2", "R2")
    ]
    t, v, az, fl, fr, rl, rr = np.loadtxt(
        log, delimiter=",", skiprows=1, usecols=[fields.index(k) for k in keys]
    ).T
    scene = result["scene"]
    x0 = scene["start_station_m"]
    settle = result["config"]["settle_s"]
    mask = (
        (t >= settle)
        & (np.maximum(fl, fr) > x0 - 0.5)
        & (np.minimum(rl, rr) < x0 + scene["length_m"] + 0.6)
    )
    if not mask.any() or np.minimum(rl[-1], rr[-1]) < x0 + scene["length_m"] + 0.6:
        raise ValueError("passage incomplete")
    accel = (az[mask] - np.median(az[(t > 1) & (t < settle)])) * si_factor("Az_SM")
    m = result["metrics"]
    measurement = dict(
        az_rms_m_s2=float(np.mean(accel**2) ** 0.5),
        az_10ms_peak_m_s2=float(
            np.max(abs(np.convolve(accel, np.ones(10) / 10, "valid")))
        ),
        crossing_mean_kph=float(v[mask].mean()),
        hold_peak_error_kph=float(abs(v[mask] - target).max()),
        hold_mae_kph=float(abs(v[mask] - target).mean()),
        hold_p95_error_kph=float(np.percentile(abs(v[mask] - target), 95)),
    )
    if any(
        not np.isclose(value, m[key], atol=1e-5) for key, value in measurement.items()
    ):
        raise ValueError("native and reported metrics disagree")
    return dict(
        id=folder.name,
        scene=[
            scene[k]
            for k in (
                "length_m",
                "width_m",
                "depth_m",
                "center_y_m",
                "start_station_m",
                "friction",
            )
        ],
        case=settings["case_id"],
        controller=settings["controller_revision"],
        damper=settings["damper_fraction"],
        target_kph=target,
        passive=passive,
        force_peak_n=force,
        vehicle=result["engineering"]["vehicle_key"],
        comparison_digest=comparison_digest(folder, manifest, result),
        status=result["status"],
        eligible=result["expert_training"]["eligible"],
        failed=[k for k, vv in result["criteria"].items() if not vv],
        min_kph=float(v[mask].min()),
        max_kph=float(v[mask].max()),
        exit_min_kph=min(e["min_speed_kph"] for e in result["exit_progress"]),
        slip_m_s=m["loaded_slip_proxy_peak_m_s"],
        lateral_m=m["path_peak_m"],
        roll_deg=m["roll_peak_deg"],
        pitch_deg=m["pitch_peak_deg"],
        samples=metadata["samples"],
        sha256=manifest["training_npz_sha256"],
        **measurement,
    )


def compare(active, passive):
    if active["passive"] or not passive["passive"]:
        raise ValueError("expected active, then passive")
    if any(
        active[key] != passive[key]
        for key in (
            "vehicle",
            "scene",
            "case",
            "target_kph",
            "controller",
            "comparison_digest",
        )
    ):
        raise ValueError("mismatched vehicle, scene, target or control revision")
    delta = active["crossing_mean_kph"] - passive["crossing_mean_kph"]

    def improvement(key):
        return 100 * (1 - active[key] / passive[key]) if passive[key] > 0 else None

    return dict(
        active=active["id"],
        passive=passive["id"],
        mean_speed_delta_kph=delta,
        rms_reduction_pct=improvement("az_rms_m_s2"),
        peak_reduction_pct=improvement("az_10ms_peak_m_s2"),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("active", type=Path)
    parser.add_argument("passive", type=Path)
    args = parser.parse_args()
    a, b = measure(args.active), measure(args.passive)
    print(
        json.dumps(dict(pair=compare(a, b), episodes=[a, b]), indent=2, allow_nan=False)
    )
