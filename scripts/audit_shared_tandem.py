"""Audit local E1 tandem episodes and compare their physical vehicle and contact identity."""

import argparse
import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from assess_lift_mission import assess
from ddevsim.dynamics_data.engineering_audit import validate_actuation
from ddevsim.dynamics_data.lift_training import validate_release_capture
from ddevsim.runtime.run_workspace import sha256_file
from ddevsim.vehicle_profiles.tandem.identity import recipe, verify_contact


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def verify_episode(folder):
    result = read(folder / "result.json")
    metadata = read(folder / "training.json")
    callback = read(folder / "contact_callback.json")
    is_lift = result.get("dynamic_plant") is not None
    plant = result["dynamic_plant"] if is_lift else result["plant"]["comparison"]
    contact = plant["contact_recipe"] if is_lift else plant
    verify_contact(contact, callback, result)
    if sha256_file(folder / "contact_callback.csv") != callback["csv_sha256"]:
        raise ValueError("contact audit digest mismatch")
    e = result["engineering"]
    validate_actuation(folder, e)
    if not all(result["criteria"].values()) or result["native"]["error_message"]:
        raise ValueError("mission or solver failure")
    info = dict(
        strategy="wheel_lift" if is_lift else "shallow_press",
        status=result["status"],
        vehicle_key=e["vehicle_key"],
        tire_sha256=e["plant"]["tire_sha256"],
        queries=callback["query_count"],
        time_s=result["native"]["final_time_s"],
        result_sha256=sha256_file(folder / "result.json"),
        trajectory_sha256=sha256_file(folder / "training.npz"),
        samples=metadata["samples"],
    )
    if is_lift:
        if plant != metadata["dynamic_plant"] or result["status"] != "PASS":
            raise ValueError("invalid lift record or failed quality checks")
        validate_release_capture(folder / "training.npz", metadata)
        mission = assess(folder)
        if not (mission["physical_pass"] and mission["mission_pass"]):
            raise ValueError("wheel crossing or parking failed")
        scene = result["scenario"]
        # Xctc can move when the virtual support plane rotates. Also compare
        # clearance at fixed physical hub stations using the undeformed radius.
        wheels = ("L1", "L2") if scene["side"] == "left" else ("R1", "R2")
        log = folder / "native_5ms.csv"
        with log.open(encoding="utf8") as stream:
            header = stream.readline().strip().split(",")
        columns = [
            header.index("exp_" + k + "_" + w) for w in wheels for k in ("X", "Z")
        ]
        data = np.loadtxt(log, delimiter=",", skiprows=1, usecols=columns)
        near = scene["start_station_m"]
        clear = []
        for x, z in (data[:, :2].T, data[:, 2:].T):
            zone = (x >= near) & (x <= near + scene["length_m"])
            if (
                not zone.any()
                or not np.all(np.isfinite(z[zone]))
                or min(z[zone]) <= recipe()["geometry"]["R"]
            ):
                raise ValueError("missing or nonpositive hub-based clearance")
            clear.append(float(min(z[zone]) - recipe()["geometry"]["R"]))
        info.update(
            lip_peak_n=mission["lip_peak_load_n"],
            hub_clearance_m=clear,
            min_support_n=min(
                result["front"]["min_support_load_n"], result["rr_min_support_n"]
            ),
            lateral_m=max(
                result["rr_max_lateral_m"], result["front"]["moving_lateral_max_m"]
            ),
        )
    else:
        aligned = result["aligned_training"]
        if not (
            result["simulation_pass"]
            and result["native"]["reached_configured_stop"]
            and aligned == metadata["aligned_training"]
            and aligned.get("same_dynamics_as_wheel_lift") is True
            and aligned.get("same_actuators_as_wheel_lift") is True
            and aligned.get("contact_revision") == recipe()["contact_revision"]
        ):
            raise ValueError("inconsistent aligned record")
        m = result["metrics"]
        info.update(
            peak_loaded_speed_error_m_s=m["loaded_slip_proxy_peak_m_s"],
            lateral_m=m["path_peak_m"],
            mean_crossing_kph=m["crossing_mean_kph"],
            min_exit_kph=min(row["min_speed_kph"] for row in result["exit_progress"]),
            peak_az_10ms_m_s2=m["az_10ms_peak_m_s2"],
            eligible=result["expert_training"]["eligible"],
        )
    return info


def audit(paths):
    rows = [verify_episode(p) for p in paths]
    if {r["strategy"] for r in rows} != {"wheel_lift", "shallow_press"}:
        raise ValueError("provide at least one aligned run of each expert")
    if len({(r["vehicle_key"], r["tire_sha256"]) for r in rows}) != 1:
        raise ValueError("different E1 vehicle or tire")
    return dict(contact=recipe(), episodes=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    print(json.dumps(audit(parser.parse_args().runs), indent=2, allow_nan=False))
