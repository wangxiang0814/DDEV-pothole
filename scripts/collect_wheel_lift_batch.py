"""Run a wheel-lift plan locally, persist each episode and sync it over SSH."""
import argparse
import zipfile
import hashlib
from datetime import datetime, timezone
import json
import msvcrt
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from assess_lift_mission import assess
from ddevsim.dynamics_data.lift_upload import remote_episode_id, upload
from ddevsim.dynamics_data.lift_training import validate_release_capture
from ddevsim.runtime.run_workspace import run_output_path, sha256_file, validate_identifier

# Version 1 included the launcher itself in the source hash. Reproduce that
# identity for existing batches without relaxing checks on the solver sources.
V1_REPORT_HASHES = {
    "collect_wheel_lift_batch.py": "1753262a32b83c84c41b6b89095fedcedbf5bb6f786d5d02162903faf9ad405b",
    "assess_lift_mission.py": "1f562d2fa48990effd9504fc2a2e7ee5931413d4a233b7e5cb5e3535f301a81f",
}


def read(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def write(path, data):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def jobs_for(plan, batch_id):
    data = read(plan)
    if data["version"] != 1 or not data["runs"]:
        raise ValueError("expected nonempty version 1 wheel-lift plan")
    assets = {}
    source_digest, legacy_digest = hashlib.sha256(), hashlib.sha256()
    paths = list((ROOT / "src/ddevsim").rglob("*.py"))
    paths += [ROOT / "scripts" / name for name in ("run_strategy.py", "run_right_side_full_cycle.py",
                                                   "collect_wheel_lift_batch.py", "assess_lift_mission.py")]
    for path in sorted(paths):
        name = str(path.relative_to(ROOT)).encode()
        content_hash = sha256_file(path)
        if path.name != "collect_wheel_lift_batch.py":
            source_digest.update(name + bytes.fromhex(content_hash))
        legacy_digest.update(name + bytes.fromhex(V1_REPORT_HASHES.get(path.name, content_hash)))
    jobs = []
    ids = set()
    for entry in data["runs"]:
        case, run_id = entry["case"], entry["run_id"]
        validate_identifier(run_id)
        if entry["strategy"] != "wheel_lift" or run_id in ids:
            raise ValueError("plan must contain unique wheel_lift runs")
        ids.add(run_id)
        args = entry["args"]
        expected = {"--lift-scene", "--approach-distance-m", "--manifest"}
        if len(args) != 6 or set(args[::2]) != expected:
            raise ValueError("expected exactly one scene, approach distance and controller manifest")
        options = dict(zip(args[::2], args[1::2]))
        for flag in ("--lift-scene", "--manifest"):
            path = (ROOT / options[flag]).resolve()
            assets[str(path)] = sha256_file(path)
            options[flag] = str(path)
        episode_id = batch_id + "_" + run_id
        validate_identifier(episode_id)
        output = run_output_path(ROOT / "runs", "wheel_lift", case, episode_id)
        command = [sys.executable, "-u", str(ROOT / "scripts/run_strategy.py"),
                   "--strategy", "wheel_lift", "--case", case, "--run-id", episode_id,
                   "--lift-training-capture"]
        for flag, value in options.items():
            command.extend([flag, value])
        jobs.append((episode_id, output, command, read(Path(options["--lift-scene"]))["side"]))
    return jobs, {"plan_sha256": sha256_file(plan), "assets": assets,
                  "source_sha256": source_digest.hexdigest()}, legacy_digest.hexdigest()


def run_episode(command, batch, episode_id, prefix):
    started = time.monotonic()
    with (batch / (episode_id + ".launcher.log")).open("a", encoding="utf-8") as log:
        with subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT) as worker:
            while True:
                try:
                    exit_code = worker.wait(timeout=30)
                    return exit_code, time.monotonic() - started
                except subprocess.TimeoutExpired:
                    print(f"{prefix} solver running {time.monotonic() - started:.0f}s", flush=True)



def report_episode(prefix, scenario, scene, mission, quality_pass, samples, simulation_s, wall_s):
    clearance = {wheel: values["min_clearance_over_pit_m"]
                 for wheel, values in mission["lifted_over_pit"].items()}
    clearance_text = " ".join(
        f"{wheel}={1000 * value:.1f}mm" if value is not None else f"{wheel}=n/a"
        for wheel, value in clearance.items())
    crossing_text = " ".join(
        f"{wheel}={'yes' if values['reached_far_side'] else 'no'}"
        for wheel, values in mission["lifted_over_pit"].items())
    simulation_text = f"{simulation_s:.2f}s" if simulation_s is not None else "n/a"
    wall_text = f"{wall_s:.2f}s" if wall_s is not None else "n/a"
    print(
        f"{prefix} L/W/D={scenario['length_m']:.2f}/{scenario['width_m']:.2f}/"
        f"{scenario['depth_m']:.2f}m offset={scene['offset_cm']:+d}cm "
        f"approach={scenario['approach_distance_m']:.2f}m "
        f"near_x={scenario['start_station_m']:.2f}m center_y={scenario['center_y_m']:+.2f}m "
        f"mu={scenario['friction']:.2f} | sim={simulation_text} wall={wall_text} "
        f"mission={'SUCCESS' if mission['mission_pass'] else 'FAIL'} "
        f"quality={'PASS' if quality_pass else 'FAIL'} "
        f"cycle={'complete' if mission['cycle_completed'] else 'incomplete'} "
        f"wheel_drop={'no' if mission['no_wheel_entered_pit'] else 'yes'} "
        f"crossed {crossing_text} | clearance {clearance_text} rows={samples}", flush=True)
    return dict(scenario={**scenario, "offset_cm": scene["offset_cm"]},
                simulation_duration_s=simulation_s, wall_duration_s=wall_s,
                mission_pass=mission["mission_pass"], full_quality_pass=quality_pass,
                cycle_completed=mission["cycle_completed"],
                no_wheel_entered_pit=mission["no_wheel_entered_pit"],
                min_target_clearance_m=clearance,
                target_reached_far_side={wheel: info["reached_far_side"]
                                         for wheel, info in mission["lifted_over_pit"].items()})

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True, type=Path)
    parser.add_argument("--batch-id", required=True)
    parser.add_argument("--limit", type=int, help="process at most this many planned episodes")
    parser.add_argument("--local-only", action="store_true")
    parser.add_argument("--compact-logs", action="store_true",
                        help="use Windows NTFS compression on completed CSV logs, without changing their format")
    parser.add_argument("--ssh-host", default=os.getenv("DDEV_DYNAMICS_SSH_HOST", "ddev-pi"))
    parser.add_argument("--remote-dir", default=os.getenv("DDEV_LIFT_TANDEM_REMOTE_DIR",
                        "/home/ps/wangxiang/ddev-dynamics/datasets/raw/wheel_lift_tandem_3114_v1_e1_50hz"))
    parser.add_argument("--remote-python", default=os.getenv("DDEV_LIFT_REMOTE_PYTHON", "python3"))
    args = parser.parse_args()
    if not args.local_only and args.remote_dir.rstrip("/").endswith(("/wheel_lift_50hz", "/wheel_lift_50hz_mf52_e1")):
        parser.error("use a separate directory for tandem lift trajectories")
    validate_identifier(args.batch_id)
    jobs, identity, legacy_source = jobs_for(args.plan.resolve(), args.batch_id)
    if args.limit is not None and args.limit < 1:
        parser.error("--limit must be positive")
    batch = ROOT / "runs" / "_batches" / args.batch_id
    batch.mkdir(parents=True, exist_ok=True)
    # The OS releases the lock when the offline runner exits or is interrupted.
    with (batch / "batch.lock").open("a+b") as lock:
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            parser.error("this batch is already running")
        return collect(args, jobs, identity, legacy_source, batch)


def has_receipt(entry, episode_id, destination):
    ack = entry.get("ack") or {}
    return (destination is not None and entry.get("uploaded_to") == destination
            and ack.get("status") in ("stored", "duplicate")
            and ack.get("episode_id") == remote_episode_id(episode_id, "wheel_lift")
            and bool(entry.get("local_sha256")) and ack.get("sha256") == entry["local_sha256"])


def collect(args, jobs, identity, legacy_source, batch):
    summary_path = batch / "training_batch.json"
    if summary_path.exists():
        summary = read(summary_path)
        if summary["identity"] not in (identity, {**identity, "source_sha256": legacy_source}):
            raise SystemExit("batch ID is bound to a different plan or updated solver sources")
        identity = summary["identity"]
    else:
        summary = {"identity": identity, "planned": len(jobs), "episodes": {}}
        write(summary_path, summary)
    destination = None if args.local_only else [args.ssh_host, args.remote_dir]
    selected = jobs[:args.limit]
    failed = 0
    started = time.monotonic()
    print(f"  WHEEL LIFT  |  {args.batch_id}  |  {len(selected)} episodes", flush=True)
    for index, (episode_id, output, command, side) in enumerate(selected, 1):
        prefix = f"[{index}/{len(jobs)}] {episode_id} ({side})"
        entry = summary["episodes"].setdefault(episode_id, {})
        print(f"{prefix} {'check local files' if output.exists() else 'start'}", flush=True)
        try:
            if not output.exists():
                entry["worker_exit"], entry["wall_duration_s"] = run_episode(
                    command, batch, episode_id, prefix)
            data, meta_path = output / "training.npz", output / "training.json"
            metadata = read(meta_path) if meta_path.is_file() else None
            result_path = output / "result.json"
            if result_path.is_file() and (output / "native_5ms.csv").is_file():
                result = read(result_path)
                run_manifest = read(output / "run_manifest.json")
                mission = assess(output)
                quality_pass = bool(run_manifest["acceptance_pass"])
                scene = run_manifest["lift_scene"]
                final_time = result["native"]["final_time_s"]
                events = metadata["phase_events"] if metadata else []
                start_time = events[0]["time_s"] if events else 0.0  # Fixed-origin model TSTART.
                entry.update(report_episode(prefix, result["scenario"], scene, mission,
                                            quality_pass, metadata["samples"] if metadata else 0,
                                            final_time - start_time, entry.get("wall_duration_s")))
            if (not data.is_file() or metadata is None or not result_path.is_file() or
                    not (output / "native_5ms.csv").is_file()):
                raise RuntimeError(f"missing complete capture; see {output / 'run.log'}")
            if args.compact_logs:
                subprocess.run(["compact.exe", "/C", "/EXE:LZX", "/Q", *map(str, output.glob("*.csv"))],
                               check=True, stdout=subprocess.DEVNULL)
            trajectory = validate_release_capture(data, metadata)
            entry.update(samples=metadata["samples"], local=str(output), imitation_trainable=False)
            plant = metadata["dynamic_plant"]
            from ddevsim.vehicle_profiles.tandem.identity import verify_contact
            verify_contact(plant.get("contact_recipe"), plant.get("contact_callback"), result)
            eng = plant.get("engineering", {})
            if eng.get("profile") != "e1" or not eng.get("passed") or eng != result.get("engineering"):
                raise ValueError("capture lacks verified E1 actuation")
            from ddevsim.dynamics_data.engineering_audit import validate_actuation
            entry["actuator_sha256"] = validate_actuation(output, eng)
            for asset, key in (("run_all.par", "par_sha256"), ("tire_comparison.tir", "tire_sha256")):
                if sha256_file(output / "model" / asset) != plant[key]:
                    raise ValueError("plant provenance mismatch: " + asset)
            if metadata["scenario"] != result["scenario"] or metadata["side"] != side:
                raise ValueError("episode scenario or physical side mismatch")
            if entry.get("local_sha256") and sha256_file(data) != entry["local_sha256"]:
                raise ValueError("previously recorded training archive changed")
            entry.update(physical_pass=mission.get("physical_pass", False))
            if not (entry["physical_pass"] and quality_pass and metadata["full_quality_pass"]):
                raise RuntimeError("failed mission or full quality; diagnostic retained locally only")
            group = [scene[key] for key in ("length_cm", "width_cm", "depth_cm", "offset_cm")]
            group.append(metadata["scenario"]["approach_distance_m"])
            # Previously acknowledged records remain byte-for-byte traceable.
            previous_mission = entry.get("ack_mission_pass")
            if previous_mission is None and entry.get("ack"):
                previous_path = output / "training_batch_metadata.json"
                if previous_path.is_file():
                    previous_mission = read(previous_path)["mission_pass"]
            if entry.get("ack") and previous_mission != mission["mission_pass"]:
                print(f"{prefix} archived server result uses earlier mission criteria", flush=True)
                entry["ack_mission_pass"] = previous_mission
                entry["updated_utc"] = datetime.now(timezone.utc).isoformat()
                write(summary_path, summary)
                failed += 1
                continue
            digest = sha256_file(data)
            duplicate = next((key for key, prior in summary["episodes"].items()
                              if key != episode_id and (prior.get("local_sha256") == digest or
                              prior.get("trajectory_sha256") == trajectory)), None)
            if duplicate:
                raise ValueError("duplicate training archive of " + duplicate)
            entry["trajectory_sha256"] = trajectory
            metadata.update(episode_id=episode_id, batch_id=args.batch_id, physical_audit=mission,
                            trajectory_sha256=trajectory,
                            mirror_group=group, mission_pass=mission["mission_pass"],
                            full_quality_pass=quality_pass, imitation_trainable=quality_pass and
                            mission["mission_pass"], dynamics_candidate=True,
                            dynamics_default_trainable=quality_pass and mission["mission_pass"],
                            provenance={key: run_manifest.get(key) for key in
                                        ("code", "vehicle_sha256", "manifest_sha256", "generated_assets",
                                         "effective_options", "source_assets")},
                            batch_source_sha256=identity["source_sha256"])
            entry.update(imitation_trainable=metadata["imitation_trainable"], local_sha256=digest)
            write(output / "training_batch_metadata.json", metadata)
            write(summary_path, summary)
            if destination is not None and not has_receipt(entry, episode_id, destination):
                print(f"{prefix} uploading", flush=True)
                entry["ack"] = upload(data, metadata, host=args.ssh_host, remote_dir=args.remote_dir,
                                      remote_python=args.remote_python)
                entry["uploaded_to"] = destination
                entry["ack_mission_pass"] = mission["mission_pass"]
            entry.pop("error", None)
            print(f"{prefix} sync={entry['ack']['status'] if destination else 'local-only'}", flush=True)
            failed += not metadata["imitation_trainable"]
        except (OSError, KeyError, ValueError, RuntimeError, zipfile.BadZipFile, subprocess.SubprocessError) as exc:
            entry["error"] = str(exc)
            print(f"{prefix} ERROR {exc}", file=sys.stderr, flush=True)
            failed += 1
        entry["updated_utc"] = datetime.now(timezone.utc).isoformat()
        write(summary_path, summary)
        elapsed = time.monotonic() - started
        width = 24
        filled = width * index // len(selected)
        bar = "=" * filled + "." * (width - filled)
        entries = summary["episodes"].values()
        passed = sum(bool(e.get("mission_pass")) for e in entries)
        quality = sum(bool(e.get("imitation_trainable")) for e in entries)
        synced = sum(has_receipt(e, name, destination) for name, e in summary["episodes"].items())
        eta = elapsed / index * (len(selected) - index)
        print(f"  [{bar}] {index:>3}/{len(selected):<3}  "
              f"{index / len(selected):>6.1%}  |  Mission {passed:>3}  "
              f"Quality {quality:>3}  Synced {synced:>3}  |  "
              f"Elapsed {elapsed / 60:>6.1f}m  ETA {eta / 60:>6.1f}m", flush=True)
    complete = [entry for entry in summary["episodes"].values() if entry.get("samples")]
    synced = sum(has_receipt(e, name, destination) for name, e in summary["episodes"].items() if e.get("samples"))
    print(f"Processed {len(selected)}/{len(jobs)}; captured {len(complete)}; "
          f"mission success {sum(e.get('mission_pass', False) for e in summary['episodes'].values())}; "
          f"trainable {sum(e['imitation_trainable'] for e in complete)}; "
          f"synced {synced}; nontrainable or errors this invocation {failed}; {summary_path}", flush=True)
    return int(bool(failed))


if __name__ == "__main__":
    raise SystemExit(main())
