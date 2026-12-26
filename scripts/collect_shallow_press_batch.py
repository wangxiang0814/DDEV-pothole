"""Preflight or collect an aligned, process-isolated shallow-pit batch."""
import argparse
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from plan_shallow_press_batch import hold_job, r7_scope, CONFIG, ROOT, SCOPE, case_args, geometry_depth_limit, limits
from ddevsim.dynamics_data.lift_upload import remote_episode_id, upload
from ddevsim.scenarios.approach import DRY_ROAD_FRICTION
from ddevsim.runtime.run_workspace import run_output_path, sha256_file, validate_identifier
from ddevsim.strategies.shallow_press.aligned_capture import CHANNELS_SHA256, VEHICLE_SHA256, channels_digest


DEFAULT_REMOTE = "/home/ps/wangxiang/ddev-dynamics/datasets/raw/shallow_press_tandem_3114_v1_e1_50hz"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, data):
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def load_jobs(plan_path, batch_id):
    validate_identifier(batch_id)
    plan = read(plan_path)
    design = read(plan_path.with_name("design.json"))
    plan_sha = sha256_file(plan_path)
    config_sha = sha256_file(CONFIG)
    scope_sha = sha256_file(SCOPE)
    hold = plan.get("version")==2
    scope = r7_scope() if hold else limits()
    if design.get("scope_sha256") != scope_sha or design.get("scope") != scope:
        raise ValueError("regenerate the plan with the current sampling scope")
    if (plan.get("version") not in (1,2) or len(plan["runs"]) != len(design["cases"]) or
            not plan["runs"] or design["plan_sha256"] != plan_sha or design["controller_sha256"] != config_sha):
        raise ValueError("plan, design and frozen controller must match")
    source = hashlib.sha256()
    sources = list((ROOT / "src/ddevsim").rglob("*.py"))
    sources += [ROOT / "scripts" / name for name in
                ("run_strategy.py", "run_shallow_preview.py", "plan_shallow_press_batch.py",
                 "collect_shallow_press_batch.py")]
    for path in sorted(sources):
        source.update(path.relative_to(ROOT).as_posix().encode() + bytes.fromhex(sha256_file(path)))
    jobs = []
    ids = set()
    for entry, row in zip(plan["runs"], design["cases"]):
        case, run_id = row["case"], row["run_id"]
        wide = case == "wide"
        maximum = scope["wide_max_depth_cm"] if wide else scope["single_max_depth_cm"]
        length, width, depth, offset, distance = row["geometry"]
        widths = range(170, 211) if wide else range(50, 101)
        offset_limit = min(20, width // 2 - (83 if wide else 20))
        if (case not in {"left_track", "right_track", "wide"} or
                any(type(value) is not int for value in row["geometry"]) or
                length not in range(50, 101) or width not in widths or
                abs(offset) > offset_limit or distance not in range(10, 16)):
            raise ValueError(f"invalid sampled geometry for {run_id}")
        if hold:
            args,settings=hold_job(case,run_id,row["geometry"],row["target_kph"])
            if any(row.get(k)!=v for k,v in settings.items()):
                raise ValueError("R7 controller or target changed")
        elif not 1 <= depth <= geometry_depth_limit(length, width, maximum, wide=wide):
            raise ValueError("planned depth exceeds the sampling limit")
        else:
            args = case_args(case, row["geometry"], scope)
        if entry != dict(strategy="shallow_press", case=case, run_id=run_id, args=args) or run_id in ids:
            raise ValueError("plan contains inconsistent or duplicate runs")
        ids.add(run_id)
        episode = f"{batch_id}_{run_id}"
        output = run_output_path(ROOT / "runs", "shallow_press", case, episode)
        argv = [sys.executable, "-u", str(ROOT / "scripts/run_strategy.py"), "--strategy", "shallow_press",
                "--case", case, "--run-id", episode, *args]
        jobs.append((episode, output, argv, row))
    return jobs, dict(plan_sha256=plan_sha, design_sha256=sha256_file(plan_path.with_name("design.json")),
                      scope_sha256=scope_sha,
                      controller_sha256=config_sha, source_sha256=source.hexdigest(),
                      tire_model=scope["tire_model"], tire_sha256=scope["tire_sha256"],
                      contact_revision=scope["contact_revision"], plant_recipe_sha256=scope["plant_recipe_sha256"])


def collect_one(job, previous, identity, args, batch):
    episode, output, argv, row = job
    started = time.monotonic()
    entry = dict(previous)
    if not output.exists():
        if args.sync_only:
            raise FileNotFoundError(f"no local capture for {episode}")
        with (batch / (episode + ".launcher.log")).open("a", encoding="utf-8") as log:
            process = subprocess.run(argv, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        # The strategy launcher also returns 1 for a complete trajectory
        # that fails screening. Use the worker manifest to distinguish it.
        if process.returncode not in (0, 1):
            raise RuntimeError(f"worker exited {process.returncode}; see {output / 'run.log'}")
    manifest = read(output / "run_manifest.json")
    if manifest.get("run_status") != "COMPLETED" or manifest.get("process_exit_code", 0) != 0:
        raise RuntimeError(f"incomplete solver run; see {output / 'run.log'}")
    result = read(output / "result.json")
    data, metadata_path = output / "training.npz", output / "training.json"
    metadata = read(metadata_path)
    if metadata.get("passive_reference") or (result.get("speed_selection") or {}).get("passive_reference"):
        raise ValueError("passive controls are for local comparisons only")
    digest = sha256_file(data)
    aligned = manifest.get("aligned_training", {})
    length, width, depth, offset, distance = row["geometry"]
    case = row["case"]
    center_cm = offset if case == "wide" else (63 + offset) * (1 if case == "left_track" else -1)
    expected_scene = dict(length_m=length/100, width_m=width/100, depth_m=depth/100,
                          center_y_m=center_cm/100, start_station_m=distance,
                          approach_distance_m=distance, friction=DRY_ROAD_FRICTION)
    if (any(result["scene"].get(key) != value or metadata["scenario"].get(key) != value
            for key, value in expected_scene.items()) or
            result["scene"].get("edge_transition_m") != .05 or
            manifest.get("initial_state") != {"speed_mps": 0., "vehicle_start_station_m": 0.} or
            metadata["scenario"].get("vehicle_start_station_m") != 0. or
            not result["native"].get("reached_configured_stop") or
            metadata.get("sample_period_s") != .02 or metadata.get("native_step_s") != .0005):
        raise ValueError(f"recorded scene or sampling timing differs from the plan in {output}")
    if (manifest.get("result_sha256") != sha256_file(output / "result.json") or
            manifest.get("training_npz_sha256") != digest or
            manifest.get("training_json_sha256") != sha256_file(metadata_path) or
            aligned != metadata.get("aligned_training") or aligned != result.get("aligned_training") or
            aligned.get("base_vehicle_dynamics_sha256") != VEHICLE_SHA256 or
            aligned.get("tire_model") != identity["tire_model"] or
            aligned.get("tire_sha256") != identity["tire_sha256"] or
            aligned.get("plant_recipe_sha256") != identity["plant_recipe_sha256"] or
            aligned.get("same_dynamics_as_wheel_lift") is not True or
            aligned.get("same_actuators_as_wheel_lift") is not True or
            aligned.get("contact_revision") != identity["contact_revision"] or
            result.get("contact_callback", {}).get("interface_valid") is not True or
            result.get("contact_callback", {}).get("mode") != "tandem" or
            aligned.get("engineering", {}).get("profile") != "e1" or
            aligned["engineering"] != result.get("engineering") or
            not aligned["engineering"].get("passed") or
            channels_digest(metadata["channels"]) != CHANNELS_SHA256 or
            metadata["full_quality_pass"] != result["expert_training"]["eligible"]):
        raise ValueError(f"incomplete or mismatched aligned capture in {output}")
    from ddevsim.vehicle_profiles.tandem.identity import verify_contact
    verify_contact(result["plant"]["comparison"], manifest["contact_callback"], result)
    # A complete capture is retained even when it fails imitation screening.
    # Match the lift receiver's metadata keys; tire identity stays in provenance.
    from ddevsim.dynamics_data.engineering_audit import validate_actuation
    entry["actuator_sha256"] = validate_actuation(output, aligned["engineering"])
    if row.get("controller_revision"):
        cmd=metadata["speed_command"]
        if (cmd["mode"]!="hold" or cmd["revision"]!=row["controller_revision"]
            or cmd["target_kph"]!=row["target_kph"] or
            result["speed_selection"].get("study_scope")!=r7_scope()["revision"] or
            not result["simulation_pass"] or not metadata["imitation_trainable"]):
            raise ValueError("failed R7 qualification, mismatched target or controller")
    metadata.pop("aligned_training")
    provenance = dict(
        code=manifest["code"],
        vehicle_sha256=manifest["comparison_vehicle"]["vehicle_sha256"],
        manifest_sha256=identity["controller_sha256"],
        generated_assets=manifest["generated_assets"],
        effective_options=dict(manifest["diagnostic_options"], aligned_training=aligned,
                               input_provenance_sha256=manifest["input_provenance_sha256"],
                               final_model_sha256=manifest["final_model_sha256"]),
        source_assets=manifest["source_sha256"],
    )
    metadata.update(episode_id=episode, batch_id=args.batch_id, mirror_group=row["geometry"],
                    provenance=provenance,
                    batch_source_sha256=identity["source_sha256"])
    write(output / "training_batch_metadata.json", metadata)
    entry.update(local=str(output), local_sha256=digest, samples=metadata["samples"],
                 remote_episode_id=remote_episode_id(episode, "shallow_press"),
                 mission_pass=metadata["mission_pass"], imitation_trainable=metadata["imitation_trainable"],
                 task_status=metadata["task_status"], duration_s=result["native"]["final_time_s"],
                 wall_s=round(time.monotonic() - started, 2))
    entry.pop("error", None)
    return entry


def sync_one(output, entry, args):
    data = output / "training.npz"
    metadata = read(output / "training_batch_metadata.json")
    if sha256_file(data) != entry["local_sha256"]:
        raise ValueError(f"capture changed before transfer in {output}")
    ack = upload(data, metadata, host=args.ssh_host, remote_dir=args.remote_dir,
                 remote_python=args.remote_python)
    return dict(ack=ack, uploaded_to=[args.ssh_host, args.remote_dir])


def has_receipt(entry, args):
    return (entry.get("uploaded_to") == [args.ssh_host, args.remote_dir] and
            entry.get("ack", {}).get("status") in ("stored", "duplicate") and
            bool(entry.get("local_sha256")) and bool(entry.get("remote_episode_id")) and
            entry.get("ack", {}).get("episode_id") == entry.get("remote_episode_id") and
            entry.get("ack", {}).get("sha256") == entry.get("local_sha256"))


def execute(jobs, identity, args):
    batch = ROOT / "runs" / "_batches" / args.batch_id
    batch.mkdir(parents=True, exist_ok=True)
    summary_path = batch / "training_batch.json"
    if (batch / "collector.lock").exists():
        raise ValueError("existing legacy collector lock")
    lock = batch / "collector.lck"
    # OS releases the lock even after an interrupted batch.
    stream = lock.open("a+b")
    try:
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        summary = read(summary_path) if summary_path.exists() else dict(identity=identity, episodes={})
        if summary["identity"] != identity:
            raise ValueError("cannot resume a batch with changed code, inputs or plan")
        entries = summary["episodes"]
        selected = jobs[:args.limit] if args.limit else jobs
        if args.sync_only:
            selected = [job for job in selected if (job[1] / "result.json").is_file()]
            if not selected:
                raise ValueError("no completed local captures in the selected plan prefix")
        queue = iter(selected)
        started = time.monotonic()
        completed = errors = 0
        with ThreadPoolExecutor(args.workers) as solvers, ThreadPoolExecutor(1) as transfers:
            active = {}
            syncing = {}

            def launch():
                job = next(queue, None)
                if job is None:
                    return
                episode, _, _, row = job
                length, width, depth, offset, distance = row["geometry"]
                mode = "validate local" if args.sync_only else "solve/check"
                print(f"[{len(active)+1}/{args.workers} workers] {mode} {episode} "
                      f"L/W/D={length}/{width}/{depth} cm offset={offset:+d} cm "
                      f"start={distance} m target={row['target_kph']} km/h", flush=True)
                future = solvers.submit(collect_one, job, entries.get(episode, {}), identity, args, batch)
                active[future] = job

            for _ in range(min(args.workers, len(selected))):
                launch()
            while active or syncing:
                finished, _ = wait(set(active) | set(syncing), timeout=15, return_when=FIRST_COMPLETED)
                if not finished:
                    solver_ids = ", ".join(job[0] for job in active.values()) or "-"
                    print(f"[{completed}/{len(selected)} local] running={solver_ids} "
                          f"transfer pending={len(syncing)}", flush=True)
                for future in finished:
                    if future in syncing:
                        episode = syncing.pop(future)
                        try:
                            entries[episode].update(future.result())
                            entries[episode].pop("transfer_error", None)
                            status = entries[episode]["ack"]["status"]
                        except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as exc:
                            errors += 1
                            entries[episode]["transfer_error"] = str(exc)
                            status = f"ERROR {exc}"
                        print(f"[upload] {episode} {status}", flush=True)
                    else:
                        episode, output, _, _ = active.pop(future)
                        completed += 1
                        try:
                            entries[episode] = future.result()
                            if not args.local_only and not has_receipt(entries[episode], args):
                                syncing[transfers.submit(sync_one, output, entries[episode], args)] = episode
                        except (OSError, ValueError, KeyError, RuntimeError, subprocess.SubprocessError) as exc:
                            errors += 1
                            entries.setdefault(episode, {})["error"] = str(exc)
                        item = entries[episode]
                        eta = (time.monotonic() - started) / completed * (len(selected) - completed)
                        print(f"[{completed}/{len(selected)} local] {episode} "
                              f"{item.get('error', item.get('task_status'))}; samples={item.get('samples', 0)}; "
                              f"positive={sum(bool(e.get('imitation_trainable')) for e in entries.values())}; "
                              f"transfer pending={len(syncing)}; ETA local={eta / 60:.1f} min", flush=True)
                        launch()
                    write(summary_path, summary)
        synced = (sum(has_receipt(entries.get(job[0], {}), args) for job in selected)
                  if not args.local_only else 0)
        print(f"Finished {completed}/{len(selected)} local; uploaded={synced}; errors={errors}; {summary_path}",
              flush=True)
        return int(errors > 0)
    finally:
        stream.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True, type=Path)
    parser.add_argument("--batch-id", required=True)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--execute", action="store_true", help="start solver workers")
    parser.add_argument("--local-only", action="store_true", help="collect without uploading")
    parser.add_argument("--sync-only", action="store_true", help="upload completed local captures without starting solvers")
    parser.add_argument("--ssh-host", default=os.getenv("DDEV_DYNAMICS_SSH_HOST", "ddev-pi"))
    parser.add_argument("--remote-dir", default=os.getenv("DDEV_SHALLOW_TANDEM_REMOTE_DIR", DEFAULT_REMOTE))
    parser.add_argument("--remote-python", default=os.getenv("DDEV_LIFT_REMOTE_PYTHON", "python3"))
    args = parser.parse_args()
    if args.workers < 1 or (args.limit is not None and args.limit < 1):
        parser.error("workers and limit must be positive")
    if args.sync_only and (not args.execute or args.local_only):
        parser.error('--sync-only requires --execute and cannot be combined with --local-only')
    if args.remote_dir.rstrip("/").rsplit("/", 1)[-1] in {"wheel_lift_50hz", "shallow_press_50hz", "shallow_press_mf52_e1_50hz"}:
        parser.error("Tandem shallow data requires a separate remote directory")
    jobs, identity = load_jobs(args.plan.resolve(), args.batch_id)
    if jobs and jobs[0][3].get("controller_revision") and args.remote_dir==DEFAULT_REMOTE:
        args.remote_dir=DEFAULT_REMOTE+"_r7"
    if not args.execute:
        selected = jobs[:args.limit] if args.limit else jobs
        seconds = sum(row["stop_s"] for _, _, _, row in selected)
        print(f"Preflight: {len(selected)} of {len(jobs)} runs, workers={args.workers}, "
              f"scheduled simulation={seconds:.0f} s, target={args.remote_dir}")
        return 0
    return execute(jobs, identity, args)


if __name__ == "__main__":
    raise SystemExit(main())
