"""One command for the approved R7 campaign. No solver or SSH without --execute."""

import argparse
import csv
import os
from pathlib import Path

import run_sampling_chunks as chunks
import plan_shallow_press_batch as press
from plan_wheel_lift_batch import LiftScene, MANIFEST
from r7_design import design, key, validate, lift_gain
from r7_scene_audit import check_plan_scene
import r7_runtime
from ddevsim.runtime.run_workspace import validate_identifier, sha256_file
from ddevsim.dynamics_data.lift_upload import remote_episode_id

ROOT = press.ROOT
read = chunks.shallow.read
write = chunks.shallow.write
REVISION = "r7_lhs2048_v1"
PARTS = ("p1", "l1", "p2", "l2")


def history(root):
    """Block both mirrors if either side exists, including earlier local designs."""
    old = set()
    motion = set()
    for p in root.glob("*/*/*/result.json"):
        if p.parts[-4] not in ("wheel_lift", "shallow_press"):
            continue
        r = read(p)
        scene = r.get("scene") or r.get("scenario")
        if not isinstance(scene, dict):
            continue
        names = ("length_m", "width_m", "depth_m", "center_y_m", "start_station_m")
        if not all(scene.get(k) is not None for k in names):
            continue
        length, w, d, y, x = [
            round(scene[k] * (1 if k == "start_station_m" else 100)) for k in names
        ]
        old.add(key((length, w, d, abs(y) - 63 if w <= 100 else y, x)))
    for p in root.glob("*/*/*/training.json"):
        if p.parts[-4] not in ("wheel_lift", "shallow_press"):
            continue
        m = read(p)
        scene = m.get("scenario") or {}
        if not all(k in scene for k in ("length_m", "depth_m", "approach_distance_m")):
            continue
        length, d, x = (
            round(scene["length_m"] * 100),
            round(scene["depth_m"] * 100),
            scene["approach_distance_m"],
        )
        if m.get("expert_strategy") == "wheel_lift":
            motion.add((lift_gain(d), length, x))
        elif (m.get("speed_command") or {}).get("mode") == "hold":
            motion.add(
                (
                    "wide" if m.get("side") == "both" else "single",
                    length,
                    d,
                    x,
                    m["speed_command"]["target_kph"],
                )
            )
    for p in (root / "_plans").rglob("design.json"):
        for row in read(p).get("cases", []):
            g = row.get("geometry") if isinstance(row, dict) else row
            if isinstance(g, list) and len(g) == 5:
                old.add(key(g))
    return sorted(old), sorted(motion, key=str)


def expand(rows, tag, part):
    lift = part[0] == "l"
    batch = f"{tag}_{part}"
    episodes = {}
    groups = [
        r for r in rows if r["wave"] == int(part[1]) and (r["kind"] == "lift") == lift
    ]
    # Keep mirrored groups adjacent. An even chunk never splits a pair.
    groups.sort(key=lambda r: r["kind"] == "wide")
    for group in groups:
        for side in ["both"] if group["kind"] == "wide" else ["left", "right"]:
            rid = f"{group['kind'][0]}{group['geometry'][2]:02d}_{group['group'].split('_')[-1]}_{side}"
            episode = f"{batch}_{rid}"
            validate_identifier(episode)
            if episode in episodes:
                raise ValueError("duplicate local ID")
            episodes[episode] = dict(
                group,
                side=side,
                campaign=tag,
                revision=REVISION,
                expert="wheel_lift" if lift else "shallow_press",
                run_id=rid,
                group_id=tag + "_" + group["group"],
            )
    if len(episodes) != 512:
        raise ValueError("incomplete campaign partition")
    return episodes


def make_part(folder, records):
    folder.mkdir()
    lift = next(iter(records.values()))["expert"] == "wheel_lift"
    plan = dict(version=1 if lift else 2, runs=[])
    cases = []
    for row in records.values():
        side = row["side"]
        g = row["geometry"]
        rid = row["run_id"]
        if lift:
            case = "seed_repeat"
            scene = folder / (rid + ".json")
            write(scene, vars(LiftScene(side, *g[:4])))
            args = [
                "--lift-scene",
                str(scene),
                "--approach-distance-m",
                str(g[4]),
                "--manifest",
                str(MANIFEST),
            ]
        else:
            case = "wide" if side == "both" else side + "_track"
            args, settings = press.hold_job(case, rid, g, row["target_kph"])
            if row["cap"] != settings["approach_speed_cap_kph"]:
                raise ValueError("cap mismatch")
            cases.append(dict(case=case, geometry=g, run_id=rid, **settings))
        plan["runs"].append(
            dict(strategy=row["expert"], case=case, run_id=rid, args=args)
        )
    write(folder / "plan.json", plan)
    if not lift:
        write(
            folder / "design.json",
            dict(
                cases=cases,
                scope=press.r7_scope(),
                scope_sha256=sha256_file(press.SCOPE),
                controller_sha256=sha256_file(press.CONFIG),
                plan_sha256=sha256_file(folder / "plan.json"),
            ),
        )


def freeze(folder, tag, seed):
    if folder.exists():
        raise ValueError("incomplete plan: choose another ID")
    excluded, motion = history(ROOT / "runs")
    print(f"Designing two waves | {len(excluded)} historical keys excluded", flush=True)
    rows = design(seed, excluded, motion)
    folder.mkdir(parents=True, exist_ok=False)
    table = []
    for part in PARTS:
        episodes = expand(rows, tag, part)
        make_part(folder / part, episodes)
        for episode, r in episodes.items():
            table.append(
                [
                    part,
                    episode,
                    remote_episode_id(episode, r["expert"]),
                    r["group_id"],
                    r["wave"],
                    r["split"],
                    r["expert"],
                    r["side"],
                    *r["geometry"],
                    r["target_kph"],
                ]
            )
    with (folder / "episodes.csv").open(
        "x", encoding="utf-8-sig", newline=""
    ) as stream:
        out = csv.writer(stream)
        out.writerow(
            [
                "part",
                "episode_id",
                "remote_episode_id",
                "group_id",
                "wave",
                "split",
                "expert",
                "side",
                *press.COLS,
                "target_kph",
            ]
        )
        out.writerows(table)
    manifest = dict(
        revision=REVISION,
        campaign=tag,
        seed=seed,
        rows=rows,
        excluded=excluded,
        prior_motion=motion,
        assets={
            p.relative_to(folder).as_posix(): sha256_file(p)
            for p in folder.rglob("*")
            if p.is_file()
        },
    )
    write(folder / "campaign.json", manifest)


def preflight(folder, tag, seed):
    manifest = read(folder / "campaign.json")
    if (manifest["campaign"], manifest["seed"], manifest["revision"]) != (
        tag,
        seed,
        REVISION,
    ):
        raise ValueError("changed campaign name, seed or revision")
    for name, digest in manifest["assets"].items():
        p = (folder / name).resolve(strict=True)
        if folder not in p.parents or sha256_file(p) != digest:
            raise ValueError("modified campaign asset: " + name)
    rows = manifest["rows"]
    validate(rows, manifest["excluded"])
    used = set(map(tuple, manifest["prior_motion"]))
    for r in rows:
        length, w, d, o, x = r["geometry"]
        k = (
            (lift_gain(d), length, x)
            if r["kind"] == "lift"
            else (r["kind"], length, d, x, r["target_kph"])
        )
        if k in used:
            raise ValueError("motion design collision")
        used.add(k)
    ready = {}
    for part in PARTS:
        batch = f"{tag}_{part}"
        records = expand(rows, tag, part)
        loaded = chunks.load(folder / part / "plan.json", batch)
        strategy, jobs, identity, _ = loaded
        if list(records) != [j[0] for j in jobs]:
            raise ValueError("plan ID mismatch")
        for eid, _, cmd, detail in jobs:
            r = records[eid]
            if strategy == "wheel_lift":
                g = r["geometry"]
                scene = read(Path(cmd[cmd.index("--lift-scene") + 1]))
                ok = (
                    scene == vars(LiftScene(r["side"], *g[:4]))
                    and int(cmd[cmd.index("--approach-distance-m") + 1]) == g[4]
                )
            else:
                ok = (
                    detail["geometry"] == r["geometry"]
                    and detail["target_kph"] == r["target_kph"]
                    and detail["case"]
                    == ("wide" if r["side"] == "both" else r["side"] + "_track")
                    and detail["approach_speed_cap_kph"] == r["cap"]
                )
            if not ok:
                raise ValueError("campaign row mismatch: " + eid)
            check_plan_scene(
                r, cmd, LiftScene(**scene) if strategy == "wheel_lift" else None
            )
        identity.update(
            campaign_sha256=sha256_file(folder / "campaign.json"),
            dispatcher_sha256=sha256_file(Path(chunks.__file__)),
            queue_sha256=sha256_file(Path(r7_runtime.__file__)),
            scene_check_sha256=sha256_file(
                Path(__file__).with_name("r7_scene_audit.py")
            ),
        )
        ready[part] = (loaded, records)
        print(
            f"{part} | {strategy:<14} | {len(jobs)} episodes | 384 train / 64 validation / 64 test",
            flush=True,
        )
    return ready


def run(args):
    tag = args.campaign
    validate_identifier(tag)
    if len(tag) > 30:
        raise ValueError("campaign ID too long")
    if args.watch:
        return r7_runtime.watch(ROOT, tag)
    args.adaptive = args.workers == "max"
    args.workers = r7_runtime.capacity() if args.adaptive else int(args.workers)
    args.pipeline = True
    print(
        f"Solver ceiling {args.workers} | adaptive={args.adaptive} | transfer group={args.chunk_size}",
        flush=True,
    )
    folder = ROOT / "runs/_plans" / tag
    if folder.absolute() != folder.resolve():
        raise ValueError("linked plan path")
    if not (folder / "campaign.json").exists():
        if args.sync_only:
            raise ValueError("cannot sync a new campaign")
        freeze(folder, tag, args.seed)
    print("Checking frozen plan and command lines (no solver)...", flush=True)
    ready = preflight(folder, tag, args.seed)
    print(f"2048 checks passed | {folder / 'episodes.csv'}", flush=True)
    if not args.execute:
        print("DRY RUN: no TruckSim or server connection.")
        return 0
    selected = [p for p in PARTS if args.wave == "all" or p[1] == args.wave]
    with chunks.exclusive(folder / "campaign.lock"):
        registry = folder / "trajectory_hashes.json"
        missing = False
        for part in selected:
            loaded, records = ready[part]
            batch = f"{tag}_{part}"
            log = ROOT / "runs/_batches" / batch / "delivery.json"
            if args.sync_only and not log.is_file():
                print(f"{part}: no local records yet", flush=True)
                missing = True
                continue
            print(
                f"\n=== {tag} | wave {part[1]} | {part} | {loaded[0]} ===", flush=True
            )
            opt = argparse.Namespace(**vars(args))
            opt.batch_id = batch
            opt.remote_dir = args.remote_root.rstrip("/") + "/" + tag + "/" + loaded[0]
            rc = chunks.dispatch(
                opt, prepared=loaded, sampling=records, registry=registry
            )
            if rc:
                missing = True
        print(r7_runtime.summary(ROOT, tag), flush=True)
        return int(missing)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--campaign", default="r7_2048")
    p.add_argument("--seed", type=int, default=20261226)
    p.add_argument("--wave", choices=["all", "1", "2"], default="all")
    p.add_argument("--execute", action="store_true")
    p.add_argument("--sync-only", action="store_true")
    p.add_argument("--local-only", action="store_true")
    p.add_argument(
        "--archive-logs",
        action="store_true",
        help="lossless ZIP after remote verification",
    )
    p.add_argument("--keep", nargs="*", default=[])
    p.add_argument("--reserve-gb", type=int, default=20)
    p.add_argument("--chunk-size", type=int, default=8)
    p.add_argument("--upload-workers", type=int, choices=range(1, 5), default=2)
    p.add_argument(
        "--retries",
        type=int,
        choices=range(6),
        default=2,
        help="network retries after rechecking server files",
    )
    p.add_argument(
        "--workers",
        default="max",
        help="max adapts to live solver progress; integer forces a fixed pool",
    )
    p.add_argument(
        "--watch", action="store_true", help="read-only local progress monitor"
    )
    p.add_argument("--ssh-host", default=os.getenv("DDEV_DYNAMICS_SSH_HOST", "ddev-pi"))
    p.add_argument("--remote-root", default=chunks.REMOTE)
    p.add_argument("--remote-python", default="python3")
    args = p.parse_args()
    if args.watch and args.execute:
        p.error("--watch cannot execute a campaign")
    if args.workers != "max" and (
        not args.workers.isdecimal()
        or not 1 <= int(args.workers) <= r7_runtime.capacity()
    ):
        p.error("worker count outside available CPU/memory budget")
    if (
        args.chunk_size < 2
        or args.chunk_size % 2
        or args.reserve_gb < 1
        or args.seed < 0
        or args.local_only
        and (args.sync_only or args.archive_logs)
        or args.sync_only
        and not args.execute
    ):
        p.error(
            "even group size, nonnegative seed, positive reserve and compatible transfer options required"
        )
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
