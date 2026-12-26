"""Eight independent QA captures. Never enters the formal campaign namespace."""

import argparse
import run_r7_campaign as c
from r7_design import assign_speed, lift_gain

TAG = "r7review02"
DEST = "/home/ps/wangxiang/ddev-dynamics/datasets/_qa/r7_review02/"


def cases():
    formal = c.read(c.ROOT / "runs/_plans/r7_2048/campaign.json")["rows"]
    for part, designs in [
        (
            "p1",
            [
                ("boundary", [81, 84, 9, 5, 10]),
                ("wide3", [82, 193, 3, -4, 11]),
                ("wide6", [86, 178, 6, 3, 10]),
            ],
        ),
        ("l1", [("boundary", [81, 84, 10, 5, 10]), ("deep", [86, 73, 38, -8, 10])]),
    ]:
        batch = TAG + "_" + part
        records = {}
        for group, g in designs:
            lift = part == "l1"
            kind = "lift" if lift else "wide" if g[1] > 100 else "single"
            speed, cap = (
                (None, None)
                if lift
                else assign_speed("wide" if kind == "wide" else "left_track", g, 0.75)
            )
            for r in formal:
                a = r["geometry"]
                if g == a or (
                    kind == r["kind"]
                    and [g[0], g[4]] == [a[0], a[4]]
                    and (
                        lift_gain(g[2]) == lift_gain(a[2])
                        if lift
                        else (g[2], speed) == (a[2], r["target_kph"])
                    )
                ):
                    raise ValueError("QA overlaps formal design")
            for side in ["both"] if kind == "wide" else ["left", "right"]:
                rid = f"{kind[0]}{g[2]:02d}_{side}"
                records[batch + "_" + rid] = dict(
                    kind=kind,
                    geometry=g,
                    wave=0,
                    split="qa",
                    group=group,
                    target_kph=speed,
                    cap=cap,
                    side=side,
                    campaign=TAG,
                    revision=c.REVISION,
                    expert="wheel_lift" if lift else "shallow_press",
                    run_id=rid,
                    group_id=TAG + "_" + group,
                )
        yield batch, records


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--execute", action="store_true")
    p.add_argument("--sync-only", action="store_true")
    args = p.parse_args()
    base = c.ROOT / "runs/_plans" / TAG
    base.mkdir(exist_ok=True)
    ready = []
    for batch, records in cases():
        folder = base / batch
        if not folder.exists():
            c.make_part(folder, records)
            c.write(folder / "qa.json", records)
        loaded = c.chunks.load(folder / "plan.json", batch)
        if c.read(folder / "qa.json") != records or list(records) != [
            j[0] for j in loaded[1]
        ]:
            raise ValueError("QA plan changed")
        for eid, _, cmd, _ in loaded[1]:
            scene = None
            if loaded[0] == "wheel_lift":
                scene = c.LiftScene(
                    **c.read(c.Path(cmd[cmd.index("--lift-scene") + 1]))
                )
            c.check_plan_scene(records[eid], cmd, scene)
        ready.append((batch, records, loaded))
    rc = 0
    for batch, records, loaded in ready:
        opt = argparse.Namespace(
            batch_id=batch,
            campaign=TAG,
            total_episodes=8,
            execute=args.execute,
            workers=min(c.r7_runtime.capacity(), 4),
            chunk_size=4,
            pipeline=True,
            adaptive=True,
            archive_logs=True,
            local_only=False,
            keep=[],
            reserve_gb=20,
            upload_workers=2,
            ssh_host="ddev-pi",
            remote_python="python3",
            retries=2,
            sync_only=args.sync_only,
            remote_dir=DEST + loaded[0],
        )
        rc |= c.chunks.dispatch(
            opt,
            prepared=loaded,
            sampling=records,
            registry=base / "trajectory_hashes.json",
        )
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
