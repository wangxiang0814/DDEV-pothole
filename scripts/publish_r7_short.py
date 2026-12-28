"""Qualify all replays, publish affected IDs only and export a split-free pool selection."""

import argparse
import csv
from types import SimpleNamespace

from run_r7_short import B, P, c, design, exclusive, check_native_scene
from r7_delivery_guard import completed_only
from run_sampling_chunks import prepare, transfer
from ddevsim.dynamics_data.lift_upload import remote_episode_id


def original():
    raw = {}
    for part in c.PARTS:
        state = c.read(B / ("r7_2048_" + part) / "delivery.json")
        if state["destination"]["remote_dir"] != c.chunks.REMOTE + "r7_2048/" + (
            "wheel_lift" if part[0] == "l" else "shallow_press"
        ):
            raise ValueError("wrong delivery root")
        for k, v in state["verified"].items():
            if k in raw:
                raise ValueError("duplicate receipt")
            raw[k] = v
    return raw


def publish(tag, execute):
    batch = B / tag
    plan = P / tag
    records = design(tag)
    if c.read(plan / "sampling.json") != records:
        raise ValueError("plan changed")
    prepared = completed_only(c.chunks.load(plan / "plan.json", tag))
    _, jobs, identity, _ = prepared
    if identity != c.read(batch / "identity.json") or len(jobs) != len(records):
        raise ValueError("source changed since simulation")
    old = original()
    seen = {v["trajectory_sha256"] for v in old.values()}
    if len(seen) != len(old):
        raise ValueError("prior duplicate")
    proofs = {}
    report = {}
    for job in jobs:
        k, p, _, case = job
        r = c.read(p / "result.json")
        if not (r["simulation_pass"] and r["criteria"] and all(r["criteria"].values())):
            raise ValueError("screen failed " + k)
        check_native_scene(p, records[k])
        meta_path = p / "training_batch_metadata.json"
        if not meta_path.exists():
            info = c.chunks.shallow.collect_one(
                job, {}, identity, SimpleNamespace(sync_only=True, batch_id=tag), batch
            )
        else:
            meta = c.read(meta_path)
            if (
                meta["batch_id"] != tag
                or meta["batch_source_sha256"] != identity["source_sha256"]
            ):
                raise ValueError("stale qualification")
            manifest = c.read(p / "run_manifest.json")
            from ddevsim.dynamics_data.engineering_audit import validate_actuation

            info = dict(
                local_sha256=manifest["training_npz_sha256"],
                actuator_sha256=validate_actuation(p, r["engineering"]),
            )
        proof = prepare(
            p,
            k,
            info["local_sha256"],
            sampling=records[k],
            actuator_sha=info["actuator_sha256"],
        )
        rid, path, meta, signature = proof
        if (
            rid != remote_episode_id(k, "shallow_press")
            or meta["trajectory_sha256"] in seen
            or meta["speed_command"]["revision"] != case["controller_revision"]
        ):
            raise ValueError("identity, revision or trajectory " + k)
        seen.add(meta["trajectory_sha256"])
        report[k] = dict(
            quality=len(r["criteria"]),
            metrics=r["metrics"],
            source=identity["source_sha256"],
            proof=signature,
            trajectory_sha256=meta["trajectory_sha256"],
            remote_id=rid,
            samples=meta["samples"],
            sha256=info["local_sha256"],
            actuator_sha256=info["actuator_sha256"],
        )
        if "replaces" in records[k]:
            proofs[records[k]["replaces"]] = proof
    c.write(batch / "screen.json", report)
    print("validated", len(report), "publish", len(proofs), flush=True)
    table = list(
        csv.DictReader((P / "r7_2048/episodes.csv").open(encoding="utf-8-sig"))
    )
    selection = []
    for row in table:
        key = row["episode_id"]
        if key in proofs:
            _, path, meta, _ = proofs[key]
            k = meta["episode_id"]
            ack = report[k]
            source = tag
        else:
            k = key
            ack = old[key]
            source = "r7_2048"
        selection.append(
            dict(
                source=source,
                episode=k,
                original=key,
                remote_id=ack["remote_id"],
                trajectory=ack["trajectory_sha256"],
                proof=ack["proof"],
                expert=row["expert"],
                family=row["group_id"],
                side=row["side"],
                geometry=[
                    int(row[name])
                    for name in (
                        "length_cm",
                        "width_cm",
                        "depth_cm",
                        "offset_cm",
                        "distance_m",
                    )
                ],
                target_kph=float(row["target_kph"]) if row["target_kph"] else None,
            )
        )
    if len(table) != 2048 or any(
        len(set(v[f] for v in selection)) != len(table)
        for f in ("remote_id", "episode", "original", "trajectory")
    ):
        raise ValueError("incomplete or duplicate pool")
    if not execute:
        return
    dest = dict(
        host="ddev-pi",
        remote_python="python3",
        remote_dir=c.chunks.REMOTE + tag + "/shallow_press",
    )
    checked = {}
    for key, record in proofs.items():
        rid, path, meta, signature = record
        actual = transfer([record], dest, 3)
        if actual != {rid: signature}:
            raise ValueError("receipt")
        checked[meta["episode_id"]] = actual[rid]
        c.write(batch / "receipts.json", dict(destination=dest, verified=checked))
    c.write(batch / "pool_selection.json", selection)
    print("read back", len(checked), "selected", len(selection))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("tag")
    parser.add_argument("--execute", action="store_true")
    opt = parser.parse_args()
    c.validate_identifier(opt.tag)
    if not opt.tag.startswith("r7short"):
        raise ValueError("wrong campaign")
    with exclusive(P / "r7_2048/campaign.lock"), exclusive(
        B / opt.tag / "dispatch.lock"
    ), exclusive(B / opt.tag / "batch.lock"):
        publish(opt.tag, opt.execute)
