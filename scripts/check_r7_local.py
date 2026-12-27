"""Offline R7 checks on disposable copies. Never launch a solver or publish any data."""

from pathlib import Path
import argparse, csv, json, sys, tempfile, time, shutil, zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "src")]
import run_r7_campaign as c
from run_sampling_chunks import shallow, lift, exclusive, prepare
from r7_scene_audit import check_native_scene

S = ROOT / "runs/_checks/r7_full"
D = S / "independent_qa"
P = ROOT / "runs/_plans/r7_2048"
B = ROOT / "runs/_batches"


def read(f):
    return json.loads(f.read_text(encoding="utf-8")) if f.exists() else {}


def bind_lift_source(snapshot, original):
    """Bind only the audit path to the real run. Never edit a live metadata file."""
    if (
        snapshot.parent.parent != D
        or not snapshot.parent.name.startswith("qa_")
        or snapshot.resolve() != snapshot
        or original.resolve() != original
        or original.parent != ROOT / "runs/wheel_lift/seed_repeat"
        or snapshot.name != original.name
    ):
        raise ValueError("invalid QA snapshot")
    path = snapshot / "training_batch_metadata.json"
    meta = read(path)
    if (
        path.is_symlink()
        or meta["episode_id"] != original.name
        or meta["physical_audit"]["run"] != str(snapshot)
        or read(snapshot / "run_manifest.json")["run_id"] != original.name
    ):
        raise ValueError("wrong lift audit provenance")
    meta["physical_audit"]["run"] = str(original)
    shallow.write(path, meta)


def copy_input(p, out, name):
    try:
        shutil.copyfile(p / name, out / name)
    except FileNotFoundError:
        if name != "native_5ms.csv" or not (p / "verified_logs.zip").is_file():
            raise
        with zipfile.ZipFile(p / "verified_logs.zip") as z:
            if z.namelist().count(name) != 1:
                raise ValueError("missing or ambiguous native CSV")
            with z.open(name) as src, (out / name).open("wb") as dst:
                shutil.copyfileobj(src, dst)


def audit(entry, base, job, row):
    strategy, _, identity, legacy = base
    k, p, _, side = job
    assert (
        k == entry["episode_id"]
        and p.resolve() == p
        and p.name == k
        and p.parents[2] == ROOT / "runs"
    )
    check_native_scene(p, row)
    batch_id = "r7_2048_" + entry["part"]
    args = argparse.Namespace(
        local_only=True,
        limit=None,
        sync_only=True,
        batch_id=batch_id,
        compact_logs=False,
    )
    with tempfile.TemporaryDirectory(prefix="qa_", dir=str(D)) as tmp:
        temp = Path(tmp)
        assert temp.resolve() == temp and temp.parent == D
        out = temp / k
        out.mkdir()
        files = [
            "result.json",
            "run_manifest.json",
            "training.json",
            "training.npz",
            "actuator.npz",
        ]
        if strategy == "wheel_lift":
            files.append("native_5ms.csv")
        for name in files:
            copy_input(p, out, name)
        shutil.copytree(p / "model", out / "model")
        # No command is supplied to the local collector. The snapshot must already exist.
        snapshot = (k, out, [], side)
        if strategy == "shallow_press":
            item = shallow.collect_one(snapshot, {}, identity, args, temp)
        else:
            rc = lift.collect(args, [snapshot], identity, legacy, temp)
            item = read(temp / "training_batch.json")["episodes"][k]
            if rc:
                raise RuntimeError(item.get("error", k))
        if item.get("error") or not item.get("imitation_trainable"):
            raise ValueError("ineligible capture " + k)
        if strategy == "wheel_lift":
            bind_lift_source(out, p)
        remote, _, meta, proof = prepare(
            out,
            k,
            item["local_sha256"],
            sampling=row,
            actuator_sha=item["actuator_sha256"],
        )
        if remote != entry["remote_episode_id"]:
            raise ValueError("remote id")
        for name in files[:5]:
            if c.sha256_file(p / name) != c.sha256_file(out / name):
                raise ValueError("snapshot mismatch " + k)
        return dict(
            episode_id=k,
            remote_id=remote,
            proof=proof,
            sha256=item["local_sha256"],
            trajectory_sha256=meta["trajectory_sha256"],
            actuator_sha256=item["actuator_sha256"],
            samples=meta["samples"],
            audit_version=2,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--check", nargs="+", type=int)
    opt = parser.parse_args()
    assert (
        c.sha256_file(P / "episodes.csv")
        == "3f2d8a269096bdb806ec5083276c7c678f185b988b0a58cb8f21d8cda8d9f889"
    )
    rows = list(csv.DictReader((P / "episodes.csv").open(encoding="utf-8-sig")))
    ready = c.preflight(P, "r7_2048", 20261226)
    D.mkdir(exist_ok=True, parents=True)
    assert D.resolve() == D
    with exclusive(S / "qa.lock"):
        while True:
            hashes = dict(read(P / "trajectory_hashes.json"))
            confirmed = {}
            for part in ready:
                confirmed.update(
                    read(B / ("r7_2048_" + part) / "delivery.json").get("verified", {})
                )
            known = 0
            rejected = []
            entries = {}
            for ix, r in enumerate(rows):
                k = r["episode_id"]
                if opt.check and ix + 1 not in opt.check:
                    continue
                base, config = ready[r["part"]]
                job = base[1][ix % 512]
                assert job[0] == k
                out = D / (k + ".json")
                record = read(out)
                if k in confirmed:
                    if record and any(
                        confirmed[k][name] != record[name]
                        for name in (
                            "remote_id",
                            "proof",
                            "sha256",
                            "actuator_sha256",
                            "trajectory_sha256",
                            "samples",
                        )
                    ):
                        raise ValueError("offline and live proof mismatch " + k)
                    if not opt.check:
                        known += 1
                        continue
                if not record or opt.check:
                    m = read(job[1] / "run_manifest.json")
                    if m.get("run_status") != "COMPLETED":
                        continue
                    if m.get("task_status") not in ("SIMULATION_PASS", "PASS"):
                        rejected.append(k)
                        continue
                    if (
                        not opt.check
                        and not (
                            job[1]
                            / (
                                "native_5ms.csv"
                                if r["expert"] == "wheel_lift"
                                else "native_1ms.csv"
                            )
                        ).exists()
                    ):
                        continue
                    fresh = audit(r, base, job, config[k])
                    if record and any(
                        fresh[name] != record[name]
                        for name in fresh
                        if name != "audit_version"
                    ):
                        raise ValueError("recheck mismatch " + k)
                    record = fresh
                    if k in confirmed and confirmed[k]["proof"] != record["proof"]:
                        raise ValueError("reference delivery mismatch " + k)
                    print("PASS", ix + 1, k, record["samples"], flush=True)
                h = record["trajectory_sha256"]
                if record["episode_id"] != k or hashes.get(h, k) != k:
                    raise ValueError("identity conflict " + k)
                hashes[h] = k
                if not out.exists():
                    shallow.write(out, record)
                entries[k] = record["samples"]
                known += 1
            print(
                "Independent checks including confirmed",
                known,
                "native ineligible",
                rejected,
                flush=True,
            )
            if not opt.follow or len(confirmed) + len(set(rejected)) >= len(rows):
                break
            time.sleep(45)


if __name__ == "__main__":
    main()
