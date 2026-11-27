"""Audit supplemental lift episodes against the original batch and server receipts."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def trajectory_hash(path):
    digest = hashlib.sha256()
    with np.load(path, allow_pickle=False) as episode:
        for name in ("t0_s", "t1_s", "state_before_native", "actions_native_si", "state_after_native"):
            values = np.ascontiguousarray(episode[name], dtype="<f8")
            digest.update(str(values.shape).encode("ascii"))
            digest.update(values.tobytes())
    return digest.hexdigest()


def audit(batch_id, previous, host):
    def entries(name):
        return read(ROOT / "runs" / "_batches" / name / "training_batch.json")["episodes"]

    old = entries(previous)
    current = entries(batch_id)
    completed = {key: value for key, value in current.items() if value.get("samples")}
    old_hashes = {trajectory_hash(Path(entry["local"]) / "training.npz")
                  for entry in old.values() if entry.get("samples")}
    old_scenes = {tuple(read(Path(entry["local"]) / "training_batch_metadata.json")["mirror_group"])
                  for entry in old.values() if entry.get("samples")}
    remote = """
import hashlib, json, pathlib, sys
root = pathlib.Path('/home/ps/wangxiang/ddev-dynamics/datasets/raw/wheel_lift_50hz')
print(json.dumps({p.parent.name: hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in root.glob(sys.argv[1] + '_*/training.npz')
                  if (p.parent/'training.json').is_file()}))
"""
    import shlex
    checksums = json.loads(subprocess.check_output(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", host,
         "python3 -c " + shlex.quote(remote) + " " + shlex.quote(batch_id)], timeout=120))
    groups = {}
    issues = {}
    for key, entry in completed.items():
        base = Path(entry["local"])
        meta = read(base / "training_batch_metadata.json")
        group = tuple(meta["mirror_group"])
        side = meta["scenario"]["side"]
        pair = groups.setdefault(group, {})
        problems = []
        if group in old_scenes or side in pair:
            problems.append("duplicate scene")
        pair[side] = key
        digest = trajectory_hash(base / "training.npz")
        if digest in old_hashes:
            problems.append("duplicate trajectory")
        old_hashes.add(digest)
        if checksums.get(key) != entry["local_sha256"]:
            problems.append("missing or different server file")
        if not entry["mission_pass"]:
            problems.append("mission failed")
        if problems:
            issues[key] = problems
    pairs = [pair for pair in groups.values() if set(pair) == {"left", "right"}
             and not any(key in issues for key in pair.values())]
    return dict(planned=256, captured=len(completed), server=len(checksums),
                valid_pairs=len(pairs), valid_episodes=2 * len(pairs),
                quality_pass=sum(bool(e.get("imitation_trainable")) for e in completed.values()),
                issues=issues)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch-id", default="lift_v2")
    parser.add_argument("--previous", default="lift_v1")
    parser.add_argument("--ssh-host", default="ddev-pi")
    args = parser.parse_args()
    report = audit(args.batch_id, args.previous, args.ssh_host)
    print(json.dumps(report, indent=2))
    sys.exit(report["valid_episodes"] != report["planned"])
