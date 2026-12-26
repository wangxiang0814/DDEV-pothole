"""Persist a local training episode on the configured SSH host and verify its digest."""
import hashlib
import json
import re
import shlex
import subprocess

# Run with the server's standard Python, independent of the legacy 100 Hz receiver.
RECEIVER = """
import hashlib, json, os, pathlib, re, shutil, sys, tempfile
root = pathlib.Path(sys.argv[1])
header = json.loads(sys.stdin.buffer.readline())
episode_id = header["episode_id"]
if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,95}", episode_id):
    raise ValueError("invalid episode ID")
root.mkdir(parents=True, exist_ok=True)
target = root / episode_id
staging = pathlib.Path(tempfile.mkdtemp(prefix=".incoming-", dir=root))
try:
    files = [("training.npz",header)]
    if "actuator_trace" in header:
        files.append(("actuator.npz",header["actuator_trace"]))
    if "acceptance_files" in header:
        for name in ("result.json","run_manifest.json"):
            files.append((name,header["acceptance_files"][name]))
    for name,spec in files:
        digest = hashlib.sha256()
        remaining = spec["byte_count"]
        if not isinstance(remaining,int) or remaining <= 0:
            raise ValueError("invalid upload length")
        with (staging / name).open("wb") as out:
            while remaining:
                chunk=sys.stdin.buffer.read(min(remaining,1024*1024))
                if not chunk:
                    raise ValueError("truncated payload")
                out.write(chunk)
                digest.update(chunk)
                remaining-=len(chunk)
            out.flush()
            os.fsync(out.fileno())
        if digest.hexdigest()!=spec["sha256"]:
            raise ValueError("payload digest mismatch")
    if sys.stdin.buffer.read(1):
        raise ValueError("unexpected upload length")
    with (staging / "training.json").open("w", encoding="utf-8") as out:
        json.dump(header, out, ensure_ascii=False, indent=2)
        out.flush()
        os.fsync(out.fileno())
    for directory in (staging,):
        fd = os.open(directory, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    try:
        staging.rename(target)
        status = "stored"
    except OSError:
        prior = json.loads((target / "training.json").read_text())
        if prior != header or any(hashlib.sha256((target/name).read_bytes()).hexdigest()!=spec["sha256"]
                                  for name,spec in files):
            raise ValueError("server episode ID already contains different data")
        status = "duplicate"
    fd = os.open(root, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
    print(json.dumps(dict(status=status, sha256=header["sha256"], episode_id=episode_id,
                          target=str(target))))
finally:
    if staging.exists():
        shutil.rmtree(staging)
"""


# Prefixes are the discovery contract in the installed DeepONet reader.
# The shallow v2 prefix labels its data format, R5 labels the contact baseline.
_PREFIX = {"wheel_lift": "lift_v", "shallow_press": "shallow_mf52_prod_v2_"}
_DEFAULT = {"wheel_lift": "lift_v5_", "shallow_press": "shallow_mf52_prod_v2_r5_"}


def remote_episode_id(episode_id, strategy):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,95}", episode_id):
        raise ValueError("invalid episode ID")
    if episode_id.startswith(_PREFIX[strategy]):
        return episode_id
    proposed = _DEFAULT[strategy] + episode_id
    if len(proposed) <= 96:
        return proposed
    return proposed[:63] + "_" + hashlib.sha256(episode_id.encode()).hexdigest()[:32]


def remote_metadata(metadata):
    local = metadata["episode_id"]
    server = remote_episode_id(local, metadata["expert_strategy"])
    if server == local:
        return metadata
    return dict(metadata, episode_id=server, local_episode_id=local)


def upload(path, metadata, *, host, remote_dir, remote_python):
    metadata = remote_metadata(metadata)
    data = path.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    header = dict(metadata, sha256=digest, byte_count=len(data))
    if "actuator_trace" in header:
        trace=path.with_name("actuator.npz").read_bytes()
        spec=header["actuator_trace"]
        if len(trace)!=spec["byte_count"] or hashlib.sha256(trace).hexdigest()!=spec["sha256"]:
            raise ValueError("actuator archive changed")
        data+=trace
    if "acceptance_files" in header:
        for name in ("result.json","run_manifest.json"):
            blob = path.with_name(name).read_bytes()
            spec = header["acceptance_files"][name]
            if len(blob)!=spec["byte_count"] or hashlib.sha256(blob).hexdigest()!=spec["sha256"]:
                raise ValueError("acceptance file changed: "+name)
            data += blob
    command = shlex.join([remote_python, "-c", RECEIVER, remote_dir])
    result = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
                             host, command], input=json.dumps(header, ensure_ascii=True).encode() + b"\n" + data,
                            capture_output=True, timeout=600)
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors="replace")[-1600:])
    ack = json.loads(result.stdout)
    if (ack.get("sha256") != digest or ack.get("episode_id") != metadata["episode_id"]
            or ack.get("status") not in ("stored", "duplicate")):
        raise RuntimeError("invalid server upload acknowledgement")
    return ack
