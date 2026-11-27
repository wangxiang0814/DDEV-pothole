"""Persist a local training episode on the configured SSH host and verify its digest."""
import hashlib
import json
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
    digest = hashlib.sha256()
    count = 0
    with (staging / "training.npz").open("wb") as out:
        for chunk in iter(lambda: sys.stdin.buffer.read(1024 * 1024), b""):
            count += len(chunk)
            if count > header["byte_count"]:
                raise ValueError("unexpected upload length")
            out.write(chunk)
            digest.update(chunk)
        out.flush()
        os.fsync(out.fileno())
    if count != header["byte_count"] or digest.hexdigest() != header["sha256"]:
        raise ValueError("payload digest mismatch")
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
        stored_digest = hashlib.sha256((target / "training.npz").read_bytes()).hexdigest()
        if prior != header or stored_digest != header["sha256"]:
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


def upload(path, metadata, *, host, remote_dir, remote_python):
    data = path.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    header = dict(metadata, sha256=digest, byte_count=len(data))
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
