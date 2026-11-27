"""Reuse the configured OpenSSH ddev-pi transport, with no local spool."""
import hashlib
import io
import json
import os
from pathlib import PurePosixPath
import shlex
import subprocess

import numpy as np


def completed_episode_ids(*, ssh_host=None, receiver=None):
    host = ssh_host or os.environ.get("DDEV_DYNAMICS_SSH_HOST", "ddev-pi")
    remote = receiver or os.environ.get("DDEV_DYNAMICS_RECEIVER")
    remote_python = os.environ.get("DDEV_DYNAMICS_REMOTE_PYTHON")
    if not remote or not remote_python:
        raise ValueError("remote receiver and Python environment must be configured")
    directory = str(PurePosixPath(remote).parents[2] / "datasets" / "raw" / "episodes")
    code = "import json,pathlib; print(json.dumps([p.stem for p in pathlib.Path(" + repr(directory) + ").glob('*.h5')]))"
    result = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
                             host, shlex.quote(remote_python) + " -c " + shlex.quote(code)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=40)
    if result.returncode:
        raise RuntimeError("cannot query completed episodes: " + result.stderr.decode(errors="replace")[-1000:])
    return set(json.loads(result.stdout))


def send_episode(arrays, metadata, *, ssh_host=None, receiver=None, max_bytes=128_000_000):
    host = ssh_host or os.environ.get("DDEV_DYNAMICS_SSH_HOST", "ddev-pi")
    remote = receiver or os.environ.get("DDEV_DYNAMICS_RECEIVER")
    remote_python = os.environ.get("DDEV_DYNAMICS_REMOTE_PYTHON")
    if not remote:
        raise ValueError("DDEV_DYNAMICS_RECEIVER must name deployed receiver script")
    if not remote_python:
        raise ValueError("DDEV_DYNAMICS_REMOTE_PYTHON must name server Python with h5py")
    payload = io.BytesIO()
    np.savez_compressed(payload, **arrays)
    data = payload.getvalue()
    if len(data) > max_bytes:
        raise BufferError("episode exceeds RAM transfer limit")
    digest = hashlib.sha256(data).hexdigest()
    header = dict(metadata, sha256=digest, byte_count=len(data))
    wire = json.dumps(header, ensure_ascii=True, separators=(",", ":")).encode() + b"\n" + data
    result = subprocess.run(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", host,
         remote_python + " " + remote], input=wire, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE, timeout=600, check=False,
    )
    if result.returncode:
        raise RuntimeError("SSH receiver failed: " + result.stderr.decode(errors="replace")[-1000:])
    ack = json.loads(result.stdout.decode())
    if ack.get("sha256") != digest or ack.get("status") not in ("stored", "duplicate"):
        raise RuntimeError("invalid server persistence acknowledgement")
    return ack
