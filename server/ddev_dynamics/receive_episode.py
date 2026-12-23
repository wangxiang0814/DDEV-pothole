"""SSH stdin receiver: atomic, checked HDF5 episodes on Ubuntu."""
import hashlib
import io
import json
import os
from pathlib import Path
import re
import sys
import uuid

import h5py
import numpy as np


def receive(stream, root):
    line = stream.readline(65536)
    meta = json.loads(line)
    episode_id = meta["episode_id"]
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,95}", episode_id):
        raise ValueError("invalid episode_id")
    size = int(meta["byte_count"])
    if not 0 < size <= 128_000_000:
        raise ValueError("invalid payload size")
    data = stream.read(size)
    if len(data) != size or stream.read(1):
        raise ValueError("truncated or trailing payload")
    digest = hashlib.sha256(data).hexdigest()
    if digest != meta["sha256"]:
        raise ValueError("payload SHA256 mismatch")
    with np.load(io.BytesIO(data), allow_pickle=False) as z:
        required = ("t0_s", "t1_s", "state_before_native", "actions_commanded_si", "state_after_native")
        if set(z.files) != set(required):
            raise ValueError("schema fields mismatch")
        arrays = {name: z[name] for name in required}
    n = len(arrays["t0_s"])
    if not n or any(len(v) != n or not np.isfinite(v).all() for v in arrays.values()):
        raise ValueError("length or finite check failed")
    if arrays["actions_commanded_si"].shape != (n, 9):
        raise ValueError("action shape mismatch")
    exports = meta["channels"]["export_names"]
    if meta["channels"].get("schema_version") != 1 or len(meta["channels"].get("export_units_native", [])) != len(exports):
        raise ValueError("channel schema or units mismatch")
    if arrays["state_before_native"].shape != (n, len(exports)) or arrays["state_after_native"].shape != (n, len(exports)):
        raise ValueError("state shape mismatch")
    t0, t1 = arrays["t0_s"], arrays["t1_s"]
    if not np.all(t1 > t0) or not np.all(np.diff(t0) > 0) or not np.all(t0[1:] >= t1[:-1] - 1e-9):
        raise ValueError("time alignment invalid")
    root = Path(root)
    target_dir = root / "datasets" / "raw" / "episodes"
    target_dir.mkdir(parents=True, exist_ok=True)
    target = target_dir / (episode_id + ".h5")
    if target.exists():
        with h5py.File(target, "r") as prior:
            if prior.attrs["sha256"] != digest:
                raise ValueError("episode ID collision")
        return dict(status="duplicate", episode_id=episode_id, sha256=digest, samples=n)
    temp = target_dir / ("." + episode_id + "." + uuid.uuid4().hex + ".part")
    try:
        with h5py.File(temp, "w") as out:
            out.attrs["sha256"] = digest
            out.attrs["metadata_json"] = json.dumps(meta, ensure_ascii=False)
            for name, array in arrays.items():
                out.create_dataset(name, data=array, compression="gzip", shuffle=True)
            out.flush()
        with temp.open("r+b") as persisted:
            os.fsync(persisted.fileno())
        try:
            os.link(temp, target)
        except FileExistsError:
            with h5py.File(target, "r") as prior:
                if prior.attrs["sha256"] != digest:
                    raise ValueError("episode ID collision")
            return dict(status="duplicate", episode_id=episode_id, sha256=digest, samples=n)
        # Windows cannot open a directory with os.open for fsync. The HDF5
        # file is flushed before the atomic link on both platforms.
        if os.name != "nt":
            directory_fd = os.open(target_dir, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
    finally:
        if temp.exists():
            temp.unlink()
    return dict(status="stored", episode_id=episode_id, sha256=digest, samples=n, bytes=target.stat().st_size)


if __name__ == "__main__":
    try:
        result = receive(sys.stdin.buffer, os.environ.get("DDEV_DYNAMICS_ROOT", str(Path(__file__).resolve().parents[2])))
        print(json.dumps(result), flush=True)
    except Exception as exc:
        print(type(exc).__name__ + ": " + str(exc), file=sys.stderr, flush=True)
        sys.exit(1)
