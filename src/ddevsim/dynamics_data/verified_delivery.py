"""Verified 50 Hz delivery and reversible compression of redundant QA logs."""

import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import zipfile
from .lift_upload import remote_metadata, upload
from ddevsim.runtime.run_workspace import sha256_file

READBACK = """
from pathlib import Path
import json,sys,hashlib,re
root=Path(sys.argv[1])
rows={}
for key in json.load(sys.stdin):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}',key):
        raise ValueError('invalid id')
    p=root/key
    if not p.exists():continue
    meta=json.loads((p/'training.json').read_text(encoding='utf8'))
    data=p/'training.npz'
    h=hashlib.sha256()
    with data.open('rb') as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    if meta['episode_id']!=key or meta['sha256']!=h.hexdigest() or meta['byte_count']!=data.stat().st_size:
        raise ValueError('inconsistent remote episode '+key)
    rows[key]=hashlib.sha256(json.dumps(meta,sort_keys=True,allow_nan=False).encode()).hexdigest()
print(json.dumps(rows))
"""


def readback(keys, *, host, remote_dir, remote_python):
    command = shlex.join([remote_python, "-c", READBACK, remote_dir])
    r = subprocess.run(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", host, command],
        input=json.dumps(list(keys)),
        text=True,
        encoding="utf8",
        capture_output=True,
        timeout=600,
    )
    if r.returncode:
        raise RuntimeError(r.stderr[-1000:])
    return json.loads(r.stdout)


def audit_capture(data, meta):
    """Validate the actual intervals and physical labels before accepting a checksum."""
    import numpy as np

    n = meta["samples"]
    dims = {
        "state_si": (23,),
        "target_next_si": (18,),
        "pit_ego": (8,),
        "actions_native_si": (40, 9),
        "actions_commanded_si": (9,),
        "actions_mean_si": (9,),
        "state_before_native": (133,),
        "state_after_native": (133,),
        "stage": (),
        "target_wheel": (),
        "phase": (),
        "t0_s": (),
        "t1_s": (),
    }
    if n < 2 or meta["native_step_s"] != 0.0005 or meta["sample_period_s"] != 0.02:
        raise ValueError("invalid capture rate")
    with np.load(data, allow_pickle=False) as f:
        a = {k: f[k] for k in f.files}
    if any(a[k].shape != (n, *s) for k, s in dims.items()) or any(
        not np.isfinite(x).all() for x in a.values() if x.dtype.kind == "f"
    ):
        raise ValueError("channel shape or finite check")

    def same(x, y):
        return np.allclose(x, y, rtol=0, atol=1e-8)

    if not (
        same(a["t1_s"] - a["t0_s"], 0.02)
        and same(a["t1_s"][:-1], a["t0_s"][1:])
        and np.array_equal(a["state_after_native"][:-1], a["state_before_native"][1:])
        and same(a["actions_mean_si"], a["actions_native_si"].mean(axis=1))
    ):
        raise ValueError("state/action misalignment")
    pit = a["pit_ego"]
    scene = meta["scenario"]
    if not (
        same(pit[:, :3], [scene[k] for k in ("length_m", "width_m", "depth_m")])
        and same(pit[:, 6], np.hypot(pit[:, 3], pit[:, 4]))
        and same(pit[:, 7], np.arctan2(pit[:, 4], pit[:, 3]))
    ):
        raise ValueError("inconsistent relative scene")
    side = meta["side"]
    labels = {
        "left": {(b"front", b"FL"), (b"rear", b"RL")},
        "right": {(b"front", b"FR"), (b"rear", b"RR")},
        "both": set(),
    }
    actual = {(s, w) for s, w in zip(a["stage"], a["target_wheel"]) if w}
    if (
        labels[side] != actual
        or b"" in set(a["phase"])
        or not {b"front", b"rear"} <= set(a["stage"])
    ):
        raise ValueError("physical phase labels")


def prepare(folder, episode, expected_sha):
    meta = json.loads(
        (folder / "training_batch_metadata.json").read_text(encoding="utf8")
    )
    if meta["episode_id"] != episode or not all(
        meta.get(k) is True
        for k in (
            "mission_pass",
            "full_quality_pass",
            "imitation_trainable",
            "dynamics_candidate",
        )
    ):
        raise ValueError("not an eligible expert capture: " + episode)
    data = folder / "training.npz"
    digest = sha256_file(data)
    if digest != expected_sha:
        raise ValueError("local archive changed: " + episode)
    audit_capture(data, meta)
    header = dict(remote_metadata(meta), sha256=digest, byte_count=data.stat().st_size)
    proof = hashlib.sha256(
        json.dumps(header, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    return header["episode_id"], data, meta, proof


def deliver(records, destination):
    """Check the destination first. A conflict never triggers overwrite or log release."""
    expected = {key: proof for key, _, _, proof in records}
    if not records or len(expected) != len(records):
        raise ValueError("empty group or duplicate remote ID")
    existing = readback(expected, **destination)
    if any(expected.get(k) != v for k, v in existing.items()):
        raise ValueError("remote data/metadata conflict")
    for key, data, meta, proof in records:
        if key not in existing:
            upload(data, meta, **destination)
            print("[uploaded]", key, flush=True)
    if readback(expected, **destination) != expected:
        raise ValueError("incomplete remote readback")
    return expected


LOGS = (
    "native_1ms.csv",
    "native_5ms.csv",
    "control_intervals.csv",
    "control_diagnostics.json",
    "front_control_20ms.csv",
    "rear_control_20ms.csv",
    "front_observed_20ms.csv",
    "rear_observed_20ms.csv",
)


def archive_logs(folder, root):
    """Only caller-confirmed, uploaded groups. Keep a local lossless copy."""
    root = Path(root).resolve(strict=True)
    folder = Path(folder)
    if (
        folder.resolve(strict=True) != folder.absolute()
        or root.name != "runs"
        or folder.parents[2] != root
        or folder.parent.parent.name not in {"wheel_lift", "shallow_press"}
    ):
        raise ValueError("unsafe episode directory")
    archive = folder / "verified_logs.zip"
    paths = [folder / n for n in LOGS if (folder / n).is_file()]
    if any(p.resolve() != p or p.is_symlink() for p in paths + [archive]):
        raise ValueError("linked file")
    if not paths:
        return 0
    digest = {p.name: sha256_file(p) for p in paths}
    if not archive.exists():
        import tempfile

        with tempfile.NamedTemporaryFile(
            dir=folder, delete=False, suffix=".part"
        ) as stream:
            tmp = Path(stream.name)
            with zipfile.ZipFile(
                stream, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=3
            ) as out:
                for p in paths:
                    out.write(p, p.name)
        tmp.rename(archive)
    with zipfile.ZipFile(archive) as z:
        if len(z.namelist()) != len(set(z.namelist())) or not set(z.namelist()) <= set(
            LOGS
        ):
            raise ValueError("unexpected log archive")
        for n in z.namelist():
            h = hashlib.sha256()
            with z.open(n) as src:
                for block in iter(lambda: src.read(1048576), b""):
                    h.update(block)
            if n in digest and digest[n] != h.hexdigest():
                raise ValueError("archived log differs")
        if not digest.keys() <= set(z.namelist()):
            raise ValueError("missing log")
    savings = sum(p.stat().st_size for p in paths) - archive.stat().st_size
    if savings <= 0 and len(paths) == len(z.namelist()):
        return 0
    for p in paths:
        if p.resolve() != p or sha256_file(p) != digest[p.name]:
            raise ValueError("log changed before release")
        p.unlink()
    return max(0, savings)
