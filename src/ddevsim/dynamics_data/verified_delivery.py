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
    if "actuator_trace" in meta:
        trace=p/"actuator.npz"
        spec=meta["actuator_trace"]
        if trace.stat().st_size!=spec["byte_count"] or hashlib.sha256(trace.read_bytes()).hexdigest()!=spec["sha256"]:
            raise ValueError("inconsistent actuator trace "+key)
    if "acceptance_files" in meta:
        for name in ("result.json","run_manifest.json"):
            spec=meta["acceptance_files"][name]
            blob=(p/name).read_bytes()
            if len(blob)!=spec["byte_count"] or hashlib.sha256(blob).hexdigest()!=spec["sha256"]:
                raise ValueError("inconsistent acceptance file "+key+" "+name)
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


def campaign_audit(a, meta, row):
    """Validate stored projections against physical channels, action order and events."""
    import numpy as np
    from types import SimpleNamespace
    from .lift_training import schema, training_arrays

    c = meta["channels"]
    if (
        c != schema(c["export_names"], c["import_names"])
        or row["side"] != meta["side"]
        or row["expert"] != meta["expert_strategy"]
    ):
        raise ValueError("training channel or expert mismatch")
    length, w, d, y, x = row["geometry"]
    center = (
        y if row["side"] == "both" else (63 + y) * (1 if row["side"] == "left" else -1)
    )
    scenario = meta["scenario"]
    if any(
        not np.isclose(scenario[k], v, atol=1e-9, rtol=0)
        for k, v in dict(
            length_m=length / 100,
            width_m=w / 100,
            depth_m=d / 100,
            center_y_m=center / 100,
            start_station_m=x,
            approach_distance_m=x,
            friction=0.7,
        ).items()
    ):
        raise ValueError("wrong campaign geometry")
    if row["expert"] == "shallow_press" and (
        meta["speed_command"]["mode"] != "hold"
        or meta["speed_command"]["target_kph"] != row["target_kph"]
    ):
        raise ValueError("wrong target speed")
    rebuilt = training_arrays(
        SimpleNamespace(arrays=lambda: dict(a)), c["export_names"], scenario
    )
    for name in (
        "state_si",
        "target_next_si",
        "pit_ego",
        "pit_vertices_ego_m",
        "pit_edge_center_x_ego_m",
    ):
        if rebuilt[name].shape != a[name].shape or not np.allclose(
            rebuilt[name], a[name], atol=1e-9, rtol=0
        ):
            raise ValueError("bad projection " + name)
    if not np.array_equal(a["actions_commanded_si"], a["actions_native_si"][:, 0]):
        raise ValueError("applied action mismatch")
    events = meta["phase_events"]
    times = np.array([e["time_s"] for e in events])
    if (
        not len(events)
        or not np.isfinite(times).all()
        or np.any(np.diff(times) <= 0)
        or not np.allclose(
            [e["command_timestamp_s"] for e in events],
            times + 0.0005,
            atol=1e-8,
            rtol=0,
        )
    ):
        raise ValueError("invalid event time")
    ix = np.searchsorted(times, a["t0_s"], side="right") - 1
    for k in ("stage", "phase", "target_wheel"):
        if min(ix) < 0 or not np.array_equal(
            a[k], np.asarray([e[k] for e in events], dtype="S")[ix]
        ):
            raise ValueError("FSM mismatch: " + k)
    h = hashlib.sha256()
    for k in ("state_before_native", "actions_native_si", "state_after_native"):
        h.update(a[k].tobytes())
    return h.hexdigest()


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

    if "sampling" in meta:
        return campaign_audit(a, meta, meta["sampling"])


def attach_evidence(folder, meta, digest, spec):
    """R7 delivery v2 keeps the simulator acceptance documents byte-for-byte."""
    import numpy as np
    from .request_trace import validate_requests

    with np.load(folder / "actuator.npz", allow_pickle=False) as trace:
        validate_requests(trace, meta["samples"], meta["excluded_tail_steps"])
    spec.update(
        request_substeps_native=[meta["samples"], 40, 9],
        request_tail_native=[meta["excluded_tail_steps"], 9],
        request_sample_period_s=0.0005,
        request_source="physical pre-E1",
    )
    files = {}
    for name in ("result.json", "run_manifest.json"):
        path = folder / name
        if path.is_symlink() or not path.is_file():
            raise ValueError("invalid acceptance path " + name)
        files[name] = dict(sha256=sha256_file(path), byte_count=path.stat().st_size)
    manifest = json.loads((folder / "run_manifest.json").read_text(encoding="utf8"))
    result = json.loads((folder / "result.json").read_text(encoding="utf8"))
    if (
        manifest["strategy_id"] != meta["expert_strategy"]
        or manifest["run_status"] != "COMPLETED"
        or manifest["task_status"] != meta["task_status"]
        or not result["engineering"]["passed"]
    ):
        raise ValueError("inconsistent acceptance documents")
    if meta["expert_strategy"] == "shallow_press":
        if (
            manifest["training_npz_sha256"] != digest
            or manifest["training_json_sha256"] != sha256_file(folder / "training.json")
            or manifest["result_sha256"] != files["result.json"]["sha256"]
            or not result["expert_training"]["eligible"]
        ):
            raise ValueError("shallow acceptance evidence mismatch")
    elif (
        manifest["run_id"] != meta["episode_id"]
        or result["scenario"] != meta["scenario"]
        or result["engineering"] != meta["dynamic_plant"]["engineering"]
    ):
        raise ValueError("lift acceptance evidence mismatch")
    if "acceptance_files" in meta and files != meta["acceptance_files"]:
        raise ValueError("acceptance evidence changed")
    meta.update(acceptance_files=files, delivery_version=2)
    meta["provenance"].update(
        run_manifest_sha256=files["run_manifest.json"]["sha256"],
        result_sha256=files["result.json"]["sha256"],
    )


def prepare(folder, episode, expected_sha, *, sampling=None, actuator_sha=None):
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
    if sampling is not None:
        trace = folder / "actuator.npz"
        if trace.is_symlink() or sha256_file(trace) != actuator_sha:
            raise ValueError("local actuator trace changed")
        spec = dict(
            sha256=actuator_sha,
            byte_count=trace.stat().st_size,
            filename="actuator.npz",
            action_units=["N*m"] * 4 + ["N"] * 4 + ["deg"],
            alignment="first samples rows at t0_s; optional partial tail excluded",
        )
        if sampling.get("revision") == "r7_lhs2048_v1":
            attach_evidence(folder, meta, digest, spec)
        if "sampling" in meta and (
            meta["sampling"] != sampling or meta["actuator_trace"] != spec
        ):
            raise ValueError("changed sampling metadata")
        meta.update(sampling=sampling, actuator_trace=spec)
    trajectory = audit_capture(data, meta)
    if sampling is not None:
        if not trajectory or meta.get("trajectory_sha256", trajectory) != trajectory:
            raise ValueError("trajectory digest mismatch")
        meta["trajectory_sha256"] = trajectory
    header = dict(remote_metadata(meta), sha256=digest, byte_count=data.stat().st_size)
    proof = hashlib.sha256(
        json.dumps(header, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    return header["episode_id"], data, meta, proof


def deliver(records, destination, *, workers=1):
    """Check the destination first. A conflict never triggers overwrite or log release."""
    expected = {key: proof for key, _, _, proof in records}
    if not records or len(expected) != len(records):
        raise ValueError("empty group or duplicate remote ID")
    existing = readback(expected, **destination)
    if any(expected.get(k) != v for k, v in existing.items()):
        raise ValueError("remote data/metadata conflict")

    def send(record):
        key, data, meta, _ = record
        upload(data, meta, **destination)
        print("[uploaded]", key, flush=True)

    pending = [r for r in records if r[0] not in existing]
    if workers > 1 and len(pending) > 1:
        from concurrent.futures import ThreadPoolExecutor

        with ThreadPoolExecutor(min(workers, len(pending))) as pool:
            list(pool.map(send, pending))
    else:
        for record in pending:
            send(record)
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
