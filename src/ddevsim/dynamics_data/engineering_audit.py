"""Check the actuator trace against the exact episode before indexing E1 data."""
from pathlib import Path
import hashlib
import numpy as np

from ddevsim.vehicle_profiles import engineering
from ddevsim.vehicle_profiles.mf52 import TIRE_SHA256, verify_dynamic_plant


def validate_actuation(run, record):
    model = Path(run) / 'model'
    spec = engineering.PROFILES['e1']
    digest = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
    plant = record['plant']
    if (record['profile'] != 'e1' or not record['passed'] or not all(record['checks'].values())
            or record['vehicle_key'] != engineering.fingerprint(model, spec)
            or digest(engineering.__file__) != record['implementation_sha256']
            or digest(model/'tire_comparison.tir') != TIRE_SHA256
            or plant != verify_dynamic_plant(model, plant)):
        raise ValueError('incompatible E1 dynamics or solver evidence')
    trace = Path(run)/'actuator.npz'
    with np.load(trace, allow_pickle=False) as diag, np.load(Path(run)/'training.npz', allow_pickle=False) as data:
        t = data['t0_s']
        n = len(t)
        # A partial final window is deliberately absent from the training data.
        if (not n or len(diag['t0_s']) not in (n, n+1)
                or not np.allclose(t, diag['t0_s'][:n], atol=1e-8, rtol=0)
                or not all(np.isfinite(diag[k]).all() for k in diag.files)):
            raise ValueError('invalid E1 telemetry or clock')
        applied = diag['applied_native'][:n].copy()
        applied[:,8] = np.deg2rad(applied[:,8])
        actions = data['actions_native_si']
        if (actions.shape != (n,40,9) or not np.isfinite(actions).all()
                or not np.allclose(applied, actions[:,0], atol=1e-9, rtol=0)
                or not np.array_equal(data['actions_commanded_si'], actions[:,0])
                or not np.allclose(data['actions_mean_si'], actions.mean(axis=1))
                or not np.array_equal(data['state_before_native'][1:], data['state_after_native'][:-1])):
            raise ValueError('E1 state and applied inputs are not aligned')
    return digest(trace)
