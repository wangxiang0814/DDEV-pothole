"""Versioned transition contract for the TruckSim stepwise API."""
import math

import numpy as np

from ddevsim.units import CHANNEL_UNITS, UNVERIFIED, si_factor

SCHEMA_VERSION = 1
WHEELS = ("FL", "FR", "RL", "RR")
ACTION_NAMES = tuple("torque_" + w + "_nm" for w in WHEELS) + tuple(
    "suspension_" + w + "_n" for w in WHEELS
) + ("steering_wheel_rad",)


def channel_schema(import_names, export_names):
    """Record actual bound channels; reject unknown units from SI model inputs."""
    if len(import_names) != 9 or tuple(import_names[:8]) != (
        "IMP_MYUSM_L1", "IMP_MYUSM_R1", "IMP_MYUSM_L2", "IMP_MYUSM_R2",
        "IMP_FS_L1", "IMP_FS_R1", "IMP_FS_L2", "IMP_FS_R2",
    ) or import_names[8] != "IMP_STEER_SW":
        raise ValueError("requires verified nine-channel native action order")
    return {
        "schema_version": SCHEMA_VERSION,
        "import_names": list(import_names),
        "export_names": list(export_names),
        "export_units_native": [CHANNEL_UNITS.get(n, "UNKNOWN") for n in export_names],
        "action_names_si": list(ACTION_NAMES),
        "alignment": "state_before, action_on_[t0,t1], state_after",
        "contact_label": "derived_from_CmpT_positive_and_Fz_positive; not native boolean",
    }


def action_to_si(native):
    if len(native) != 9:
        raise ValueError("nine actions required")
    out = np.asarray(native, dtype=np.float64).copy()
    out[8] *= math.pi / 180.0
    if not np.isfinite(out).all():
        raise ValueError("nonfinite action")
    return out


def known_si_columns(export_names):
    return [(i, n, si_factor(n)) for i, n in enumerate(export_names)
            if CHANNEL_UNITS.get(n, UNVERIFIED) != UNVERIFIED]
