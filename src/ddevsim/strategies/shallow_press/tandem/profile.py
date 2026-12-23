"""Immutable versioned presets. All torque limits and vehicle parameters stay in E1."""

from dataclasses import asdict, replace
from ddevsim.vehicle_profiles.tandem.identity import recipe as recipe
from ..lip_preview import LipPreview

SINGLE = LipPreview(gain=1.1, lead_s=0.035, build_s=0.17)
WIDE_4 = replace(SINGLE, start_depth_m=0.025, full_depth_m=0.04)
WIDE_6 = replace(
    WIDE_4, lead_s=0.071, gain=1.09, speed_trim_start=1.3, speed_trim_end=1.6
)


def tuning(case, depth):
    if case not in ("right_track", "left_track", "wide"):
        raise ValueError("unknown pit case")
    if case != "wide":
        return SINGLE
    # Reduce premature front axle spin-up before the 4 cm wide exit lip.
    if 0.03 < depth < 0.05:
        weight = 1.0 - abs(depth - 0.04) / 0.01
        base = WIDE_4 if depth <= 0.04 else _wide(depth)
        return replace(base, gain=base.gain - 0.20 * weight)
    return _wide(depth)


def _wide(depth):
    if depth <= 0.04:
        return WIDE_4
    if depth >= 0.06:
        return WIDE_6
    alpha = (depth - 0.04) / 0.02
    a, b = asdict(WIDE_4), asdict(WIDE_6)
    return LipPreview(**{k: a[k] + alpha * (b[k] - a[k]) for k in a})
