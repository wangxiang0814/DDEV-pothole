"""R3 spatial lip feedforward for the unchanged load/traction allocator."""

from dataclasses import dataclass, asdict
from math import isfinite, sqrt
import numpy as np
from .adaptive_speed import AdaptiveSpeedStrategy
from .controller import WHEELS


@dataclass(frozen=True)
class LipPreview:
    gain: float = 1.02
    lead_s: float = 0.065
    peak_fraction: float = 0.88
    build_s: float = 0.21
    patch_m: float = 0.012
    nominal_fraction: float = 0.62
    start_depth_m: float = 0.05
    full_depth_m: float = 0.065
    speed_trim_start: float = 1.12
    speed_trim_end: float = 1.50
    ceiling_nm: float = 1080.0

    def __post_init__(self):
        if not all(isfinite(v) and v >= 0 for v in asdict(self).values()):
            raise ValueError("invalid preview settings")
        if not (
            0 < self.peak_fraction <= 1
            and 0 <= self.nominal_fraction <= 1
            and self.full_depth_m > self.start_depth_m
            and self.patch_m > 0
            and self.speed_trim_end > self.speed_trim_start >= 1
        ):
            raise ValueError("invalid preview range")


def forecast(p, scene, stations, lateral, radii, load, nominal, speed, reference,
             *, front_timing=None):
    """Predict force moment at the lip from geometry and delayed observations only."""
    depth = scene["depth_m"]
    r = np.asarray(radii)
    distance = scene["start_station_m"] + scene["length_m"] - stations
    # Circle/top-edge intersection. Advance the ramp to allow drive slew.
    reach = np.sqrt(np.maximum(0.0, (2.0 * r - depth) * depth))
    peak = p.peak_fraction * reach
    build = p.patch_m + p.build_s * reference
    remaining = distance - p.lead_s * max(0.0, speed)
    if front_timing is not None:
        # WHEELS is ordered FL, FR, RL, RR. Keep the rear ramp unchanged.
        peak[:2] = front_timing.peak_fraction * reach[:2]
        remaining[:2] = distance[:2] - front_timing.lead_s * max(0.0, speed)
    ramp = np.clip(1.0 - (remaining - peak) / build, 0.0, 1.0)
    lever = np.clip(remaining, 0.0, peak)
    support = (1.0 - p.nominal_fraction) * np.maximum(
        load, 0.0
    ) + p.nominal_fraction * nominal
    trim = np.clip(
        (p.speed_trim_end - speed / reference)
        / (p.speed_trim_end - p.speed_trim_start),
        0.0,
        1.0,
    )
    covered = (
        abs(lateral - scene["center_y_m"])
        < scene["width_m"] / 2 - scene["edge_transition_m"]
    )
    torque = p.gain * support * lever * ramp * trim * covered
    return torque * min(1.0, p.ceiling_nm / max(1.0, float(torque.sum())))


class PreviewStrategy(AdaptiveSpeedStrategy):
    def __init__(self, options):
        super().__init__()
        self.preview = LipPreview(**options)
        self.front_timing = None

    def blend(self):
        if (
            self.phase != "CROSSING"
            or self.stop_latched
            or not self.config.traction_priority
            or not self.config.edge_speed_kph
            or self.speed_reference <= 0.0
            or self.config.mode not in ("traction", "full")
        ):
            return 0.0
        p = self.preview
        return float(
            np.clip(
                (self.scene["depth_m"] - p.start_depth_m)
                / (p.full_depth_m - p.start_depth_m),
                0.0,
                1.0,
            )
        )

    def _climb_assist_weight(self, speed):
        return (1.0 - self.blend()) * super()._climb_assist_weight(speed)

    def _drive_request(self, total, grade_torque, x, dt):
        fraction = self.blend()
        extra = np.zeros(4)
        if fraction:
            field = lambda key, suffix="": np.array(
                [x[key + w + suffix] for w in WHEELS]
            )
            extra = fraction * forecast(
                self.preview,
                self.scene,
                field("X_"),
                field("Y_"),
                np.clip(field("RRE_", "i"), 0.18, 0.30),
                self.filtered_load,
                self.fz0,
                x["Vx"],
                self.speed_reference,
                front_timing=self.front_timing,
            )
        request = super()._drive_request(
            total + float(extra.sum()), grade_torque, x, dt
        )
        self.event_record.update(lip_preview_nm=extra.tolist(), lip_blend=fraction)
        return request
