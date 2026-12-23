"""Constant commanded speed with the R5 contact, torque, and parking constraints."""

import numpy as np
from .lip_preview import PreviewStrategy
from .controller import WHEELS

REVISION = "tandem_speed_hold_v1"


class SpeedHoldStrategy(PreviewStrategy):
    """Retain tire protection and preview while closing the cruise dead band."""

    def _running_target(self, xs):
        self.ceiling = self.config.crossing_kph / 3.6
        return self.ceiling

    def _speed_torque(self, speed, dt):
        if self.stop_latched or self.phase in ("APPROACH", "LEVELING", "RUNOUT"):
            self.hold_bias = 0.0
            return super()._speed_torque(speed, dt)
        # Bounded leaky integration avoids winding up at a traction-limited lip.
        error = self.speed_reference - speed
        bias = getattr(self, "hold_bias", 0.0)
        self.hold_bias = float(
            np.clip(bias + dt * (4 * self.config.speed_ki * error - bias), -40.0, 40.0)
        )
        boost = 1750.0 * max(0.0, 0.83 * self.speed_reference - speed)
        return float(
            np.clip(
                30.0 + self.hold_bias + 1.75 * self.config.speed_kp * error + boost,
                -350.0,
                1000.0,
            )
        )


def assess_hold(result, values, scene, config, diagnostics):
    """Require a constant setpoint and score real velocity over the whole passage."""
    t = values["time_s"]
    xs = np.column_stack([values["exp_X_" + w] for w in WHEELS])
    start = scene["start_station_m"]
    mask = (
        (t >= config.settle_s)
        & (xs[:, :2].max(axis=1) > start - 0.5)
        & (xs[:, 2:].min(axis=1) < start + scene["length_m"] + 0.6)
    )
    speed = values["exp_Vx"][mask]  # native km/h
    goal = config.crossing_kph
    ok = bool(
        speed.size
        and result["criteria"]["event_diagnostics_complete"]
        and np.isfinite(speed).all()
    )
    peak = p95 = mae = ref_error = entry = None
    if ok:
        ts = np.array([r["time_s"] for r in diagnostics])
        ref = np.array([r["speed_reference_m_s"] for r in diagnostics]) * 3.6
        at = np.searchsorted(ts, t[mask] + 1e-9, side="right") - 1
        ok = bool(at.min() >= 0 and ts[-1] >= t[mask][-1])
        if ok:
            ref_error = float(abs(ref[at] - goal).max())
            error = abs(speed - goal)
            peak, p95, mae, entry = (
                float(error.max()),
                float(np.percentile(error, 95)),
                float(error.mean()),
                float(error[0]),
            )
    # Same peak and P95 limits as fixed_speed_v1, with an added mean-error check.
    p95_limit = max(0.35, 0.10 * goal)
    peak_limit = max(0.75, 0.20 * goal)
    mae_limit = max(0.12, 0.05 * goal)
    result["criteria"].update(
        hold_reference=ok and ref_error <= 0.05,
        hold_entry=ok and entry <= p95_limit,
        hold_tracking=ok
        and p95 <= p95_limit
        and peak <= peak_limit
        and mae <= mae_limit,
    )
    result["metrics"].update(
        hold_target_kph=goal,
        hold_reference_peak_error_kph=ref_error,
        hold_peak_error_kph=peak,
        hold_p95_error_kph=p95,
        hold_mae_kph=mae,
        hold_entry_error_kph=entry,
        hold_peak_limit_kph=peak_limit,
        hold_p95_limit_kph=p95_limit,
        hold_mae_limit_kph=mae_limit,
    )
    passed = all(result["criteria"].values())
    result.update(
        status="SIMULATION_PASS" if passed else "FAIL",
        simulation_pass=passed,
        assessment_revision=REVISION,
        scope="CONSTANT_SPEED_TRACTION_SCREEN",
    )
