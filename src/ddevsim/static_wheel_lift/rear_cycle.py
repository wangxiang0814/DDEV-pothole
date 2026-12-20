"""Measured RR lift and second right-track crossing after FR recovery."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .closed_loop import (CrawlFeedbackConfig, CrawlTorqueFeedback,
                          ScalarLoadFeedback, WheelLoadFilter, front_clearance_guard_m)
from .config import REAR_CYCLE_RUN, RearCycleConfig
from .quintic_trajectory import quintic_step
from .support_geometry import assess_support, _lambda


WHEEL_NAMES = ("FL", "FR", "RL", "RR")
TRUCKSIM_WHEELS = ("L1", "R1", "L2", "R2")
RR_SUPPORT = np.array([0, 1, 2])


@dataclass(frozen=True)
class RearGate:
    ready: bool
    safe: bool
    zmp_lambda_min: float
    com_lambda_min: float
    min_support_n: float
    clearance_m: float


def assess_rear_gate(x: dict[str, float], filtered_loads_n: np.ndarray,
                     config: RearCycleConfig = REAR_CYCLE_RUN) -> RearGate:
    """Use RR's own load/clearance and the FL-FR-RL support triangle."""
    contacts = {name: (x[f"Xctc_{wheel}i"], x[f"Yctc_{wheel}i"])
                for name, wheel in zip(WHEEL_NAMES, TRUCKSIM_WHEELS)}
    com = (x["XCG_TM"], x["YCG_TM"])
    assessment = assess_support(
        contacts, dict(zip(WHEEL_NAMES, filtered_loads_n)), com,
        config.lambda_safe, lifted_corner="RR")
    triangle = tuple(contacts[c] for c in assessment.support_corners)
    com_min = min(_lambda(triangle, com))
    minimum = float(np.min(filtered_loads_n[RR_SUPPORT]))
    clearance = x["Z_R2"] - config.tyre_radius_m
    attitude = max(abs(x["Roll_E"]), abs(x["Pitch"]))
    travel = np.array([x[f"Jnc_{wheel}"] for wheel in TRUCKSIM_WHEELS])
    actuator_safe = (float(np.min(travel)) > config.travel_rebound_abort_mm and
                     float(np.max(travel)) < config.travel_jounce_abort_mm)
    safe = (minimum >= config.support_floor_n and
            assessment.lambda_min >= config.lambda_abort and
            com_min >= config.lambda_abort and
            attitude <= config.attitude_limit_deg and actuator_safe)
    ready = (safe and filtered_loads_n[3] <= config.wheel_unloaded_n and
             assessment.lambda_min >= config.lambda_safe and
             com_min >= config.lambda_safe and
             abs(x["Vx"]) <= config.stationary_kph)
    return RearGate(ready, safe, assessment.lambda_min, com_min,
                    minimum, clearance)


class RearCycleController:
    """RR contact switch, continuous suspension commands, and three-wheel crawl."""

    def __init__(self, *, scenario: dict, rr_gain_per_coupled_force: float,
                 config: RearCycleConfig = REAR_CYCLE_RUN):
        if (not math.isfinite(rr_gain_per_coupled_force) or
                abs(rr_gain_per_coupled_force) < 1e-6):
            raise ValueError("identified RR unload gain required")
        self.scenario = scenario
        self.config = config
        self.mode = "RR_SETTLE"
        self.mode_start_s: float | None = None
        self.last_tick_s: float | None = None
        self.ready_since_s: float | None = None
        self.stop_since_s: float | None = None
        self.posture_start_s: float | None = None
        self.posture_release_start_s: float | None = None
        self.posture_stop_release_start_s: float | None = None
        self.stop_roll_counter_start_s: float | None = None
        self.calibrated_brake_start_s: float | None = None
        self.calibrated_crawl_start_s: float | None = None
        self.calibrated_rebound_relief_n = 0.
        self.preload_start_s: float | None = None
        self.lift_start_s: float | None = None
        self.last_suspension_force_n = np.zeros(4)
        self.abort_suspension_force_n: np.ndarray | None = None
        self.preload_reference_s = 0.0
        self.preload_clock_update_s: float | None = None
        self.preload_reference_rate = 1.0
        self.preload_pause_s = 0.0
        self.preload_pose_hold_s = 0.0
        self.preload_pose_still_s = 0.0
        self.preload_pose_best_m = 0.0
        self.preload_pose_best_deg = 0.0
        self.preload_pose_abort = False
        self.preload_pose_paused = False
        self.preload_pose_tick_s: float | None = None
        self.start_rr_load_n: float | None = None
        self.abort_reason: str | None = None
        self.abort_exit_since_s = None
        self.abort_exit_attempted = False
        self.abort_exit_failure = None
        self.recovery_feedback_healthy = False
        self.last_gate = None
        self.last_rr_load_n = float('inf')
        self.last_speed_kph = 0.
        self.abort_start_speed_kph = 0.
        self.abort_smooth_stop = False
        self.filter = WheelLoadFilter(cutoff_hz=5.0, wheel_count=4)
        self.unload_feedback = ScalarLoadFeedback(
            gain_load_per_force=rr_gain_per_coupled_force,
            control_period_s=config.control_period_s,
            correction_limit_n=config.preload_feedback_limit_n,
            slew_n_s=config.preload_feedback_slew_n_s,
            tracking_gain=config.preload_feedback_gain,
            deadband_n=config.preload_feedback_deadband_n)
        self.drive = CrawlTorqueFeedback(
            control_period_s=config.control_period_s,
            tyre_radius_m=config.tyre_radius_m,
            half_track_m=config.tyre_half_track_m,
            friction=float(scenario["friction"]),
            config=CrawlFeedbackConfig(
                yaw_kp_nm_per_deg=config.crawl_yaw_kp_nm_per_deg,
                yaw_kd_nm_per_deg_s=config.crawl_yaw_kd_nm_per_deg_s,
                lateral_kp_n_per_m=config.crawl_lateral_kp_n_per_m))
        self.torque = np.zeros(3)
        self.parking_torque = np.zeros(4)
        self.steer_deg = 0.0
        self.start_stop_speed_kph = 0.0
        self.stop_travel_relief_n = 0.0
        self.initial_yaw_deg: float | None = None
        self.initial_yo_m: float | None = None
        self.rows: list[dict] = []

    def _enter(self, mode: str, now_s: float) -> None:
        if mode == 'RR_ABORT_STOP':
            if self.abort_suspension_force_n is None or self.mode == 'RR_ABORT_EXIT':
                self.abort_suspension_force_n = self.last_suspension_force_n.copy()
            self.abort_start_speed_kph = max(0., self.last_speed_kph)
            self.abort_smooth_stop = (self.recovery_feedback_healthy and
                self._recovery_supported(self.last_gate))
            self.abort_exit_since_s = None
        if mode == 'RR_ABORT_EXIT':
            self.abort_exit_attempted = True
        if mode == "RR_CRAWL" and self.config.parking_damping_nm_per_rpm > 0.:
            self.drive.torque_nm = self.parking_torque[[2, 0, 1]].copy()
        self.mode = mode
        self.mode_start_s = now_s
        self.ready_since_s = None
        self.stop_since_s = None

    def resume_abort_braking(self, now_s, speed_kph):
        """Resume from fresh measured speed; never advance the brake ramp while blind."""
        if self.mode=='RR_ABORT_STOP':
            self.abort_start_speed_kph=max(0.,speed_kph)
            self.mode_start_s=now_s
            self.stop_since_s=None
            self.abort_exit_since_s=None

    def _recovery_supported(self, gate):
        cfg = self.config
        return bool(gate is not None and gate.safe and
            gate.zmp_lambda_min >= cfg.lambda_safe and gate.com_lambda_min >= cfg.lambda_safe and
            gate.clearance_m >= cfg.clearance_m and self.last_rr_load_n <= cfg.wheel_unloaded_n)

    def _preload_fractions(self, now_s: float) -> tuple[float, float]:
        cfg = self.config
        if cfg.adaptive_preload:
            elapsed = self.preload_reference_s
        else:
            elapsed = now_s - self.preload_start_s
            if cfg.preload_pose_gate:
                elapsed = max(0., elapsed - self.preload_pause_s)
        if cfg.sequential_preload:
            split = cfg.preload_ramp_s * cfg.preload_diagonal_fraction
            return (quintic_step(elapsed, 0., split)[0],
                    quintic_step(elapsed, split, cfg.preload_ramp_s - split)[0])
        fraction = quintic_step(elapsed, 0., cfg.preload_ramp_s)[0]
        return fraction, fraction

    def _update_preload_pose_gate(self, now_s: float, x: dict[str, float]) -> None:
        """Freeze the preload reference while the stationary pose is drifting."""
        cfg = self.config
        dt = 0. if self.preload_pose_tick_s is None else now_s - self.preload_pose_tick_s
        self.preload_pose_tick_s = now_s
        offset_m = abs(x["Yo"] - (self.initial_yo_m or 0.))
        yaw_deg = abs(x["Yaw"] - (self.initial_yaw_deg or 0.))
        if self.preload_pose_paused:
            self.preload_pose_hold_s += dt
            self.preload_pause_s += dt * (1. + cfg.preload_pose_unwind_s_per_s)
            if (offset_m <= self.preload_pose_best_m + .0015 and
                    yaw_deg <= self.preload_pose_best_deg + .1):
                self.preload_pose_still_s += dt
            else:
                self.preload_pose_still_s = 0.
            self.preload_pose_best_m = min(self.preload_pose_best_m, offset_m)
            self.preload_pose_best_deg = min(self.preload_pose_best_deg, yaw_deg)
            recovered = (offset_m <= cfg.preload_pose_resume_m and
                         yaw_deg <= cfg.preload_pose_resume_deg)
            if recovered or self.preload_pose_still_s >= cfg.preload_pose_resume_dwell_s:
                self.preload_pose_paused = False
                self.preload_pose_hold_s = 0.
            if (offset_m > cfg.preload_pose_abort_m or
                    yaw_deg > cfg.preload_pose_abort_deg):
                self.preload_pose_abort = True
        elif (offset_m > cfg.preload_pose_limit_m or
              yaw_deg > cfg.preload_pose_limit_deg):
            self.preload_pose_paused = True
            self.preload_pose_hold_s = 0.
            self.preload_pose_still_s = 0.
            self.preload_pose_best_m = offset_m
            self.preload_pose_best_deg = yaw_deg

    def __call__(self, now_s: float, exports: dict[str, float]) -> tuple[float, ...]:
        x = exports
        self.last_speed_kph = x['Vx']
        if self.mode_start_s is None:
            self.mode_start_s = now_s
        if (self.last_tick_s is None or
                now_s - self.last_tick_s >= self.config.control_period_s - 1e-8):
            self.last_tick_s = now_s
            self._tick(now_s, x)
        cfg = self.config
        command = np.zeros(8)
        if self.preload_start_s is not None and self.mode != "RR_COMPLETE":
            diagonal_preload, preload = self._preload_fractions(now_s)
            if self.mode in ("RR_LOWERING", "RR_RETURN"):
                # Keep diagonal preload while the raised axle returns to
                # its normal height. Early unloading costs the FL support.
                delay = .55 * cfg.lower_ramp_s if cfg.lip_support_n else 0.
                release = 1. - quintic_step(now_s, self.lower_start_s + delay,
                                            cfg.lower_ramp_s + cfg.return_ramp_s - delay)[0]
            else:
                release = 1.
            command[4] += (cfg.preload_fl_force_n * diagonal_preload +
                           cfg.preload_feedback_fl_per_fr *
                           self.unload_feedback.correction_n) * release
            if self.posture_start_s is not None:
                posture = quintic_step(now_s, self.posture_start_s,
                                       cfg.posture_ramp_s)[0]
                if self.posture_release_start_s is not None:
                    blend = quintic_step(now_s, self.posture_release_start_s,
                                         cfg.posture_release_s)[0]
                    hold_fraction = (cfg.posture_hold_fl_force_n /
                                     cfg.posture_fl_force_n)
                    posture = (1. - blend) * posture + blend * hold_fraction
                if self.posture_stop_release_start_s is not None:
                    posture *= 1. - quintic_step(
                        now_s, self.posture_stop_release_start_s,
                        cfg.posture_stop_release_s)[0]
                command[4] += cfg.posture_fl_force_n * release * posture
            if self.stop_roll_counter_start_s is not None:
                command[4] += (cfg.stop_roll_counter_fl_n * release *
                               quintic_step(now_s, self.stop_roll_counter_start_s,
                                            cfg.stop_roll_counter_ramp_s)[0])
            command[5] += (cfg.preload_fr_force_n * preload +
                           self.unload_feedback.correction_n +
                           self.stop_travel_relief_n) * release
            command[6] = cfg.preload_rl_force_n * preload * release
            if self.lift_start_s is not None and self.mode != 'RR_PRELOAD':
                lift = quintic_step(now_s, self.lift_start_s,
                                    cfg.lift_ramp_s)[0]
                if self.mode in ("RR_LOWERING", "RR_RETURN"):
                    lift *= 1. - quintic_step(now_s, self.lower_start_s,
                                              cfg.lower_ramp_s)[0]
                command[7] = cfg.lift_force_n * lift
            if cfg.calibrated_preload_n is not None:
                # The identified centered posture uses all four corners, and
                # must retain its preload contribution on the swing corner.
                lift = (0. if self.lift_start_s is None else quintic_step(
                    now_s, self.lift_start_s, cfg.lift_ramp_s)[0])
                command[4:] = release * (preload * np.asarray(cfg.calibrated_preload_n) +
                                         lift * np.asarray(cfg.calibrated_lift_delta_n))
                lip = lift
                if self.mode in ("RR_LOWERING", "RR_RETURN"):
                    lip *= 1. - quintic_step(now_s, self.lower_start_s, cfg.lower_ramp_s)[0]
                command[6] += lip * cfg.lip_support_n
                command[7] -= lip * cfg.lip_retraction_n
                if self.calibrated_crawl_start_s is not None:
                    crawl_age = now_s - self.calibrated_crawl_start_s
                    crawl = quintic_step(crawl_age, 0.,
                                         cfg.stop_roll_counter_ramp_s)[0]
                    command[4:] += release * crawl * np.asarray(cfg.calibrated_crawl_delta_n)
                    # The diagonal support needs a temporary reserve while drive
                    # torque builds. Release it before the braking posture.
                    rise = quintic_step(crawl_age, 0., .30 * cfg.crawl_accel_ramp_s)[0]
                    fall = quintic_step(crawl_age, .58 * cfg.crawl_accel_ramp_s,
                                        .25 * cfg.crawl_accel_ramp_s)[0]
                    command[4] -= release * cfg.calibrated_launch_fl_trim_n * rise * (1. - fall)
                if self.calibrated_brake_start_s is not None:
                    brake = quintic_step(now_s, self.calibrated_brake_start_s,
                                         cfg.stop_roll_counter_ramp_s)[0]
                    command[4:] += release * brake * np.asarray(cfg.calibrated_brake_delta_n)
                command[5] -= release * self.calibrated_rebound_relief_n
                command[7] -= release * cfg.calibrated_roll_swing_ratio * self.calibrated_rebound_relief_n
        if self.abort_suspension_force_n is not None and self.mode in (
                'RR_ABORT_STOP', 'RR_ABORT_EXIT', 'RR_LOWERING', 'RR_RETURN'):
            # Freeze actual inputs at the fault; do not finish a preload script.
            release, lift_release = 1., 1.
            if self.mode in ('RR_LOWERING', 'RR_RETURN'):
                release -= quintic_step(now_s, self.lower_start_s,
                                        cfg.lower_ramp_s + cfg.return_ramp_s)[0]
                lift_release -= quintic_step(now_s, self.lower_start_s,
                                             cfg.lower_ramp_s)[0]
            command[4:7] = self.abort_suspension_force_n[:3] * release
            command[7] = self.abort_suspension_force_n[3] * lift_release
        self.last_suspension_force_n = command[4:].copy()
        if self.mode in ("RR_CRAWL", "RR_STOP", "RR_ABORT_STOP", "RR_ABORT_EXIT"):
            # CrawlTorqueFeedback's three entries are left, left, right.
            # Here they map to RL, FL, FR; RR remains undriven in swing.
            command[[2, 0, 1]] = self.torque
        elif self.mode in ("RR_SETTLE", "RR_PRELOAD", "RR_LIFTING",
                            "RR_POSTURE", "RR_HOLD", "RR_LOWERING", "RR_RETURN"):
            command[:4] = self.parking_torque
        if self.rows and self.rows[-1]["time_s"] == now_s:
            for i, wheel in enumerate(WHEEL_NAMES):
                self.rows[-1][f"torque_{wheel.lower()}_nm"] = float(command[i])
                self.rows[-1][f"fact_{wheel.lower()}_n"] = float(command[4 + i])
        return tuple(map(float, command))

    def _tick(self, now_s: float, x: dict[str, float]) -> None:
        cfg = self.config
        fz = np.array([max(0., x[f"Fz_{wheel}"]) for wheel in TRUCKSIM_WHEELS])
        filtered = self.filter.update(now_s, fz)
        gate = assess_rear_gate(x, filtered, cfg)
        self.last_gate = gate
        if cfg.calibrated_rebound_gain_n_mm > 0. and (
                self.mode in ("RR_LIFTING", "RR_POSTURE", "RR_HOLD", "RR_CRAWL", "RR_STOP")
                or (cfg.lip_support_n > 0. and self.mode == "RR_LOWERING")):
            travel_relief = cfg.calibrated_rebound_gain_n_mm * (
                cfg.calibrated_rebound_relief_mm - x["Jnc_R1"])
            roll_relief = cfg.calibrated_roll_relief_n_deg * (
                abs(x["Roll_E"]) - cfg.calibrated_roll_relief_deg)
            desired_relief = np.clip(max(travel_relief, roll_relief),
                                     0., cfg.calibrated_rebound_max_n)
            relief_step = cfg.calibrated_rebound_slew_n_s * cfg.control_period_s
            self.calibrated_rebound_relief_n += float(np.clip(
                desired_relief - self.calibrated_rebound_relief_n, -relief_step, relief_step))
        self.last_rr_load_n = float(filtered[3])
        rpm = np.array([x.get(f"AVy_{wheel}", 0.) for wheel in TRUCKSIM_WHEELS])
        parking_target = np.clip(-cfg.parking_damping_nm_per_rpm * rpm,
                                 -cfg.parking_limit_nm, cfg.parking_limit_nm)
        if self.mode not in ("RR_SETTLE", "RR_PRELOAD", "RR_LIFTING",
                              "RR_POSTURE", "RR_HOLD"):
            parking_target[:] = 0.
        parking_step = cfg.parking_slew_nm_s * cfg.control_period_s
        self.parking_torque += np.clip(parking_target - self.parking_torque,
                                      -parking_step, parking_step)
        # Resist wheel motion only, and never torque the lifted RR.
        self.parking_torque[fz <= cfg.wheel_unloaded_n] = 0.
        self.parking_torque[self.parking_torque * rpm > 0.] = 0.
        if self.initial_yaw_deg is None:
            self.initial_yaw_deg, self.initial_yo_m = x["Yaw"], x["Yo"]
        if self.mode == "RR_SETTLE":
            if (now_s - self.mode_start_s >= cfg.settle_dwell_s and
                    abs(x["Vx"]) <= cfg.stationary_kph and
                    np.min(filtered) >= cfg.support_floor_n):
                self.preload_start_s = now_s
                self.start_rr_load_n = float(filtered[3])
                self._enter("RR_PRELOAD", now_s)
        if (cfg.adaptive_preload and self.preload_start_s is not None and
                self.mode in ("RR_PRELOAD", "RR_LIFTING", "RR_POSTURE", "RR_HOLD")):
            dt = (0.0 if self.preload_clock_update_s is None else
                  now_s - self.preload_clock_update_s)
            self.preload_clock_update_s = now_s
            self.preload_reference_rate = float(np.clip(
                (cfg.preload_yaw_pause_deg_s - abs(x["AVz"])) /
                (cfg.preload_yaw_pause_deg_s - cfg.preload_yaw_slow_deg_s),
                0.0, 1.0))
            self.preload_reference_s = min(
                cfg.preload_ramp_s,
                self.preload_reference_s + dt * self.preload_reference_rate)
        if self.mode == "RR_PRELOAD":
            if cfg.preload_pose_gate:
                self._update_preload_pose_gate(now_s, x)
            elapsed = now_s - self.preload_start_s
            if cfg.preload_pose_gate:
                elapsed = max(0., elapsed - self.preload_pause_s)
            diagonal, other = self._preload_fractions(now_s)
            ref = (self.start_rr_load_n or 0.) * (
                1. - cfg.preload_fl_unload_share * diagonal -
                (1. - cfg.preload_fl_unload_share) * other)
            if cfg.calibrated_preload_n is None:
                self.unload_feedback.update(now_s, measured_n=float(filtered[3]),
                                            reference_n=ref)
            if gate.ready:
                if self.ready_since_s is None:
                    self.ready_since_s = now_s
                elif now_s - self.ready_since_s >= cfg.ready_dwell_s:
                    self.lift_start_s = now_s
                    self._enter("RR_LIFTING", now_s)
            else:
                self.ready_since_s = None
            if (self.mode == "RR_PRELOAD" and
                    elapsed >= cfg.preload_ready_timeout_s):
                self.abort_reason = "RR unload or support gate not reached"
                self.lower_start_s = now_s
                self.lift_start_s = now_s
                self._enter("RR_LOWERING", now_s)
            elif (self.mode == "RR_PRELOAD" and cfg.preload_pose_gate and
                  (self.preload_pose_abort or
                   self.preload_pose_hold_s > cfg.preload_pose_max_pause_s)):
                self.abort_reason = "RR preload pose gate did not recover"
                self.lower_start_s = now_s
                self.lift_start_s = now_s
                self._enter("RR_LOWERING", now_s)
        if self.mode == "RR_LIFTING":
            if (now_s - self.lift_start_s >= cfg.lift_ramp_s and
                    gate.clearance_m >= cfg.lift_entry_clearance_m and
                    filtered[3] <= cfg.wheel_unloaded_n):
                if self.posture_start_s is None:
                    self.posture_start_s = now_s
                self._enter("RR_POSTURE", now_s)
            elif (now_s - self.lift_start_s >= cfg.lift_ramp_s and
                  gate.ready and self.posture_start_s is None):
                # An unloaded RR can remain almost touching with the scalar
                # lift force alone. Apply the existing smooth body adjustment
                # while stationary, retaining the clearance/contact entry gate.
                self.posture_start_s = now_s
            elif now_s - self.lift_start_s >= cfg.lift_timeout_s:
                self.abort_reason = "RR lift clearance gate not reached"
                self.lower_start_s = now_s
                self._enter("RR_LOWERING", now_s)
        if self.mode == "RR_POSTURE":
            if (self.posture_release_start_s is None and
                    x["Roll_E"] <= cfg.posture_target_roll_deg and
                    gate.clearance_m >= cfg.posture_target_clearance_m):
                self.posture_release_start_s = now_s
            if (self.posture_release_start_s is not None and
                    now_s - self.posture_release_start_s >=
                    cfg.posture_release_s + cfg.posture_settle_s):
                self._enter("RR_HOLD", now_s)
            elif now_s - self.posture_start_s >= cfg.posture_timeout_s:
                self.abort_reason = "RR posture clearance gate not reached"
                self.lower_start_s = now_s
                self._enter("RR_LOWERING", now_s)
        if self.mode == "RR_HOLD" and now_s - self.mode_start_s >= cfg.hold_s:
            self._enter("RR_CRAWL", now_s)
            if cfg.calibrated_crawl_delta_n is not None:
                self.calibrated_crawl_start_s = now_s
        far_edge = (float(self.scenario["start_station_m"]) +
                    float(self.scenario["length_m"]))
        if self.mode == "RR_CRAWL":
            if x["X_R2"] >= far_edge - cfg.brake_start_before_far_edge_m:
                self.start_stop_speed_kph = max(0., x["Vx"])
                self._enter("RR_STOP", now_s)
            elif now_s - self.mode_start_s >= cfg.max_crawl_s:
                self.abort_reason = "RR crossing deadline exceeded"
                self._enter("RR_ABORT_STOP", now_s)
        if self.mode == "RR_STOP":
            if cfg.calibrated_brake_delta_n is not None and self.calibrated_brake_start_s is None:
                self.calibrated_brake_start_s = now_s
            # Positive FR spring-seat force extends FR in the measured model.
            # Reduce it only once RR has cleared the far edge, with bounded slew.
            desired_relief = 0.0
            if x["X_R2"] >= far_edge + cfg.crossing_clearance_m:
                desired_relief = -float(np.clip(
                    (cfg.stop_travel_relief_start_mm - x["Jnc_R1"]) *
                    cfg.stop_travel_relief_gain_n_per_mm,
                    0., cfg.stop_travel_relief_limit_n))
            relief_step = cfg.stop_travel_relief_slew_n_s * cfg.control_period_s
            self.stop_travel_relief_n += float(np.clip(
                desired_relief - self.stop_travel_relief_n,
                -relief_step, relief_step))
            if self.posture_stop_release_start_s is None:
                self.posture_stop_release_start_s = now_s
            if (self.stop_roll_counter_start_s is None and
                    x["X_R2"] >= far_edge):
                self.stop_roll_counter_start_s = now_s
            if (x["X_R2"] >= far_edge + cfg.crossing_clearance_m and
                    abs(x["Vx"]) <= cfg.stationary_kph):
                if self.stop_since_s is None:
                    self.stop_since_s = now_s
                elif now_s - self.stop_since_s >= cfg.stop_dwell_s:
                    self.lower_start_s = now_s
                    self._enter("RR_LOWERING", now_s)
            else:
                self.stop_since_s = None
        if self.mode == "RR_ABORT_STOP":
            # Recovery is allowed on solid ground after stopping; never lower
            # RR into the known pit. Preserve abort_reason so this remains FAIL.
            can_recover = (
                (x["X_R2"] >= far_edge + cfg.crossing_clearance_m or
                 x["X_R2"] <= float(self.scenario["start_station_m"]) - cfg.crossing_clearance_m) and
                abs(x["Vx"]) <= cfg.stationary_kph and
                gate.safe and
                gate.min_support_n >= cfg.support_floor_n and
                gate.zmp_lambda_min >= cfg.lambda_safe and
                gate.com_lambda_min >= cfg.lambda_safe)
            if can_recover:
                if self.stop_since_s is None:
                    self.stop_since_s = now_s
                elif now_s - self.stop_since_s >= cfg.stop_dwell_s:
                    self.lower_start_s = now_s
                    self._enter("RR_LOWERING", now_s)
            else:
                self.stop_since_s = None
            in_recovery_gap = (float(self.scenario['start_station_m']) - cfg.crossing_clearance_m <
                               x['X_R2'] < far_edge + cfg.crossing_clearance_m)
            can_exit = (self.mode == 'RR_ABORT_STOP' and cfg.allow_abort_exit and
                not self.abort_exit_attempted and in_recovery_gap and gate.ready and
                self._recovery_supported(gate) and self.recovery_feedback_healthy and
                abs(x['Yo'] - self.initial_yo_m) <= cfg.max_lateral_error_m)
            if can_exit:
                if self.abort_exit_since_s is None:
                    self.abort_exit_since_s = now_s
                elif now_s - self.abort_exit_since_s >= cfg.abort_exit_dwell_s:
                    self._enter('RR_ABORT_EXIT', now_s)
            else:
                self.abort_exit_since_s = None
        if self.mode == 'RR_ABORT_EXIT':
            if (not self._recovery_supported(gate) or not self.recovery_feedback_healthy or
                    abs(x['Yo'] - self.initial_yo_m) > cfg.max_lateral_error_m or
                    now_s - self.mode_start_s > cfg.abort_exit_timeout_s):
                self.abort_exit_failure = 'exit support, feedback, path or deadline gate'
                self._enter('RR_ABORT_STOP', now_s)
            elif x['X_R2'] >= far_edge + cfg.crossing_clearance_m + cfg.abort_exit_stop_buffer_m:
                self._enter('RR_ABORT_STOP', now_s)
        if self.mode == "RR_LOWERING" and now_s - self.lower_start_s >= cfg.lower_ramp_s:
            if filtered[3] >= cfg.support_floor_n:
                self._enter("RR_RETURN", now_s)
        if self.mode == "RR_RETURN" and now_s - self.lower_start_s >= (
                cfg.lower_ramp_s + cfg.return_ramp_s):
            if np.min(filtered) >= cfg.support_floor_n:
                self._enter("RR_COMPLETE", now_s)
        if self.mode in ("RR_LIFTING", "RR_POSTURE",
                         "RR_HOLD", "RR_CRAWL", "RR_STOP"):
            if (not gate.safe or
                    self.mode in ("RR_CRAWL", "RR_STOP") and
                    gate.clearance_m < (
                        front_clearance_guard_m(x["X_R2"], far_edge,
                                                cfg.crossing_clearance_m,
                                                cfg.lip_clearance_m,
                                                cfg.calibrated_post_pit_clearance_m)
                        if cfg.calibrated_preload_n is not None else cfg.lip_clearance_m)):
                travel = [x[f"Jnc_{wheel}"] for wheel in TRUCKSIM_WHEELS]
                if min(travel) <= cfg.travel_rebound_abort_mm:
                    self.abort_reason = "RR support suspension rebound limit"
                elif max(travel) >= cfg.travel_jounce_abort_mm:
                    self.abort_reason = "RR support suspension jounce limit"
                elif max(abs(x["Roll_E"]), abs(x["Pitch"])) > cfg.attitude_limit_deg:
                    self.abort_reason = "RR attitude limit"
                elif gate.min_support_n < cfg.support_floor_n:
                    self.abort_reason = "RR support wheel load limit"
                elif not gate.safe:
                    self.abort_reason = "RR support triangle limit"
                else:
                    self.abort_reason = "RR clearance limit"
                self._enter("RR_ABORT_STOP", now_s)
        target_speed = 0.
        if self.mode in ("RR_CRAWL", "RR_STOP", "RR_ABORT_STOP", "RR_ABORT_EXIT"):
            if self.mode == "RR_CRAWL":
                target_speed = (cfg.crawl_speed_kph *
                                quintic_step(now_s, self.mode_start_s,
                                             cfg.crawl_accel_ramp_s)[0])
            elif self.mode == "RR_STOP":
                target_speed = self.start_stop_speed_kph * (
                    1. - quintic_step(now_s, self.mode_start_s,
                                       cfg.stop_ramp_s)[0])
            elif self.mode == 'RR_ABORT_EXIT':
                target_speed = cfg.abort_exit_speed_kph * quintic_step(
                    now_s, self.mode_start_s, cfg.abort_exit_accel_s)[0]
            elif self.abort_smooth_stop and self._recovery_supported(gate) and self.recovery_feedback_healthy:
                target_speed = self.abort_start_speed_kph * (1. - quintic_step(
                    now_s, self.mode_start_s, cfg.abort_stop_ramp_s)[0])
            self.torque = self.drive.update(
                now_s, vx_kph=x["Vx"],
                yaw_deg=x["Yaw"] - self.initial_yaw_deg,
                yaw_rate_deg_s=x["AVz"],
                lateral_m=x["Yo"] - self.initial_yo_m,
                loads_n=fz[[2, 0, 1]], target_kph=target_speed)
            if self.mode in ("RR_STOP", "RR_ABORT_STOP"):
                self.torque = np.maximum(self.torque, -cfg.stop_max_brake_nm)
                self.drive.torque_nm = self.torque.copy()
        else:
            self.torque[:] = 0.
        if (self.mode in ("RR_CRAWL", "RR_STOP", "RR_ABORT_EXIT") or
                cfg.static_steering_feedback and self.mode in
                ("RR_PRELOAD", "RR_LIFTING", "RR_POSTURE", "RR_HOLD")):
            desired_steer = float(np.clip(
                -cfg.steer_lateral_deg_per_m * (x["Yo"] - self.initial_yo_m)
                -cfg.steer_yaw_deg_per_deg * (x["Yaw"] - self.initial_yaw_deg),
                -cfg.steer_limit_deg, cfg.steer_limit_deg))
        else:
            desired_steer = 0.0
        steer_step = cfg.steer_slew_deg_s * cfg.control_period_s
        self.steer_deg += float(np.clip(desired_steer - self.steer_deg,
                                        -steer_step, steer_step))
        self.rows.append({
            "time_s": now_s, "mode": self.mode,
            "x_rr_m": x["X_R2"], "vx_kph": x["Vx"],
            "yo_m": x["Yo"], "yaw_deg": x["Yaw"],
            "roll_deg": x["Roll_E"], "pitch_deg": x["Pitch"],
            "zmp_lambda_min": gate.zmp_lambda_min,
            "com_lambda_min": gate.com_lambda_min,
            "min_support_n": gate.min_support_n,
            "rr_clearance_m": gate.clearance_m,
            "rr_ready": gate.ready, "rr_safe": gate.safe,
            "speed_ref_kph": target_speed,
            "abort_exit_attempted": self.abort_exit_attempted,
            "abort_exit_failure": self.abort_exit_failure,
            "preload_feedback_n": self.unload_feedback.correction_n,
            "preload_reference_s": self.preload_reference_s,
            "preload_reference_rate": self.preload_reference_rate,
            "stop_travel_relief_n": self.stop_travel_relief_n,
            **{f"wheel_{wheel.lower()}_rpm": float(rpm[i])
               for i, wheel in enumerate(WHEEL_NAMES)},
            "steer_sw_deg": self.steer_deg,
            **{f"fz_{wheel.lower()}_n": float(fz[i])
               for i, wheel in enumerate(WHEEL_NAMES)},
            **{f"travel_{wheel.lower()}_mm": x[f"Jnc_{truck_wheel}"]
               for wheel, truck_wheel in zip(WHEEL_NAMES, TRUCKSIM_WHEELS)},
        })
