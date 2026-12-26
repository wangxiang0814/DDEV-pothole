"""Native TruckSim FR crossing followed by RR crossing and four-wheel return."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from . import front as front_run

from ddevsim.cosim import run_stepwise
from ddevsim.pothole_case import corner_module_scenario
from ddevsim.scenarios.approach import approach_distance
from ddevsim.visual_mesh import write_visual_mesh
from ddevsim.static_wheel_lift.config import (REAR_CYCLE_RUN,
                                             RIGHT_SIDE_MODEL, TUNED_REAR_RUN,
                                             FAST_CYCLE_FRONT, FAST_CYCLE_REAR,
                                             BALANCED_CYCLE_FRONT, CLOSED_LOOP_RUN,
                                             COMPACT_CYCLE_FRONT, EFFICIENT_CYCLE_FRONT, COMPACT_REAR_RETURN_RAMP_S,
                                             RESPONSIVE_CYCLE_FRONT, RESPONSIVE_REAR_TIMING, RESPONSIVE_STOP_GAP_M,
                                             ROBUST_REAR_RUN,
                                             rear_speed_trial_config)
from ddevsim.static_wheel_lift.rear_cycle import RearCycleController
from ddevsim.static_wheel_lift.observation_noise import (
    ObservationNoiseConfig, NoisyFeedbackTrial)
from ddevsim.static_wheel_lift.system_identification import validated_contact_gains, validated_support_models
from ddevsim.static_wheel_lift.support_allocation_feedback import SupportAllocationFeedback
from ddevsim.static_wheel_lift.path_reference import StaticPathReference
from ddevsim.static_wheel_lift.config import PATH_REFERENCE
from ddevsim.static_wheel_lift.config import FEEDBACK_HEALTH
from ddevsim.static_wheel_lift.force_disturbance import SupportForcePulse
from ddevsim.static_wheel_lift.config import SupportForcePulseConfig
from ddevsim.static_wheel_lift.pit_scene_transfer import (
    replace_pit_geometry_parameters, validated_pit_scene_models)
from ddevsim.static_wheel_lift.environment_gain_transfer import validated_environment_models

STEERING_IMPORT = "IMP_STEER_SW"



from .cycle import FullRightSideController
from .lift_scene import LiftScene, SideMirror, length_adjusted_crawl_timing
from ddevsim.vehicle_profiles.tuned_ii import CENTERED_PAYLOAD_PROFILE_ID, center_rear_payload, vehicle_identity
from .acceptance import evaluate_full_cycle
from .model_builder import (_enable_steering_import, _clamp_kinematics_at_original_bounds,
                            _scale_lateral_ride_movement, _set_pit_geometry, _set_vehicle_start_offset,
                            set_approach_start)

def _write_rows(path: Path, rows: list[dict]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--demonstration-config', type=Path)
    parser.add_argument('--dynamics-episode-id', type=str,
                        help='optional RAM-only dynamics upload through configured SSH')
    parser.add_argument('--claimed-output', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--efficiency-profile", choices=("baseline", "balanced", "fast", "compact", "efficient", "responsive"),
                        default="baseline")
    parser.add_argument("--identify-rr-swing", action="store_true")
    parser.add_argument('--contact-gain-bundle', type=Path,
                        help='Optional native mode gains; exact selected model hash must match.')
    parser.add_argument('--support-allocation', choices=('off', 'monitor', 'active'), default='off')
    parser.add_argument('--support-allocation-gains', type=Path)
    parser.add_argument('--support-allocation-reference-model', type=Path,
                        help='Explicit source run_all.par for strictly verified pit width/depth gain reuse.')
    parser.add_argument('--support-allocation-environment-reference',type=Path,
                        help='Explicit source model for environment-only robustness trials; no vehicle change allowed.')
    parser.add_argument('--support-allocation-transitions', action='store_true')
    parser.add_argument('--rear-abort-exit', action='store_true',
                        help='Optional gated RR over-pit exit; requires active support allocation.')
    parser.add_argument('--average-path-reference', action='store_true')
    parser.add_argument("--steer-probe-deg", type=float)
    parser.add_argument("--stop-at", type=float)
    parser.add_argument("--original-kinematics", action="store_true",
                        help="diagnostic: preserve the source I_I ride tables")
    parser.add_argument("--lateral-ride-scale", type=float,
                        default=RIGHT_SIDE_MODEL.lateral_ride_scale,
                        help="copied suspension lateral movement scale, 0..1; default 0.5")
    parser.add_argument("--rear-target-speed-kph", type=float)
    parser.add_argument("--rear-min-pit-speed-kph", type=float)
    parser.add_argument("--rear-accel-ramp-s", type=float)
    parser.add_argument("--rear-preload-fl-force-n", type=float)
    parser.add_argument("--rear-preload-fr-force-n", type=float)
    parser.add_argument("--rear-preload-rl-force-n", type=float)
    parser.add_argument("--rear-adaptive-preload", action="store_true")
    parser.add_argument("--rear-sequential-preload", action="store_true")
    parser.add_argument("--rear-preload-ramp-s", type=float,
                        help="explicit stationary preload ramp duration trial")
    parser.add_argument("--rear-preload-fl-unload-n", type=float,
                        help="centered-posture trial: override the FL preload unload force")
    parser.add_argument("--rear-preload-rr-n", type=float,
                        help="centered-posture trial: override the RR preload force")
    parser.add_argument("--rear-crawl-accel-ramp-s", type=float,
                        help="centered-posture trial: override the rear crawl acceleration ramp")
    parser.add_argument("--rear-launch-fl-trim-n", type=float,
                        help="centered-posture trial: override the temporary launch FL support trim")
    parser.add_argument("--rear-crawl-fl-delta-n", type=float,
                        help="centered-posture trial: override the FL crawl support increment")
    parser.add_argument("--rear-preload-n", type=str,
                        help="centered-posture trial: explicit 'FL,FR,RL,RR' preload forces in N")
    parser.add_argument("--rear-crawl-delta-n", type=str,
                        help="centered-posture trial: explicit 'FL,FR,RL,RR' crawl support increments in N")
    parser.add_argument("--rear-preload-pose-gate", action="store_true",
                        help="freeze the stationary preload reference while the body pose drifts")
    parser.add_argument("--rear-preload-pose-limit-m", type=float)
    parser.add_argument("--rear-preload-pose-limit-deg", type=float)
    parser.add_argument("--rear-preload-pose-unwind-s-per-s", type=float)
    parser.add_argument("--rear-preload-pose-abort-m", type=float)
    parser.add_argument("--rear-preload-pose-abort-deg", type=float)
    parser.add_argument("--rear-static-steering", action="store_true")
    parser.add_argument("--front-steering-feedback", action="store_true")
    parser.add_argument("--measurement-noise", action="store_true",
                        help="deterministic sensor noise; acceptance uses plant truth")
    parser.add_argument("--support-force-pulse-n", type=float,
                        help="finite unknown support-actuator force bias, signed N")
    parser.add_argument("--support-force-pulse-stage", choices=('FR', 'RR'), default='RR')
    parser.add_argument("--feedback-delay-s", type=float, default=0.,
                        help="sampled observation packet delay; requires --measurement-noise")
    parser.add_argument("--noise-seed", type=int, default=ObservationNoiseConfig().seed)
    parser.add_argument("--rear-parking-damping-nm-per-rpm", type=float)
    parser.add_argument("--rear-lift-force-n", type=float)
    parser.add_argument("--rear-posture-fl-force-n", type=float)
    parser.add_argument("--rear-control-profile", choices=("baseline", "robust"),
                        default="baseline")
    parser.add_argument("--rear-posture-hold-fl-force-n", type=float)
    parser.add_argument("--front-target-speed-kph", type=float)
    parser.add_argument("--front-min-pit-speed-kph", type=float)
    parser.add_argument("--front-accel-ramp-s", type=float)
    parser.add_argument("--front-preload-reference-rate", type=float,
                        help="maximum feedback-governed preload reference speed; baseline unchanged")
    parser.add_argument("--front-lift-force-n", type=float)
    parser.add_argument("--front-support-feedback-limit-n", type=float)
    parser.add_argument("--front-brake-lead-m", type=float)
    parser.add_argument("--front-stop-ramp-s", type=float,
                        help="explicit bounded FR stopping-reference trial; acceptance unchanged")
    parser.add_argument("--front-stop-hard-ramp-s", type=float,
                        help="optional second FR braking stage starting after the far edge")
    parser.add_argument("--centered-front-brake-lead-m", type=float,
                        help="centered-posture trial: override the calibrated front braking lead")
    parser.add_argument("--front-braking-support-n", type=float,
                        help="centered-posture trial: override the RL support reference added while braking")
    parser.add_argument("--front-rl-support-ref-n", type=float,
                        help="centered-posture trial: override the RL support feedback reference")
    parser.add_argument("--front-hold-attitude-abort-deg", type=float,
                        help="control-only attitude guard for the lifted three-wheel phases")
    parser.add_argument("--front-stop-support-slew-n-s", type=float)
    parser.add_argument("--pit-width-m", type=float)
    parser.add_argument("--pit-depth-m", type=float)
    parser.add_argument("--road-friction", type=float)
    parser.add_argument("--vehicle-start-offset-m", type=float, default=0.0)
    parser.add_argument('--approach-distance-m', type=float,
                        help='drive from this distance before the pit to the original lift station')
    parser.add_argument('--lift-scene', type=Path, help='single-track scene JSON in integer centimetres')
    parser.add_argument('--centered-payload-trial', action='store_true',
                        help='run a centered I_I development trial without legacy support QP gains')
    parser.add_argument('--lift-training-capture', action='store_true',
                        help='record physical, solver-aligned 50 Hz training data locally')
    parser.add_argument('--engineering-profile')
    args = parser.parse_args(argv)
    if args.centered_payload_trial and not args.engineering_profile:
        args.engineering_profile = 'e1'
    if args.engineering_profile and not args.centered_payload_trial:
        parser.error('engineering requires centered payload')
    if args.lift_training_capture and (args.lift_scene is None or args.dynamics_episode_id or
                                       args.demonstration_config):
        parser.error('50 Hz capture requires --lift-scene and its own recording mode')
    lift_scene = None
    if args.lift_scene is not None:
        if args.approach_distance_m is None or args.pit_width_m is not None or args.pit_depth_m is not None:
            parser.error('--lift-scene requires fixed-origin approach and owns pit geometry')
        try:
            lift_scene = LiftScene.read(args.lift_scene)
        except (OSError, TypeError, ValueError) as exc:
            parser.error(str(exc))
        if lift_scene.side == 'left' and (args.demonstration_config or args.dynamics_episode_id):
            parser.error('left-side native logs are supported; legacy capture requires phase-label migration')
    if args.lift_training_capture and not args.centered_payload_trial:
        parser.error("training requires the centered MF52 zero-brake profile")
    responsive = args.efficiency_profile == 'responsive'
    if responsive and args.approach_distance_m is None:
        parser.error('responsive cycle requires a fixed-origin approach')
    if args.approach_distance_m is not None:
        try:
            approach_distance(args.approach_distance_m)
        except ValueError as exc:
            parser.error(str(exc))
        if args.identify_rr_swing or args.contact_gain_bundle:
            parser.error('explicit identification or exact contact-gain runs use the original start')
    if args.centered_payload_trial:
        if lift_scene is None or args.support_allocation != 'off' or args.support_allocation_gains is not None:
            parser.error('centered payload trial requires an explicit lift scene and no legacy support QP gains')
        if args.demonstration_config or getattr(args, 'dynamics_episode_id', None):
            parser.error('use --lift-training-capture for the centered MF52 profile')
    capture_enabled = False
    if args.demonstration_config:
        from ddevsim.demonstration.cameras import load_config
        capture_enabled = load_config(args.demonstration_config)['enabled']
    if args.support_allocation_environment_reference is not None:
        if args.support_allocation_reference_model is not None or args.support_allocation_gains is None:
            parser.error('environment reference requires gains and cannot combine with pit-scene transfer')
    disturbance = None
    if args.support_force_pulse_n is not None:
        try:
            disturbance = SupportForcePulse(SupportForcePulseConfig(
                amplitude_n=args.support_force_pulse_n,
                phase='THREE_WHEEL_HOLD' if args.support_force_pulse_stage == 'FR' else 'RR_HOLD',
                corner='RL' if args.support_force_pulse_stage == 'FR' else 'FL'))
        except ValueError as exc:
            parser.error(str(exc))
    if (args.support_allocation != 'off') != (args.support_allocation_gains is not None):
        parser.error('support allocation requires explicit gain bundle; off mode takes no bundle')
    if args.support_allocation_transitions and args.support_allocation == 'off':
        parser.error('transition allocation requires active or monitor support allocation')
    if not np.isfinite(args.lateral_ride_scale) or not 0. <= args.lateral_ride_scale <= 1.:
        parser.error("lateral ride scale must be finite and in 0..1")
    if (not np.isfinite(args.feedback_delay_s) or args.feedback_delay_s < 0. or
            (args.feedback_delay_s > 0. and not args.measurement_noise)):
        parser.error("feedback delay must be finite, nonnegative and requires --measurement-noise")
    if args.noise_seed < 0:
        parser.error("noise seed must be nonnegative")
    if ((args.rear_target_speed_kph is None) !=
            (args.rear_min_pit_speed_kph is None)):
        parser.error("rear target and minimum pit speed must be supplied together")
    if ((args.front_target_speed_kph is None) !=
            (args.front_min_pit_speed_kph is None)):
        parser.error("front target and minimum pit speed must be supplied together")
    front_config = {
        "baseline": CLOSED_LOOP_RUN,
        "balanced": BALANCED_CYCLE_FRONT,
        "fast": FAST_CYCLE_FRONT,
        "compact": COMPACT_CYCLE_FRONT,
        "efficient": EFFICIENT_CYCLE_FRONT,
        "responsive": RESPONSIVE_CYCLE_FRONT,
    }[args.efficiency_profile]
    if args.front_preload_reference_rate is not None:
        if (not np.isfinite(args.front_preload_reference_rate) or
                args.front_preload_reference_rate < 1.):
            parser.error("preload rate must be finite and at least 1")
        front_config = replace(front_config,
            preload_max_reference_rate=args.front_preload_reference_rate)
    if args.front_target_speed_kph is not None:
        front_config = front_run.speed_trial_config(
            args.front_target_speed_kph, args.front_min_pit_speed_kph,
            args.front_accel_ramp_s, base=front_config)
    elif args.front_accel_ramp_s is not None:
        parser.error("front acceleration ramp requires a front speed trial")
    if args.front_lift_force_n is not None:
        if (not np.isfinite(args.front_lift_force_n) or
                not -front_config.max_lift_trial_force_n <=
                args.front_lift_force_n < 0.0):
            parser.error("front lift force must be negative and within the configured simulation trial range")
        front_config = replace(front_config,
                                fr_lift_force_n=args.front_lift_force_n)
    if args.front_support_feedback_limit_n is not None:
        if (not np.isfinite(args.front_support_feedback_limit_n) or
                not 0.0 < args.front_support_feedback_limit_n <=
                front_config.max_support_trial_feedback_n):
            parser.error("front support feedback limit exceeds the simulation trial range")
        front_config = replace(front_config,
                                support_feedback_limit_n=args.front_support_feedback_limit_n)
    if args.front_stop_support_slew_n_s is not None:
        if (not np.isfinite(args.front_stop_support_slew_n_s) or
                not 0.0 < args.front_stop_support_slew_n_s <= front_config.max_stop_support_trial_slew_n_s):
            parser.error("front stop support slew exceeds configured trial range")
        front_config = replace(front_config, stop_support_slew_n_s=args.front_stop_support_slew_n_s)
    if args.front_stop_ramp_s is not None:
        if (not np.isfinite(args.front_stop_ramp_s) or
                not 0.0 < args.front_stop_ramp_s <= front_config.max_stop_trial_ramp_s):
            parser.error("front stop ramp must be positive, finite and within configured trial range")
        front_config = replace(front_config, stop_ramp_s=args.front_stop_ramp_s)
    if args.front_stop_hard_ramp_s is not None:
        if (not np.isfinite(args.front_stop_hard_ramp_s) or
                not 0.0 <= args.front_stop_hard_ramp_s <= front_config.max_stop_trial_ramp_s):
            parser.error("front stop hard ramp must be within the configured trial range")
        front_config = replace(front_config, stop_hard_ramp_s=args.front_stop_hard_ramp_s)
    if args.front_brake_lead_m is not None:
        if not np.isfinite(args.front_brake_lead_m) or args.front_brake_lead_m < 0.0:
            parser.error("front brake lead must be nonnegative and finite")
        front_config = replace(
            front_config,
            brake_start_before_far_edge_m=args.front_brake_lead_m)
    output = args.output.resolve()
    model, scenario = front_run._prepare_model(
        output, crawl=True, road_friction=args.road_friction, config=front_config,
        claimed_output=args.claimed_output)
    if (not np.isfinite(args.vehicle_start_offset_m) or
            abs(args.vehicle_start_offset_m) > RIGHT_SIDE_MODEL.max_start_offset_m):
        parser.error("vehicle start offset exceeds the configured trial range")
    if args.vehicle_start_offset_m:
        _set_vehicle_start_offset(model, scenario, args.vehicle_start_offset_m)
    if (args.front_brake_lead_m is not None and
            args.front_brake_lead_m >= float(scenario["length_m"])):
        parser.error("front brake lead must be shorter than pit length")
    if args.pit_width_m is not None or args.pit_depth_m is not None:
        _set_pit_geometry(model, scenario,
                          width_m=(args.pit_width_m if args.pit_width_m is not None
                                   else float(scenario["width_m"])),
                          depth_m=(args.pit_depth_m if args.pit_depth_m is not None
                                   else float(scenario["depth_m"])))
    if not args.original_kinematics and RIGHT_SIDE_MODEL.clamp_ride_tables:
        _clamp_kinematics_at_original_bounds(model)
    if not args.original_kinematics:
        _scale_lateral_ride_movement(model, args.lateral_ride_scale)
    _enable_steering_import(model)
    path = model / "run_all.par"
    content, count = re.subn(r"(?m)^TSTOP\s+[-+0-9.eE]+\s*$",
                             "TSTOP 115" if args.identify_rr_swing else "TSTOP 180",
                             path.read_text(encoding="utf-8"))
    if count != 2:
        raise ValueError("expected two TruckSim stop times")
    path.write_text(content, encoding="utf-8")
    gain = np.array(json.loads((front_run.EVIDENCE / "gain_matrix.json").read_text(
        encoding="utf-8"))["gains"]["Fz_n"], dtype=float)
    contact_gains, gain_provenance = None, None
    if args.contact_gain_bundle is not None:
        bundle_path = args.contact_gain_bundle.resolve()
        bundle = json.loads(bundle_path.read_text(encoding='utf-8'))
        model_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        contact_gains = validated_contact_gains(bundle, model_sha256=model_hash)
        gain = contact_gains['FOUR_CONTACT']
        gain_provenance = {'bundle': str(bundle_path),
                           'bundle_sha256': hashlib.sha256(bundle_path.read_bytes()).hexdigest(),
                           'model_sha256': model_hash,
                           'scope': 'four-contact/FR local load feedback; RR swing gain reserved for allocation'}
    rear_config = (REAR_CYCLE_RUN if args.original_kinematics else
                   ROBUST_REAR_RUN if args.rear_control_profile == "robust" else
                   FAST_CYCLE_REAR if args.efficiency_profile == "fast" else
                   TUNED_REAR_RUN)
    if args.efficiency_profile in ("compact", "efficient"):
        rear_config = replace(rear_config, return_ramp_s=COMPACT_REAR_RETURN_RAMP_S)
    elif responsive:
        rear_config = replace(rear_config, **RESPONSIVE_REAR_TIMING)
    if args.rear_adaptive_preload:
        rear_config = replace(rear_config, adaptive_preload=True,
                              preload_ready_timeout_s=rear_config.adaptive_preload_timeout_s)
    if args.rear_sequential_preload:
        rear_config = replace(rear_config, sequential_preload=True)
    if args.rear_preload_ramp_s is not None:
        if (not np.isfinite(args.rear_preload_ramp_s) or
                not 1. <= args.rear_preload_ramp_s <= 30.):
            parser.error("rear preload ramp must be within [1, 30] s")
        rear_config = replace(rear_config, preload_ramp_s=args.rear_preload_ramp_s,
                              preload_ready_timeout_s=max(rear_config.preload_ready_timeout_s,
                                                          args.rear_preload_ramp_s + 6.))
    if args.rear_preload_pose_gate:
        rear_config = replace(rear_config, preload_pose_gate=True)
    if args.rear_preload_pose_limit_m is not None:
        if (not np.isfinite(args.rear_preload_pose_limit_m) or
                not 0. < args.rear_preload_pose_limit_m <= .2):
            parser.error("rear preload pose limit must be within (0, 0.2] m")
        rear_config = replace(rear_config, preload_pose_limit_m=args.rear_preload_pose_limit_m)
    if args.rear_preload_pose_limit_deg is not None:
        if (not np.isfinite(args.rear_preload_pose_limit_deg) or
                not 0. < args.rear_preload_pose_limit_deg <= 5.):
            parser.error("rear preload pose yaw limit must be within (0, 5] deg")
        rear_config = replace(rear_config, preload_pose_limit_deg=args.rear_preload_pose_limit_deg)
    if args.rear_preload_pose_unwind_s_per_s is not None:
        if (not np.isfinite(args.rear_preload_pose_unwind_s_per_s) or
                not 0. <= args.rear_preload_pose_unwind_s_per_s <= 5.):
            parser.error("rear preload pose unwind must be within [0, 5] ramp-seconds per second")
        rear_config = replace(rear_config, preload_pose_unwind_s_per_s=args.rear_preload_pose_unwind_s_per_s)
    if args.rear_preload_pose_abort_m is not None:
        if (not np.isfinite(args.rear_preload_pose_abort_m) or
                not 0. < args.rear_preload_pose_abort_m <= .05):
            parser.error("rear preload pose abort limit must be within (0, 0.05] m")
        rear_config = replace(rear_config, preload_pose_abort_m=args.rear_preload_pose_abort_m)
    if args.rear_preload_pose_abort_deg is not None:
        if (not np.isfinite(args.rear_preload_pose_abort_deg) or
                not 0. < args.rear_preload_pose_abort_deg <= 3.):
            parser.error("rear preload pose abort yaw must be within (0, 3] deg")
        rear_config = replace(rear_config, preload_pose_abort_deg=args.rear_preload_pose_abort_deg)
    if args.rear_static_steering:
        rear_config = replace(rear_config, static_steering_feedback=True)
    if args.rear_parking_damping_nm_per_rpm is not None:
        if (not np.isfinite(args.rear_parking_damping_nm_per_rpm) or
                not 0. <= args.rear_parking_damping_nm_per_rpm <=
                rear_config.parking_limit_nm):
            parser.error("invalid rear parking damping trial")
        rear_config = replace(rear_config,
                              parking_damping_nm_per_rpm=args.rear_parking_damping_nm_per_rpm)
    if args.rear_preload_rl_force_n is not None:
        if (not np.isfinite(args.rear_preload_rl_force_n) or
                not 0. <= args.rear_preload_rl_force_n <= rear_config.sim_force_limit_n):
            parser.error("rear RL preload must be nonnegative and within simulation force limits")
        rear_config = replace(rear_config, preload_rl_force_n=args.rear_preload_rl_force_n)
    if args.rear_accel_ramp_s is not None and args.rear_target_speed_kph is None:
        parser.error("rear acceleration ramp requires a rear speed trial")
    if args.rear_target_speed_kph is not None:
        rear_config = rear_speed_trial_config(
            args.rear_target_speed_kph, args.rear_min_pit_speed_kph,
            rear_config, args.rear_accel_ramp_s)
    for value, label, sign in (
            (args.rear_preload_fl_force_n, "FL", -1),
            (args.rear_preload_fr_force_n, "FR", 1)):
        if value is not None and (
                not np.isfinite(value) or sign * value <= 0.0 or
                abs(value) > rear_config.sim_force_limit_n):
            parser.error(f"rear preload {label} force has invalid sign or exceeds the simulation limit")
    rear_config = replace(
        rear_config,
        preload_fl_force_n=(rear_config.preload_fl_force_n if
                            args.rear_preload_fl_force_n is None else
                            args.rear_preload_fl_force_n),
        preload_fr_force_n=(rear_config.preload_fr_force_n if
                            args.rear_preload_fr_force_n is None else
                            args.rear_preload_fr_force_n))
    if args.rear_lift_force_n is not None:
        if (not np.isfinite(args.rear_lift_force_n) or
                not -rear_config.max_lift_trial_force_n <=
                args.rear_lift_force_n < 0.0):
            parser.error("rear lift force must be negative and within the configured trial range")
        rear_config = replace(rear_config, lift_force_n=args.rear_lift_force_n)
    posture_force = (rear_config.posture_fl_force_n if
                     args.rear_posture_fl_force_n is None else
                     args.rear_posture_fl_force_n)
    posture_hold = (rear_config.posture_hold_fl_force_n if
                    args.rear_posture_hold_fl_force_n is None else
                    args.rear_posture_hold_fl_force_n)
    if (not np.isfinite(posture_force) or not np.isfinite(posture_hold) or
            not -rear_config.max_posture_trial_force_n <= posture_force < 0.0 or
            not posture_force <= posture_hold < 0.0):
        parser.error("rear posture force must be negative and hold force no stronger than its ramp")
    rear_config = replace(rear_config, posture_fl_force_n=posture_force,
                          posture_hold_fl_force_n=posture_hold)
    if args.rear_abort_exit:
        if args.support_allocation != 'active' or args.support_allocation_gains is None:
            parser.error('rear abort exit requires active support allocation and gains')
        rear_config = replace(rear_config, allow_abort_exit=True)
    if responsive and lift_scene is not None:
        brake_lead, rear_ramp, support_feedback = length_adjusted_crawl_timing(
            lift_scene, front_config.brake_start_before_far_edge_m,
            rear_config.crawl_accel_ramp_s, front_config.support_feedback_limit_n)
        front_config = replace(front_config, brake_start_before_far_edge_m=brake_lead,
                               support_feedback_limit_n=support_feedback)
        rear_config = replace(rear_config, crawl_accel_ramp_s=rear_ramp)
    allocation, allocation_provenance = None, None
    if args.support_allocation_reference_model is not None and args.support_allocation_gains is None:
        parser.error('scene gain reuse requires --support-allocation-gains')
    if args.support_allocation_gains is not None:
        allocation_path = args.support_allocation_gains.resolve()
        bundle = json.loads(allocation_path.read_text(encoding='utf-8'))
        model_hash = hashlib.sha256(path.read_bytes()).hexdigest()
        transfer = None
        if args.support_allocation_environment_reference is not None:
            models,transfer=validated_environment_models(bundle,
                args.support_allocation_environment_reference.resolve(),path)
        elif args.support_allocation_reference_model is None:
            models = validated_support_models(bundle, model_sha256=model_hash)
        else:
            variant = corner_module_scenario(width_m=scenario['width_m'],
                depth_m=scenario['depth_m'], target_speed_kph=float(scenario['target_speed_kph']))
            models, transfer = validated_pit_scene_models(bundle,
                args.support_allocation_reference_model.resolve(), path, variant)
        allocation = SupportAllocationFeedback(mode_models=models,
            active=args.support_allocation == 'active', period_s=front_config.control_period_s,
            front_limits=front_config, rear_limits=rear_config,
            transitions=args.support_allocation_transitions)
        allocation_provenance = {'bundle_sha256': hashlib.sha256(allocation_path.read_bytes()).hexdigest(),
                                 'model_sha256': model_hash, 'mode': args.support_allocation}
        if transfer is not None:
            allocation_provenance['scene_transfer'] = transfer
    if args.approach_distance_m is not None:
        # Validate the existing gain model first. Only the scene is transformed
        # to the shared fixed origin. Gains remain inactive on approach.
        gain_model_friction = scenario['friction']
        set_approach_start(model, scenario, args.approach_distance_m,
                           stop_gap_m=RESPONSIVE_STOP_GAP_M if responsive else None, lift_scene=lift_scene)
        if allocation_provenance is not None:
            allocation_provenance['approach_start'] = {
                'simulation_model_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                'gain_model_friction': gain_model_friction,
                'simulation_road_friction': scenario['friction'],
                'scene_transform': 'fixed origin, translated pit and road markers, common dry road',
                'gain_activation': 'after approach and stationary settle',
            }
    centered_provenance = None
    if args.centered_payload_trial:
        length_m = float(scenario['length_m'])
        # The smooth-road tire projects the steep lip along its local plane.
        # Retract the swing wheel and extend the opposite support on that axle.
        depth = float(scenario["depth_m"])
        # Partial extension near 28 cm unloads the weak support during
        # front braking and rear launch on long pits. Ramp to the 30 cm
        # calibration over one scene grid step, then hold that minimum.
        # Only the controller schedule changes, never the pit geometry.
        gain_depth = depth
        if .26 < depth < .30:
            gain_depth = float(np.interp(depth, (.26, .27), (.26, .30)))
        # Shortening the stop at the longest pits briefly unloads the
        # diagonal support. Lengthen the ramp and start braking earlier by
        # half the entry speed times the added duration (same stop point).
        # High-extension cases use a separate calibrated load distribution.
        brake_blend = (float(np.clip((length_m-.96)/.04, 0., 1.))
                       if args.engineering_profile and gain_depth <= .26 else 0.)
        added_time = .225*brake_blend
        added_lead = .5*(front_config.crawl_speed_kph/3.6)*added_time
        knots = (.11, .26, .34)
        front_config = replace(
            front_config, lip_retraction_n=float(np.interp(gain_depth, knots, (0., 3600., 5075.))),
            lip_support_n=float(np.interp(gain_depth, knots, (0., 0., 3490.))),
            calibrated_preload_n=(5230., -1970., -9850., 11300.),
            calibrated_support_ref_n=(6580., 0., 850., 6000.),
            calibrated_braking_support_n=20., preload_max_reference_rate=1.,
            ready_attitude_limit_deg=7.85, rl_support_force_n=0.,
            crawl_accel_ramp_s=1.65, stop_ramp_s=3.9 - 2.1 * max(0., length_m - .75) + added_time,
            brake_start_before_far_edge_m=min(.72 + added_lead, .9 * length_m),
            # Measured at 26 cm in the centered MF52 hold, FL/RL/RR,
            # independent +/-250 N pulses, 2.6-3.0 s settled averages.
            calibrated_swing_gain=((-0.02885255, 0.00167363, 0.00343668),
                                   (0.04151996, -0.01027985, 0.02680389),
                                   (-0.01285822, 0.00727501, -0.02852618)),
            support_feedback_limit_n=950., calibrated_support_ridge=.08,
            calibrated_support_leak_s=11.)
        # Bring the roll relief in earlier for high axle extension. The
        # measured peak occurs as rear crawl transitions to braking, before
        # the delayed force loop can fully build its correction.
        extension = float(np.clip((gain_depth-.30)/.04, 0., 1.)) if args.engineering_profile else 0.
        rear_config = replace(
            rear_config, lip_retraction_n=float(np.interp(gain_depth, knots, (0., 9500., 18700.))),
            lip_support_n=float(np.interp(gain_depth, knots, (0., 0., 8410.))),
            calibrated_preload_n=(-4300., 7600., 5100., 4200.),
            calibrated_lift_delta_n=(-150. + float(np.interp(gain_depth, knots, (0., 0., 580.))), 250., -100., -1250.),
            calibrated_crawl_delta_n=(-40., -39., -24., -170.),
            calibrated_brake_delta_n=(148., -560., 175., -1390.),
            calibrated_rebound_relief_mm=-141.,
            calibrated_rebound_gain_n_mm=125., calibrated_rebound_max_n=1350. + 550.*extension,
            calibrated_roll_relief_deg=8.65 - .45*extension,
            calibrated_roll_relief_n_deg=1150., calibrated_roll_swing_ratio=.12,
            calibrated_launch_fl_trim_n=75.,
            # Greater axle extension reduces the rear wheel's available run-up.
            crawl_accel_ramp_s=min(2.85 - 3.5 * max(0., length_m - .8),
                                   float(np.interp(gain_depth, knots, (2.85, 2.85, 2.35)))),
            stop_ramp_s=3.65,
            lower_ramp_s=float(np.interp(gain_depth, knots, (3.2, 3.2, 7.2))),
            return_ramp_s=float(np.interp(gain_depth, knots, (4.8, 4.8, 9.6))),
            brake_start_before_far_edge_m=min(.30, .38 * length_m),
            # Leave a complete 0.5 s history + 2 s prediction window at rest.
            post_complete_observe_s=3.0,
            posture_target_roll_deg=-6.5, posture_target_clearance_m=.015,
            posture_timeout_s=6., settle_dwell_s=4.)
        original_sha = hashlib.sha256(path.read_bytes()).hexdigest()
        path.write_text(center_rear_payload(path.read_text(encoding='utf-8')), encoding='utf-8')
        centered_provenance = dict(profile_id=CENTERED_PAYLOAD_PROFILE_ID,
                                   original_model_sha256=original_sha,
                                   model_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                   vehicle_sha256=vehicle_identity(path),
                                   experimental=True,
                                   feedback_seed='centered force calibration; MF52 FR swing central difference +/-250 N')
        if args.rear_preload_fl_unload_n is not None:
            if rear_config.calibrated_preload_n is None:
                parser.error('rear preload FL unload trial needs the calibrated centered posture')
            if (not np.isfinite(args.rear_preload_fl_unload_n) or
                    not -8000. <= args.rear_preload_fl_unload_n <= 0.):
                parser.error('rear preload FL unload must be within [-8000, 0] N')
            rear_config = replace(
                rear_config,
                calibrated_preload_n=(args.rear_preload_fl_unload_n,) +
                                     tuple(rear_config.calibrated_preload_n[1:]))
        if args.front_stop_ramp_s is not None:
            front_config = replace(front_config, stop_ramp_s=args.front_stop_ramp_s)
        if args.centered_front_brake_lead_m is not None:
            if (not np.isfinite(args.centered_front_brake_lead_m) or
                    not 0. < args.centered_front_brake_lead_m < length_m):
                parser.error("centered front braking lead must be within the pit length")
            front_config = replace(
                front_config, brake_start_before_far_edge_m=args.centered_front_brake_lead_m)
        if args.front_braking_support_n is not None:
            if (not np.isfinite(args.front_braking_support_n) or
                    not 0. <= args.front_braking_support_n <= 4000.):
                parser.error("front braking support must be within [0, 4000] N")
            front_config = replace(front_config,
                                   calibrated_braking_support_n=args.front_braking_support_n)
        if args.front_rl_support_ref_n is not None:
            if (not np.isfinite(args.front_rl_support_ref_n) or
                    not 0. <= args.front_rl_support_ref_n <= 6000.):
                parser.error("front RL support reference must be within [0, 6000] N")
            reference = front_config.calibrated_support_ref_n
            if reference is None:
                parser.error("front RL support reference needs the calibrated centered posture")
            front_config = replace(
                front_config,
                calibrated_support_ref_n=(reference[0], reference[1],
                                          args.front_rl_support_ref_n, reference[3]))
        if args.front_hold_attitude_abort_deg is not None:
            if (not np.isfinite(args.front_hold_attitude_abort_deg) or
                    not 0. < args.front_hold_attitude_abort_deg <= 15.):
                parser.error("front hold attitude guard must be within (0, 15] deg")
            front_config = replace(front_config,
                                   hold_attitude_abort_deg=args.front_hold_attitude_abort_deg)
        if args.rear_preload_rr_n is not None:
            if (not np.isfinite(args.rear_preload_rr_n) or
                    not -8000. <= args.rear_preload_rr_n <= 8000.):
                parser.error("rear preload RR force must be within [-8000, 8000] N")
            if rear_config.calibrated_preload_n is None:
                parser.error("rear preload RR trial needs the calibrated centered posture")
            rear_config = replace(
                rear_config,
                calibrated_preload_n=tuple(rear_config.calibrated_preload_n[:3]) +
                                     (args.rear_preload_rr_n,))
        if args.rear_crawl_accel_ramp_s is not None:
            if (not np.isfinite(args.rear_crawl_accel_ramp_s) or
                    not .5 <= args.rear_crawl_accel_ramp_s <= 8.):
                parser.error("rear crawl acceleration ramp must be within [0.5, 8] s")
            rear_config = replace(rear_config, crawl_accel_ramp_s=args.rear_crawl_accel_ramp_s)
        if args.rear_launch_fl_trim_n is not None:
            if (not np.isfinite(args.rear_launch_fl_trim_n) or
                    not -2000. <= args.rear_launch_fl_trim_n <= 2000.):
                parser.error("rear launch FL trim must be within [-2000, 2000] N")
            rear_config = replace(rear_config, calibrated_launch_fl_trim_n=args.rear_launch_fl_trim_n)
        if args.rear_preload_n is not None:
            try:
                values = tuple(float(part) for part in args.rear_preload_n.split(','))
            except ValueError:
                parser.error("rear preload pattern must be four comma-separated forces")
            if (len(values) != 4 or not all(math.isfinite(v) for v in values) or
                    any(abs(v) > 18200. for v in values)):
                parser.error("rear preload pattern must be four finite forces within the simulation limits")
            rear_config = replace(rear_config, calibrated_preload_n=values)
        if args.rear_crawl_delta_n is not None:
            try:
                values = tuple(float(part) for part in args.rear_crawl_delta_n.split(','))
            except ValueError:
                parser.error("rear crawl delta pattern must be four comma-separated forces")
            if (len(values) != 4 or not all(math.isfinite(v) for v in values) or
                    any(abs(v) > 6000. for v in values)):
                parser.error("rear crawl delta pattern must be four finite forces within +/-6000 N")
            rear_config = replace(rear_config, calibrated_crawl_delta_n=values)
        if args.rear_crawl_fl_delta_n is not None:
            if (not np.isfinite(args.rear_crawl_fl_delta_n) or
                    not -2000. <= args.rear_crawl_fl_delta_n <= 2000.):
                parser.error("rear crawl FL delta must be within [-2000, 2000] N")
            rear_config = replace(
                rear_config,
                calibrated_crawl_delta_n=(args.rear_crawl_fl_delta_n,) +
                                         tuple(rear_config.calibrated_crawl_delta_n[1:]))
    controller = FullRightSideController(
        scenario=scenario,
        rr_gain_per_coupled_force=float(
            gain[3, 1] + REAR_CYCLE_RUN.preload_feedback_fl_per_fr * gain[3, 0]),
        identify_rr_swing=args.identify_rr_swing,
        steer_probe_deg=args.steer_probe_deg,
        front_steering_feedback=args.front_steering_feedback,
        contact_gains=contact_gains,
        allocation=allocation,
        disturbance=disturbance,
        path_reference=StaticPathReference() if args.average_path_reference else None,
        rear_config=rear_config, front_config=front_config)
    noise_config = ObservationNoiseConfig(seed=args.noise_seed,
                                         period_s=front_config.control_period_s,
                                         feedback_delay_s=args.feedback_delay_s)
    trial = (NoisyFeedbackTrial(controller, front_run.EXPORTS, front_config,
                               noise_config) if args.measurement_noise else None)
    command = trial or controller
    left_side = lift_scene is not None and lift_scene.side == 'left'
    if left_side:
        command = SideMirror(front_run.EXPORTS).wrap(command)
    if args.centered_payload_trial:
        from ddevsim.vehicle_profiles.mf52 import NativeActuation
        command = NativeActuation(command)
    dynamics = None
    if args.dynamics_episode_id:
        from ddevsim.dynamics_data.expert_capture import ExpertCapture
        dynamics = ExpertCapture((*front_run.IMPORT_NAMES, STEERING_IMPORT),
                                 front_run.EXPORTS, native_log_period_s=.005,
                                 max_duration_s=args.stop_at or 125.)
    training = None
    export_names = front_run.EXPORTS
    import_names = (*front_run.IMPORT_NAMES, STEERING_IMPORT)
    if args.lift_training_capture:
        from ddevsim.dynamics_data.lift_training import WindowRecorder, add_exports, phase_label
        training = WindowRecorder()
        export_names = add_exports(model, export_names)
        physical_command = command
        label = None

        def command(now_s, values):
            nonlocal label
            approach = controller.approach
            if approach is not None and not approach.ready:
                stage, active = 'approach', approach
            elif controller.rear_started:
                stage, active = 'rear', controller.rear
            else:
                stage, active = 'front', controller.front
            action = physical_command(now_s, values[:len(front_run.EXPORTS)])
            label = phase_label(lift_scene.side, stage,
                                active.phase if stage == 'approach' else active.mode)
            return action

        def record_step(t0, t1, before, action, after):
            training.append(t0, t1, before[:len(export_names)], action, after[:len(export_names)], label)

    # The STI road gets physical wheel coordinates before any left-side mirroring.
    # Only the solver sees the appended hub angles. Keep the 50 Hz contract stable.
    solver_exports, contact = export_names, None
    plant_record = None
    if args.centered_payload_trial:
        from ddevsim.vehicle_profiles.tandem.binding import prepare
        from ddevsim.vehicle_profiles.tandem.identity import recipe
        from ddevsim.vehicle_profiles.mf52 import configure_dynamic_plant, verify_dynamic_plant
        plant_record = configure_dynamic_plant(model, import_names)
        solver_exports, contact = prepare(model, export_names, scenario)
    if args.engineering_profile:
        from ddevsim.vehicle_profiles.engineering import Engineering
        if training is not None:
            from ddevsim.dynamics_data.request_trace import RecordingEngineering as Engineering
        command = Engineering(command, export_names, model, args.engineering_profile)

    def native_command(now_s, values):
        if contact is not None:
            contact.update(now_s, values)
            contact.install()
        return command(now_s, values[:len(export_names)])

    native = run_stepwise(model / "simfile.sim", native_command,
                          None if dynamics else output / "native_5ms.csv",
                          import_names, solver_exports, log_decimation=10,
                          transition_sink=(record_step if training is not None else
                                           dynamics.on_transition if dynamics else None),
                          transition_every_step=training is not None,
                          demonstration_dir=(output / 'demonstration' if capture_enabled else None),
                          stop_at_s=args.stop_at,
                          stop_when=(lambda now_s: (
                              (controller.approach is not None and controller.approach.failed) or
                              (controller.front.mode == "COMPLETE" and
                               controller.front.abort_reason is not None and
                               now_s - controller.front.lower_start_s >=
                               front_config.lower_ramp_s + front_config.return_ramp_s +
                               rear_config.post_complete_observe_s) or (
                              controller.rear.mode == "RR_COMPLETE" and
                              controller.rear.mode_start_s is not None and
                              now_s - controller.rear.mode_start_s >=
                              rear_config.post_complete_observe_s))))
    if plant_record is not None:
        plant_record = verify_dynamic_plant(model, plant_record)
        contact_record = contact.write(output, final_time_s=native['final_time_s'])
        plant_record.update(contact_recipe=recipe(), contact_callback=contact_record)
        if not contact_record['interface_valid']:
            raise RuntimeError('invalid tandem contact interface, see contact_callback.json')
        if args.engineering_profile:
            plant_record['engineering'] = command.finish()
        centered_provenance.update(model_sha256=plant_record["par_sha256"],
                                   vehicle_sha256=vehicle_identity(path))
    front_rows = trial.front_truth.rows if trial else controller.front.rows
    rear_rows = trial.rear_truth.rows if trial else controller.rear.rows
    if trial and dynamics is None:
        _write_rows(output / "front_observed_20ms.csv", controller.front.rows)
        _write_rows(output / "rear_observed_20ms.csv", controller.rear.rows)
    if dynamics is None:
        if controller.approach is not None:
            _write_rows(output / 'approach_control_20ms.csv', controller.approach.rows)
        _write_rows(output / "front_control_20ms.csv", front_rows)
        _write_rows(output / "rear_control_20ms.csv", rear_rows)
    path_yo = trial.path_reference_yo_m if trial else controller.front.initial_yo_m
    path_yaw = trial.path_reference_yaw_deg if trial else controller.front.initial_yaw_deg
    front_result = front_run.evaluate_control_rows(
        front_rows, crawl=True, scenario=scenario,
        native_completed=native["status"] == "COMPLETED",
        abort_reason=controller.front.abort_reason,
        path_reference_yo_m=path_yo,
        path_reference_yaw_deg=path_yaw, config=front_config)
    result = evaluate_full_cycle(front_result, controller.rear, scenario,
                                 native["status"] == "COMPLETED",
                                 truth_rows=rear_rows,
                                 path_reference_yo_m=path_yo,
                                 path_reference_yaw_deg=path_yaw)
    if controller.approach is not None:
        report = controller.approach.summary()
        result['approach'] = {**report, 'config': asdict(controller.approach.config)}
        result['criteria'].update(report['criteria'])
        if not all(report['criteria'].values()):
            result['status'] = 'FAIL'
    if disturbance is not None:
        report = disturbance.summary()
        result['force_disturbance'] = report
        passed = report['delivered']
        result['criteria']['disturbance_trial_delivered'] = passed
        if not passed:
            result['status'] = 'FAIL'
    result["fr_abort_reason"] = controller.front.abort_reason
    result["measurement_noise"] = {
        "enabled": args.measurement_noise, "config": asdict(noise_config),
        "acceptance_source": "plant_truth",
        "control_path_reference_yo_m": controller.front.initial_yo_m,
        "control_path_reference_yaw_deg": controller.front.initial_yaw_deg,
        "load_observation_floor_n": 0.0,
        "ideal_channels": "contact geometry, CoM, clearance, rates, travel, wheel speed",
        "delay_scope": "all exported observation channels; controller timestamp remains current",
        "delay_sampling": "control-period packets, causal hold, first packet during warmup",
        "maximum_logged_age_s": max((r.get("measurement_age_s", 0.)
                                       for r in front_rows + rear_rows), default=0.),
    }
    result["model_tuning"] = {
        "original_kinematics": args.original_kinematics,
        "clamp_ride_tables": (not args.original_kinematics and
                              RIGHT_SIDE_MODEL.clamp_ride_tables),
        "lateral_ride_scale": (1.0 if args.original_kinematics else
                               args.lateral_ride_scale),
        "steering_import": STEERING_IMPORT,
    }
    result["efficiency_profile"] = args.efficiency_profile
    result["rear_control_profile"] = args.rear_control_profile
    result["front_steering_feedback"] = args.front_steering_feedback
    result['path_reference_estimation'] = {
        'averaged': args.average_path_reference,
        'config': asdict(PATH_REFERENCE),
        'sample_count': controller.path_reference.sample_count if controller.path_reference else 1,
        'scope': 'INIT_SETTLE trailing window; freeze on existing settle-to-preload transition; shared FR/RR reference',
    }
    result['feedback_health_config'] = asdict(FEEDBACK_HEALTH)
    result["controller_config"] = {
        "front": asdict(front_config), "rear": asdict(rear_config),
    }
    result['identified_gain_provenance'] = gain_provenance
    if centered_provenance is not None:
        result['vehicle_profile'] = centered_provenance
        result['dynamic_plant'] = plant_record
        result['contact_callback'] = contact_record
        result['criteria']['contact_callback_interface'] = contact_record['interface_valid']
        if args.engineering_profile:
            result['engineering'] = plant_record['engineering']
            result['criteria']['engineering'] = result['engineering']['passed']
            if not result['engineering']['passed']:
                result['status'] = 'FAIL'
    if allocation is not None:
        result['support_allocation'] = {**allocation.summary(), 'config': asdict(allocation.config),
                                         'provenance': allocation_provenance}
    result["front_timing_config"] = {
        "init_settle_s": front_config.init_settle_s,
        "preload_max_reference_rate": front_config.preload_max_reference_rate,
        "lift_ramp_s": front_config.lift_ramp_s,
        "hold_s": front_config.three_wheel_hold_s,
        "lower_ramp_s": front_config.lower_ramp_s,
        "return_ramp_s": front_config.return_ramp_s,
    }
    result["scenario"] = {key: scenario[key] for key in
                          ("start_station_m", "length_m", "width_m", "depth_m",
                           "friction")}
    result["scenario"]["vehicle_start_offset_m"] = args.vehicle_start_offset_m
    result["scenario"]["approach_distance_m"] = scenario["approach_distance_m"]
    if lift_scene is not None:
        result['scenario'].update(side=lift_scene.side, center_y_m=lift_scene.center_y_m,
                                  wheel_sequence=lift_scene.wheel_sequence)
        result['diagnostic_coordinates'] = 'right-side canonical' if left_side else 'physical'
    if controller.approach is not None:
        for key in ('vehicle_start_station_m', 'pre_lift_stop_station_m'):
            result['scenario'][key] = scenario[key]
    result["rear_speed_config"] = {
        "target_kph": rear_config.crawl_speed_kph,
        "minimum_pit_kph": rear_config.min_pit_speed_kph,
        "accel_ramp_s": rear_config.crawl_accel_ramp_s,
        "preload_fl_force_n": rear_config.preload_fl_force_n,
        "preload_fr_force_n": rear_config.preload_fr_force_n,
        "preload_rl_force_n": rear_config.preload_rl_force_n,
        "lift_force_n": rear_config.lift_force_n,
        "posture_fl_force_n": rear_config.posture_fl_force_n,
        "posture_hold_fl_force_n": rear_config.posture_hold_fl_force_n,
    }
    result["front_speed_config"] = {
        "target_kph": front_config.crawl_speed_kph,
        "minimum_pit_kph": front_config.crawl_min_speed_kph,
        "accel_ramp_s": front_config.crawl_accel_ramp_s,
        "lift_force_n": front_config.fr_lift_force_n,
        "support_feedback_limit_n": front_config.support_feedback_limit_n,
        "brake_lead_m": front_config.brake_start_before_far_edge_m,
        "stop_ramp_s": front_config.stop_ramp_s,
        "stop_support_slew_n_s": front_config.stop_support_slew_n_s,
    }
    result["front"] = front_result
    result["native"] = native
    # Preserve the expert's assessment even if the optional SSH upload fails.
    (output / "result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    if training is not None:
        from ddevsim.dynamics_data.lift_training import pit_vertices, schema, training_arrays
        arrays = training_arrays(training, export_names, result['scenario'])
        with (output / 'training.npz.part').open('wb') as stream:
            np.savez_compressed(stream, **arrays)
        (output / 'training.npz.part').replace(output / 'training.npz')
        metadata = dict(dynamic_plant=plant_record, channels=schema(export_names, import_names),
                        scenario=result['scenario'], side=lift_scene.side,
                        pit_vertices_world_m=pit_vertices(result['scenario']).tolist(),
                        scene_source='TruckSim configured road geometry and native ego pose',
                        sample_period_s=.02, native_step_s=.0005, samples=len(arrays['t0_s']),
                        excluded_tail_steps=training.tail_steps,
                        phase_events=training.events, expert_strategy='wheel_lift',
                        task_status=result['status'], full_quality_pass=result['status'] == 'PASS',
                        initial_state_native=arrays['state_before_native'][0].tolist())
        (output / 'training.json').write_text(json.dumps(metadata, indent=2) + '\n', encoding='utf-8')
        result['training_capture'] = dict(samples=metadata['samples'], schema_version=2)
    if dynamics is not None:
        phase_events = []
        for scope, rows in (("APPROACH", controller.approach.rows if controller.approach else ()),
                            ("FR", front_rows), ("RR", rear_rows)):
            previous = None
            for row in rows:
                if row.get("mode") != previous:
                    phase_events.append(dict(time_s=float(row["time_s"]),
                                             scope=scope, phase=row.get("mode")))
                    previous = row.get("mode")
        result["dynamics_episode"] = dynamics.send(
            args.dynamics_episode_id, scenario_id="S2_wheel_lift",
            scenario_parameters=scenario, vehicle_model=model / "run_all.par",
            expert_strategy="wheel_lift", native_result=native,
            strategy_result=result, random_seed=args.noise_seed,
            phase_events=phase_events)
        from ddevsim.dynamics_data.expert_capture import prune_native_output
        result["native_temp_pruned_files"] = prune_native_output(output)
    (output / "result.json").write_text(json.dumps(result, indent=2),
                                        encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "native"},
                     indent=2))


