"""Fixed-target traversal using the existing per-wheel contact and body feedback."""

import math

import numpy as np

from .controller import WHEELS
from .event_controller import EventCrawlStrategy


def run_up_distance(config):
    """Conservative room for the shaped reference and settling before entry."""
    speed = config.crossing_kph / 3.6
    accel = config.event.reference_acceleration_m_s2
    jerk = config.event.reference_jerk_m_s3
    minimum=4. if config.policy=='adaptive_speed' else 12.
    return max(minimum, math.ceil(speed**2 / (2 * accel) + speed * (accel / jerk + 2.5) + 2.))


class FixedSpeedStrategy(EventCrawlStrategy):
    policy_name = 'fixed_speed'
    task_version = 'fixed_speed_v1'

    def reset(self, context):
        super().reset(context)
        # Bound spatial lead at higher speed so one axle's preview neither
        # skips the short pit nor anticipates the next axle's event.
        self.preview_s = min(self.preview_s, .24 / (self.config.crossing_kph / 3.6))
        self.observation_age_s = 0.

    def step(self, observation):
        self.observation_age_s = max(0., observation.time_s - observation.observed_at_s)
        command = super().step(observation)
        if self.motor_context is not None and observation.time_s >= self.config.settle_s:
            self.motor_context['body_speed_at_outer_tick_m_s'] = observation.values_si['Vx']
            self.motor_context['reference_acceleration_m_s2'] = self.planner.acceleration
        return command

    def _suspension_points(self, positions, velocity):
        moving_speed = float(np.linalg.norm(velocity))
        preview_s = min(self.preview_s, .24 / moving_speed) if moving_speed else self.preview_s
        return positions + (self.observation_age_s + preview_s) * velocity

    def _running_target(self, xs):
        self.ceiling = self.config.crossing_kph / 3.6
        return self.ceiling

    def _climb_assist_weight(self, speed):
        existing=super()._climb_assist_weight(speed)
        gain=self.config.event.climb_feedforward_floor
        if not gain:
            return existing
        if self.stop_latched or self.speed_reference<=0.:
            return 0.
        trim=float(np.clip((1.18*self.speed_reference-speed)/(.18*self.speed_reference),0.,1.))
        depth=float(np.clip((self.scene['depth_m']-.02)/.04,0.,1.))
        return max(existing,gain*trim*depth)

    def _torque_priority(self, stations, lateral):
        gain=self.config.event.exit_torque_redistribution
        if not gain or self.stop_latched:
            return None
        scene=self.scene
        to_exit=scene['start_station_m']+scene['length_m']-stations
        exposed=np.clip((.45-to_exit)/.25,0.,1.)*np.clip((to_exit+.25)/.16,0.,1.)
        covered=abs(lateral-scene['center_y_m'])<scene['width_m']/2-scene['edge_transition_m']
        depth=np.clip((scene['depth_m']-.02)/.04,0.,1.)
        return 1.-gain*depth*exposed*covered

    def _drive_request(self, total, grade_torque, x, dt):
        # Inertial feedforward for the start and stop ramps. At steady speed
        # the existing PI and grade compensation handle longitudinal loads.
        mass = float(self.fz0.sum()) / 9.80665
        radius = np.clip([x['RRE_'+w+'i'] for w in WHEELS], .18, .30).mean()
        ramp_torque = mass * radius * self.planner.acceleration
        request = super()._drive_request(total + ramp_torque, grade_torque, x, dt)
        self.event_record['ramp_torque_nm'] = float(ramp_torque)
        return request

    def _force_request(self, ff, feedback, x, j, load, dt):
        request = super()._force_request(ff, feedback, x, j, load, dt)
        # Reduce upward pull before it can unload a covered wheel. Use live
        # load for the guard rather than the slow load feedback estimate.
        edge = np.array([p in ('PREPARE', 'ENTRY', 'BOTTOM', 'CLIMB', 'UNLOADED',
                              'RECONTACT') for p in self.wheel_state['phases']])
        support = np.clip((load / np.maximum(self.fz0, 300.) - .35) / .35, 0., 1.)
        guarded = np.where(edge & (request < 0.), request * support, request)
        self.force_components['contact_guard_force_n'] = guarded.tolist()
        return guarded
