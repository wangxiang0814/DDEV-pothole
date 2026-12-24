"""Choose the reference and suspension settings from the known pit geometry."""

import math

import numpy as np

from .event_controller import EventCrawlStrategy
from .fixed_speed import FixedSpeedStrategy


DEPTH_SPEED_KPH = {
    'right_track': ((0.,25.), (.02,25.), (.03,3.), (.04,3.), (.06,.975), (.08,.8), (.10,.65), (.14,.6)),
    'wide': ((0.,25.), (.01,25.), (.02,12.), (.03,3.), (.04,3.), (.05,1.4), (.06,.78), (.08,.6)),
}
PRIORITY_SPEED_KPH = {
    'right_track': ((0.,25.), (.02,25.), (.03,5.), (.06,4.5), (.08,4.), (.14,2.)),
    'wide': ((0.,25.), (.01,25.), (.02,12.), (.03,5.), (.06,4.), (.08,3.)),
}
PRIORITY_DEPTH_M = {'right_track': .08, 'wide': .06}
RECOVERY_DISTANCE_M = 2.5
PRIORITY_TASK = 'traction_priority_v2'

DEPTH_STUDY_M = {'right_track': .14, 'wide': .06}
REFERENCE_WIDTH_M = {'right_track': .9, 'wide': 1.8}


def depth_factor(length, width, edge, reference_width):
    return (max(1., .8/length)**.35 * max(1., .05/edge)**.5 *
            max(1., width/reference_width)**.5)


def select_speed(case_id, scene, *, speed_cap_kph=25., deep_speed_scale=1., traction_priority=False):
    """Apply a conservative geometry penalty to the nominal depth curves."""
    depth, length, width, edge = (float(scene[key]) for key in
                                 ('depth_m','length_m','width_m','edge_transition_m'))
    curve_id = 'right_track' if case_id == 'left_track' else case_id
    if curve_id not in DEPTH_SPEED_KPH or not all(math.isfinite(v) and v>0. for v in (depth,length,width,edge)):
        raise ValueError('positive geometry and a supported shallow pit are required')
    if not .6 <= speed_cap_kph <= 25. or not .4 <= deep_speed_scale <= 1.:
        raise ValueError('adaptive speed tuning exceeds the research range')
    factor = depth_factor(length, width, edge, REFERENCE_WIDTH_M[curve_id])
    effective_depth=depth*factor
    curves = PRIORITY_SPEED_KPH if traction_priority else DEPTH_SPEED_KPH
    tested_depth = PRIORITY_DEPTH_M if traction_priority else DEPTH_STUDY_M
    depths,speeds=zip(*curves[curve_id])
    base=float(np.interp(effective_depth,depths,speeds))
    severity=float(np.clip((effective_depth-.035)/.025,0.,1.))
    target=float(np.clip(base*(1.-severity*(1.-deep_speed_scale)),.6,speed_cap_kph))
    return dict(revision=PRIORITY_TASK if traction_priority else 'geometry_depth_curves_v3',case_id=case_id,depth_m=depth,length_m=length,
                width_m=width,edge_transition_m=edge,effective_depth_m=effective_depth,
                speed_cap_kph=speed_cap_kph,nominal_target_kph=base,deep_speed_scale=deep_speed_scale,
                target_kph=round(target,3),
                inside_depth_study=effective_depth<=tested_depth[curve_id]+1e-9)


def edge_reference(selection):
    """Target at the lips. The approach and flat recovery have their own profiles."""
    if selection['depth_m'] <= .02:
        return 0.
    depth = selection['effective_depth_m']
    curve = (2.8, 2.1, 1.35, .90, .78)
    return min(selection['target_kph'], round(float(np.interp(depth, (.03,.04,.05,.06,.08), curve)), 3))


def configure_adaptive(case_id, scene, initial, tuning, *, hold_kph=None):
    """Freeze one target and a geometry-dependent set of control parameters."""
    options=dict(tuning)
    mix=float(options.pop('suspension_mix',1.))
    if not 0.<=mix<=1.:
        raise ValueError('suspension mix must lie within 0..1')
    priority = initial.get('traction_priority', False)
    selection=select_speed(case_id,scene,traction_priority=priority,**options)
    if hold_kph is not None:
        if not priority or not .6 <= hold_kph <= options.get('speed_cap_kph',25.):
            raise ValueError('constant speed outside the available run-up or configured speed cap')
        selection.update(recommended_kph=selection['target_kph'],target_kph=hold_kph,
                         requested_kph=hold_kph,constant_speed=True)
    speed=selection['target_kph']
    config=dict(initial,cruise_kph=speed,crossing_kph=speed)
    event=dict(initial.get('event',{}))
    fast=float(np.clip((speed-3.)/9.,0.,1.))
    for key,value in dict(torque_preview_s=.04,climb_geometry_lag_m=0.,speed_kp=640.,
                          motor_slip_gain=100.,motor_slip_derivative=20.).items():
        config[key]=(1.-fast)*config.get(key,value)+fast*value
    for key,value in dict(descent_brake_gain=.5,descent_lead_m=0.,climb_feedforward_floor=0.,
                          exit_torque_redistribution=0.,speed_accel_gain=0.,
                          exit_contact_transport_blend=0.,state_torque_transfer=0.).items():
        event[key]=(1.-fast)*event.get(key,value)+fast*value
    severity=float(np.clip((selection['effective_depth_m']-.04)/.04,0.,1.))
    wide_depth=min(1.,2.*severity) if case_id=='wide' else 0.
    # On a wide pit both wheels can lose support together. Preserve more
    # body height and reduce the amount of unloading on the climb.
    adjustment=mix*severity*(1.-.55*wide_depth)
    road_follow=event.get('road_follow_fraction',.25)
    event['road_follow_fraction']=(1.-mix*wide_depth)*road_follow+mix*wide_depth*min(road_follow,.08)
    if wide_depth:
        climb=event['climb_feedforward_floor']
        event['climb_feedforward_floor']=(1.-wide_depth)*climb+wide_depth*min(climb,.15)
        for key,preview in (('descent_lead_m',.16),('descent_brake_gain',.85)):
            event[key]=(1.-wide_depth)*event[key]+wide_depth*preview
    for key,default,delta in (
        ('suspension_preview_s',.14,.25),('recontact_ff_scale',.20,-.10),
        ('exit_load_reduction',.25,.26),('edge_damper_compensation',.20,-.12),
    ):
        event[key]=event.get(key,default)+adjustment*delta
    config['fast_load_gain']=config.get('fast_load_gain',.50)+adjustment*.12
    if priority:
        # Do not unload a climbing tire or counteract the passive damper.
        event.update(exit_load_reduction=0., edge_damper_compensation=0.,
                     speed_accel_gain=0., descent_brake_gain=.25,
                     exit_torque_redistribution=.45, state_torque_transfer=0.)
        config['exit_relief_n'] = 0.
    if hold_kph is not None and case_id=='wide':
        # A simultaneous axle descent accelerates the truck. Concentrate
        # the downhill torque near actual entry instead of braking on flat road.
        descent = float(np.clip((scene['depth_m']-.03)/.01,0.,1.) *
                        np.clip((3.-hold_kph)/1.,0.,1.))
        # Wide deep steps excite both wheels. Bias torque towards the axle
        # on level ground and trim early lip assistance before contact.
        deep = descent*float(np.clip((scene['depth_m']-.04)/.01,0.,1.))
        event['exit_torque_redistribution'] += .30*deep
        # Full lip preview starts at 40 mm. Shift some demand to the axle on
        # flat ground while the climbing tires are still building normal load.
        # Join the existing shallow/deep schedules at 30 and 50 mm.
        selection['lip_gain_scale'] = 1.-.21*deep
        if .03 < scene['depth_m'] < .05:
            blend = 1. - abs(scene['depth_m'] - .04) / .01
            selection['exit_axle_bias'] = .42 * blend
            event['exit_torque_redistribution'] += selection['exit_axle_bias']
            # Limit early spin-up without changing the closed-loop speed target.
            selection['lip_gain_scale'] -= .10 * blend
            # Advance less torque at the front as crossing speed rises.
            # The rear needs the full ramp to avoid a second velocity dip.
            timing = blend * min(1., max(0., (hold_kph - 2.) / .30))
            selection['front_lip_peak_shift'] = .26 * timing
            selection['front_lip_delay_s'] = .020 * timing
        event['descent_brake_gain'] += .30*descent+.18*deep
        event['descent_lead_m'] = (1.-descent)*event.get('descent_lead_m',.12)+descent*.095
    config['event']=event
    selection.update(suspension_mix=mix,suspension_adaptation=adjustment)
    return config, selection


class AdaptiveSpeedStrategy(FixedSpeedStrategy):
    """Choose approach speed from geometry and apply the selected traversal policy."""

    policy_name = 'adaptive_speed'

    def reset(self, context):
        super().reset(context)
        self.flat_contact_since = None
        self.flat_exit_latched = False
        self.flat_yaw_rate = 0.
        self.brake_released = False
        self.brake_pressure_mpa = 0.
        if self.config.traction_priority:
            self.task_version = PRIORITY_TASK
        else:
            self.task_version = FixedSpeedStrategy.task_version

    def _rear_clear(self, stations, behind, end):
        if not self.config.traction_priority:
            return super()._rear_clear(stations, behind, end)
        return (self.flat_exit_latched and bool(behind) and
                min(stations[2:]) >= end + self.config.event.radius_m + RECOVERY_DISTANCE_M)

    def _contact_recovered(self, time_s):
        return self.flat_contact_since is not None and time_s - self.flat_contact_since >= .15

    def _target_speed(self, target, x, xs, t, dt, finished):
        if not self.config.traction_priority:
            return super()._target_speed(target,x,xs,t,dt,finished)
        end = self.scene['start_station_m'] + self.scene['length_m']
        expected = np.asarray(self.wheel_state['expected'])
        clear = (all(np.asarray(self.wheel_state['crossed'])[expected])
                 and min(xs[2:]) >= end + self.config.event.radius_m)
        if not self.flat_exit_latched:
            if clear and all(self.wheel_state['contact']):
                if self.flat_contact_since is None:
                    self.flat_contact_since = t
                self.flat_exit_latched = self._contact_recovered(t)
            else:
                self.flat_contact_since = None
        if not (finished or self.stop_latched):
            if self.flat_exit_latched:
                self.phase = 'RUNOUT'
            elif clear:
                self.phase = 'RECOVERY'
        reference = super()._target_speed(target,x,xs,t,dt,finished)
        if self.stop_latched:
            speed = x['Vx']
            if self.config.flat_exit_brake:
                # Hand over symmetrically before walking speed. Hold pressure
                # once stopped, even if the measured speed subsequently drifts.
                if speed <= .20:
                    self.brake_released = True
                # The physical brake remains below its hold pressure while
                # moving. Increase clamping at the handover to resist rebound.
                self.brake_pressure_mpa = (3.4 if self.brake_released else
                    2.2*float(np.clip((.85-speed)/.65,0.,1.)))
            elif speed <= .075:
                self.brake_released = True
        return reference

    def _running_target(self, xs):
        target = super()._running_target(xs)
        if self.config.edge_speed_kph and not self.flat_exit_latched:
            remaining = self.scene['start_station_m'] - max(xs[:2])
            # Reserve distance to settle before contact. Keep the same speed
            # until the rear axle also clears the lip.
            edge = self.config.edge_speed_kph/3.6
            blend = float(np.clip((remaining-.85)/3.3, 0., 1.))
            ceiling = edge + (target-edge)*blend*blend*(3.-2.*blend)
            target = self.ceiling = min(target, float(ceiling))
        if self.config.traction_priority and self.phase == 'RUNOUT':
            # Keep the straight runout rolling above the transition into
            # braking, without changing the selected speed at either pit edge.
            target = max(target, 4./3.6)
            self.ceiling = target
        return target

    def _steer(self, x, dt):
        if not self.config.traction_priority or not (self.flat_exit_latched or self.phase == 'RECOVERY'):
            return super()._steer(x,dt)
        self.flat_yaw_rate += -np.expm1(-dt/.07)*(x['AVz']-self.flat_yaw_rate)
        heading = x['Yaw']-self.origin['Yaw']
        lateral = x['Yo']-self.origin['Yo']
        low_speed = float(np.clip((x['Vx']-.08)/.30,0.,1.))
        command = -6.1*lateral - 12.*heading - .75*self.flat_yaw_rate
        return low_speed*float(np.clip(command,-.8,.8))

    def _force_request(self, ff, feedback, x, j, load, dt):
        request = super()._force_request(ff,feedback,x,j,load,dt)
        if self.config.traction_priority and self.flat_exit_latched:
            # Let the passive dampers settle the flat-road motion. The
            # existing force slew limit removes any residual active force.
            return np.zeros(4)
        return request

    def _speed_torque(self, speed, dt):
        if not self.config.traction_priority or self.phase in ('APPROACH','LEVELING'):
            if self.config.edge_speed_kph and self.phase == 'APPROACH':
                return float(np.clip(30.+1250.*(self.speed_reference-speed),-370.,640.))
            return super()._speed_torque(speed,dt)
        self.integral = 0.
        if self.stop_latched:
            # Release regeneration before standstill. On level ground the
            # residual speed decays by rolling resistance after release.
            if self.brake_released:
                return 0.
            regen = -750. * float(np.clip(speed - .06, 0., .45))
            if self.config.flat_exit_brake:
                regen *= float(np.clip((speed-.20)/.65,0.,1.))
            return regen
        if self.phase == 'RECOVERY':
            return 0.
        if self.phase == 'RUNOUT':
            error = self.speed_reference - speed
            return float(np.clip(400.*error + 28., -65., 200.))
        if self.config.edge_speed_kph:
            # Falling below the reference on the climbing face demands
            # more authority than ordinary cruise, particularly when
            # both tires of one axle encounter the step together.
            error = self.speed_reference-speed
            boost = 1750.*max(0., .83*self.speed_reference-speed)
            return float(np.clip(30. + 1550.*error + boost, -350., 1000.))
        progress = .72 * self.speed_reference
        sag = max(progress-speed,0.)
        overspeed = max(speed-1.32*self.speed_reference,0.)
        return float(np.clip(45. + 630.*sag - 520.*overspeed,-250.,500.))

    def _climb_assist_weight(self,speed):
        if not self.config.traction_priority:
            return super()._climb_assist_weight(speed)
        if self.phase != 'CROSSING':
            return 0.
        if self.config.edge_speed_kph:
            return super()._climb_assist_weight(speed)
        # Wheel-lip resistance remains compensated when speed is within
        # the acceptable band. Fade drive only at a substantial overspeed.
        trim = (1.40*self.speed_reference-speed)/max(.35*self.speed_reference,.05)
        return .85*float(np.clip(trim,0.,1.))

    def _drive_request(self,total,grade_torque,x,dt):
        if not self.config.traction_priority or self.phase in ('APPROACH','LEVELING'):
            return super()._drive_request(total,grade_torque,x,dt)
        if self.stop_latched or self.phase in ('RECOVERY','RUNOUT'):
            self.event_record = {'drive_requested_nm': float(total)}
            return total
        request = EventCrawlStrategy._drive_request(self,total,grade_torque,x,dt)
        yaw = abs(x['Yaw']-self.origin['Yaw'])
        lateral = abs(x['Yo']-self.origin['Yo'])
        authority = float(np.clip((.07-lateral)/.045,0.,1.) *
                          np.clip((.13-yaw)/.08,0.,1.))
        self.event_record['tracking_authority'] = authority
        return min(request,0.) + authority * max(request,0.)

    def _on_allocated(self,total,torques,dt):
        if self.config.traction_priority and self.phase not in ('APPROACH','LEVELING'):
            self.event_record.update(drive_total_request_nm=float(total),allocated_total_nm=float(torques.sum()))
        else:
            super()._on_allocated(total,torques,dt)

    def step(self, observation):
        command = super().step(observation)
        if self.config.traction_priority and self.motor_context is not None:
            self.motor_context.update(longitudinal_phase=self.phase,
                                      settled=observation.time_s >= self.config.settle_s,
                                      brake_released=self.brake_released,
                                      flat_exit_latched=self.flat_exit_latched)
        if self.config.traction_priority and self.records and self.records[-1]['time_s'] == observation.time_s:
            self.records[-1]['event']['flat_exit_latched'] = self.flat_exit_latched
            self.records[-1]['event']['brake_pressure_mpa'] = self.brake_pressure_mpa
        return command


def training_candidate(result, *, aligned_plant=False):
    """Qualify positive simulation trajectories before sending or indexing them."""
    criteria=result.get('criteria',{})
    native=result.get('native',{})
    plant=result.get('plant',{}).get('comparison') or {}
    m=result.get('metrics',{})
    sweep=result.get('chassis_diagnostic',{}).get('sweep',[])
    gap=next((row['min_gap_m'] for row in sweep if row['static_min_clearance_m']==.10),None)
    reserves=(m.get('jounce_min_m'),m.get('jounce_max_m'))
    checks=dict(
        joint_screen=bool(criteria and all(criteria.values()) and result.get('status')=='SIMULATION_PASS'
                          and result.get('simulation_pass') is True),
        native_complete=native.get('reached_configured_stop') is True,
        full_control=result.get('config',{}).get('mode')=='full',
        adopted_plant=aligned_plant or (plant.get('adopted') is True and
                                       plant.get('baseline_id')=='expert2_mf52_research_20261024'),
        nominal_actuators=result.get('capability',{}).get('diagnostic') is False,
        suspension_schedule_enabled=result.get('speed_selection',{}).get('suspension_mix',1.)>0.,
        inside_depth_study=result.get('speed_selection',{}).get('inside_depth_study') is True,
        assumed_clearance_reserve=gap is not None and gap>=.020,
        model_travel_reserve=all(v is not None for v in reserves) and reserves[0]+.149>=.020 and .155-reserves[1]>=.020,
    )
    scope = 'PARAMETERIZED_SIMULATION_EXPERT'
    if aligned_plant:
        scope = 'ALIGNED_MF52_SCHEMA' if plant.get('adopted') else 'ALIGNED_WHEEL_LIFT_PLANT'
    return dict(eligible=all(checks.values()),checks=checks,scope=scope)
