"""Choose the reference and suspension settings from the known pit geometry."""

import math

import numpy as np

from .fixed_speed import FixedSpeedStrategy


DEPTH_SPEED_KPH = {
    'right_track': ((0.,25.), (.02,25.), (.03,3.), (.04,3.), (.06,.975), (.08,.8), (.10,.65), (.14,.6)),
    'wide': ((0.,25.), (.01,25.), (.02,12.), (.03,3.), (.04,3.), (.05,1.4), (.06,.78), (.08,.6)),
}
DEPTH_STUDY_M = {'right_track': .14, 'wide': .06}
REFERENCE_WIDTH_M = {'right_track': .9, 'wide': 1.8}


def select_speed(case_id, scene, *, speed_cap_kph=25., deep_speed_scale=1.):
    """Apply a conservative geometry penalty to the nominal depth curves."""
    depth, length, width, edge = (float(scene[key]) for key in
                                 ('depth_m','length_m','width_m','edge_transition_m'))
    if case_id not in DEPTH_SPEED_KPH or not all(math.isfinite(v) and v>0. for v in (depth,length,width,edge)):
        raise ValueError('positive geometry and a supported shallow pit are required')
    if not .6 <= speed_cap_kph <= 25. or not .4 <= deep_speed_scale <= 1.:
        raise ValueError('adaptive speed tuning exceeds the research range')
    factor=(max(1., .8/length)**.35 * max(1., .05/edge)**.5 *
            max(1., width/REFERENCE_WIDTH_M[case_id])**.5)
    effective_depth=depth*factor
    depths,speeds=zip(*DEPTH_SPEED_KPH[case_id])
    base=float(np.interp(effective_depth,depths,speeds))
    severity=float(np.clip((effective_depth-.035)/.025,0.,1.))
    target=float(np.clip(base*(1.-severity*(1.-deep_speed_scale)),.6,speed_cap_kph))
    return dict(revision='geometry_depth_curves_v3',case_id=case_id,depth_m=depth,length_m=length,
                width_m=width,edge_transition_m=edge,effective_depth_m=effective_depth,
                speed_cap_kph=speed_cap_kph,nominal_target_kph=base,deep_speed_scale=deep_speed_scale,
                target_kph=round(target,3),
                inside_depth_study=effective_depth<=DEPTH_STUDY_M[case_id]+1e-9)


def configure_adaptive(case_id, scene, initial, tuning):
    """Freeze one target and a geometry-dependent set of control parameters."""
    options=dict(tuning)
    mix=float(options.pop('suspension_mix',1.))
    if not 0.<=mix<=1.:
        raise ValueError('suspension mix must lie within 0..1')
    selection=select_speed(case_id,scene,**options)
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
    config['event']=event
    selection.update(suspension_mix=mix,suspension_adaptation=adjustment)
    return config, selection


class AdaptiveSpeedStrategy(FixedSpeedStrategy):
    """Run with the geometry-selected reference latched until the final stop."""

    policy_name = 'adaptive_speed'


def training_candidate(result):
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
        adopted_plant=plant.get('adopted') is True and plant.get('baseline_id')=='expert2_mf52_research_20261024',
        nominal_actuators=result.get('capability',{}).get('diagnostic') is False,
        suspension_schedule_enabled=result.get('speed_selection',{}).get('suspension_mix',1.)>0.,
        inside_depth_study=result.get('speed_selection',{}).get('inside_depth_study') is True,
        assumed_clearance_reserve=gap is not None and gap>=.020,
        model_travel_reserve=all(v is not None for v in reserves) and reserves[0]+.149>=.020 and .155-reserves[1]>=.020,
    )
    return dict(eligible=all(checks.values()),checks=checks,scope='PARAMETERIZED_SIMULATION_EXPERT')
