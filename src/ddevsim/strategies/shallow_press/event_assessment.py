"""Versioned variable-speed task screen; legacy physical thresholds are retained."""
import numpy as np
from .assessment import assess
from .controller import WHEELS
from ddevsim.units import si_factor
from .event_phases import required_wheels


def longest_interval(mask,dt):
    edges=np.diff(np.r_[False,mask,False].astype(int))
    return float(np.max(np.flatnonzero(edges==-1)-np.flatnonzero(edges==1))*dt) if np.any(mask) else 0.


def envelope_series(xs,expected,scene,c):
    start=scene['start_station_m'];end=start+scene['length_m'];caps=[]
    for i in np.flatnonzero(expected):
        x=xs[:,i]
        before=np.sqrt((c.entry_kph/3.6)**2+2*c.braking_acceleration_m_s2*np.maximum(start-c.braking_margin_m-x,0))
        bottom=np.minimum(c.pit_kph/3.6,np.sqrt((c.climb_kph/3.6)**2+
            2*c.braking_acceleration_m_s2*np.maximum(end-c.radius_m-c.braking_margin_m-x,0)))
        caps.append(np.select([x<start-c.braking_margin_m,x<start+c.radius_m,
            x<end-c.radius_m,x<end+c.radius_m],[before,c.entry_kph/3.6,bottom,c.climb_kph/3.6],default=np.inf))
    if not caps:return np.full(len(xs),np.inf)
    cap=np.min(caps,axis=0);relevant=xs[:,expected]
    active=(relevant.max(axis=1)>=start-c.braking_margin_m)&(relevant.min(axis=1)<end+c.radius_m)
    return np.where(active,np.minimum(cap,c.pit_kph/3.6),cap)


def event_checks(values,scene,summary,config,diagnostics,*,case_id,task_version='event_crawl_v1'):
    """Independent event checks; no controller phase label is passage truth."""
    e=config.event;t=np.asarray(values['time_s']);dt=float(np.median(np.diff(t)))
    x=lambda n:np.asarray(values['exp_'+n],float)*si_factor(n)
    xs=np.column_stack([x('X_'+w) for w in WHEELS]);ys=np.column_stack([x('Y_'+w) for w in WHEELS])
    static=(t>1)&(t<config.settle_s)
    expected=required_wheels(case_id)
    observed_coverage=abs(np.median(ys[static],axis=0)-scene['center_y_m'])<scene['width_m']/2-scene['edge_transition_m']
    start=scene['start_station_m'];end=start+scene['length_m']
    crossing=(t>=config.settle_s)&(xs[:,:2].max(axis=1)>start-.5)&(xs[:,2:].min(axis=1)<end+.6)
    cap=envelope_series(xs,expected,scene,e);speed=x('Vx');excess=(speed-cap)*3.6
    times=np.array([r['time_s'] for r in diagnostics],float)
    references=np.array([r.get('speed_reference_m_s',float('nan')) for r in diagnostics],float)
    valid=(len(times)>0 and np.isfinite(times).all() and np.all(np.diff(times)>0) and
        times[0]<=config.settle_s+.03 and times[-1]>=t[-1]-.04 and np.max(np.diff(times),initial=0)<=.031 and
        summary.get('task_version')==task_version and
        all(len(r.get('event',{}).get('phases',[]))==4 for r in diagnostics) and
        np.isfinite(references).all() and np.all(references>=0))
    reference=np.interp(t,times,references) if valid else np.zeros(len(t))
    overspeed=crossing&(excess>e.speed_tolerance_kph)
    overspeed_s=longest_interval(overspeed,dt)
    excess_peak=float(np.max(excess[crossing])) if crossing.any() else float('inf')
    stall=(t>=config.settle_s+config.body_leveling_s)&(reference>.005)&(abs(speed)<np.minimum(.02,.2*reference))
    stall_s=longest_interval(stall,dt)
    observed=[]
    for i in np.flatnonzero(expected):
        def crossing_at(boundary):
            ids=np.flatnonzero((xs[:-1,i]<boundary)&(xs[1:,i]>=boundary)&(t[1:]>=config.settle_s))+1
            fraction=(boundary-xs[ids-1,i])/(xs[ids,i]-xs[ids-1,i])
            lateral=ys[ids-1,i]+fraction*(ys[ids,i]-ys[ids-1,i])
            return ids[abs(lateral-scene['center_y_m'])<scene['width_m']/2-scene['edge_transition_m']]
        entry=crossing_at(start);exit_=crossing_at(end+e.radius_m)
        entry_time=None;exit_time=None
        if len(entry):
            k=entry[0];entry_time=float(t[k]);later=exit_[t[exit_]>entry_time]
            if len(later):exit_time=float(t[later[0]])
        observed.append(dict(wheel=WHEELS[i],entered_s=entry_time,crossed_s=exit_time))
    raw_complete=bool(observed and all(r['entered_s'] is not None and r['crossed_s'] is not None for r in observed))
    state=summary.get('wheel_state') or {};entered=np.array(state.get('entered',[False]*4),bool);crossed=np.array(state.get('crossed',[False]*4),bool)
    phase_complete=(entered.shape==(4,) and crossed.shape==(4,) and expected.any() and
        bool(np.all(entered[expected]) and np.all(crossed[expected])) and raw_complete)
    moving=crossing&(abs(speed)>.02)
    reference_motion=bool(valid and moving.any() and np.all(reference[moving]>.005))
    reference_excess=(reference-cap)*3.6
    reference_peak=float(np.max(reference_excess[crossing])) if crossing.any() else float('inf')
    reference_overspeed_s=longest_interval(crossing&(reference_excess>e.speed_tolerance_kph),dt)
    tracking_excess=(speed-reference)*3.6
    tracking_peak=float(np.max(tracking_excess[crossing])) if crossing.any() else float('inf')
    tracking_overspeed_s=longest_interval(crossing&(tracking_excess>e.speed_tolerance_kph),dt)
    criteria=dict(event_diagnostics_complete=bool(valid),phase_completion=bool(phase_complete),
        event_speed_envelope=bool(crossing.any() and excess_peak<=e.max_speed_overshoot_kph and overspeed_s<=e.max_overspeed_duration_s),
        event_scene_coverage=bool(np.array_equal(observed_coverage,expected)),
        event_motion_reference=reference_motion,
        event_reference_envelope=bool(valid and crossing.any() and reference_peak<=e.max_speed_overshoot_kph and reference_overspeed_s<=e.max_overspeed_duration_s),
        event_reference_overspeed=bool(valid and crossing.any() and tracking_peak<=e.max_speed_overshoot_kph and tracking_overspeed_s<=e.max_overspeed_duration_s),
        finite_progress=bool(crossing.any() and stall_s<=e.max_uncommanded_stall_s))
    metrics=dict(event_speed_overshoot_peak_kph=excess_peak if np.isfinite(excess_peak) else None,
        event_longest_overspeed_s=overspeed_s,event_longest_uncommanded_stall_s=stall_s,
        event_total_duration_s=float(t[-1]),requested_approach_kph=config.cruise_kph,
        event_raw_crossings=observed,event_reference_overshoot_peak_kph=reference_peak if np.isfinite(reference_peak) else None,
        event_reference_overspeed_s=reference_overspeed_s,
        event_speed_above_reference_peak_kph=tracking_peak if np.isfinite(tracking_peak) else None,
        event_speed_above_reference_longest_s=tracking_overspeed_s,
        phase_reference_scope='ACTUAL_RAW_WHEEL_POSITIONS_AND_FROZEN_EVENT_CONFIG')
    return criteria,metrics


def assess_event(values,scene,summary,config,diagnostics,*,case_id):
    legacy=assess(values,scene,summary,config.settle_s,config.crossing_kph)
    result=dict(legacy);criteria=dict(legacy['criteria']);criteria.pop('speed_tracking');criteria.pop('no_exit_pause')
    event_criteria,event_metrics=event_checks(values,scene,summary,config,diagnostics,case_id=case_id)
    criteria.update(event_criteria);metrics=dict(legacy['metrics'],**event_metrics)
    passed=all(criteria.values())
    result.update(status='SIMULATION_PASS' if passed else 'FAIL',simulation_pass=passed,acceptance_pass=False,
        task_version='event_crawl_v1',scope='EVENT_CRAWL_PARAMETERIZED_SCREEN',criteria=criteria,metrics=metrics,
        assessment_revision='raw_events_reference_v3',
        legacy_assessment=dict(task_version='constant_speed_v1',status=legacy['status'],criteria=legacy['criteria'],
            requested_crossing_kph=config.crossing_kph,exit_progress=legacy['exit_progress']),
        task_change='Variable spatial speed envelope and finite progress replace constant mean speed and fixed-speed exit-pause gate; physical limits unchanged')
    return result


def assess_fixed_speed(values, scene, summary, config, diagnostics, *, case_id):
    """Screen fixed-target tracking from raw motion and commanded reference."""
    target = config.crossing_kph
    result = assess(values, scene, summary, config.settle_s, target)
    event_criteria, event_metrics = event_checks(
        values, scene, summary, config, diagnostics, case_id=case_id, task_version='fixed_speed_v1')
    criteria = dict(result['criteria'])
    criteria.pop('speed_tracking')
    criteria.update({key: event_criteria[key] for key in (
        'event_diagnostics_complete', 'phase_completion', 'event_scene_coverage', 'finite_progress')})

    stations = np.column_stack([values['exp_X_'+w] for w in WHEELS])
    expected = required_wheels(case_id)
    start = scene['start_station_m']
    radius = config.event.radius_m
    relevant = stations[:, expected]
    t = values['time_s']
    passage = ((t >= config.settle_s) & (relevant.max(axis=1) >= start-radius) &
               (relevant.min(axis=1) <= start+scene['length_m']+radius))
    speed = values['exp_Vx'][passage] * si_factor('Vx') * 3.6
    reference_error = None
    if speed.size and event_criteria['event_diagnostics_complete']:
        reference_kph = 3.6 * np.interp(t[passage], [r['time_s'] for r in diagnostics],
                                       [r['speed_reference_m_s'] for r in diagnostics])
        reference_error = float(np.max(abs(reference_kph - target)))
    error = abs(speed - target)
    p95 = float(np.percentile(error, 95)) if speed.size else None
    peak = float(error.max()) if speed.size else None
    p95_limit = max(.35, .10 * target)
    peak_limit = max(.75, .20 * target)
    criteria.update(
        fixed_speed_reference=reference_error is not None and reference_error <= .05,
        fixed_speed_tracking=p95 is not None and p95 <= p95_limit and peak <= peak_limit,
        fixed_speed_entry=speed.size > 0 and abs(float(speed[0])-target) <= p95_limit,
    )
    metrics = dict(result['metrics'], fixed_speed_target_kph=target,
                   fixed_speed_reference_peak_error_kph=reference_error,
                   fixed_speed_p95_error_kph=p95, fixed_speed_peak_error_kph=peak,
                   fixed_speed_entry_kph=float(speed[0]) if speed.size else None,
                   fixed_speed_min_kph=float(speed.min()) if speed.size else None,
                   fixed_speed_max_kph=float(speed.max()) if speed.size else None,
                   fixed_speed_p95_limit_kph=p95_limit, fixed_speed_peak_limit_kph=peak_limit,
                   event_raw_crossings=event_metrics['event_raw_crossings'])
    passed = all(criteria.values())
    result.update(criteria=criteria, metrics=metrics, simulation_pass=passed,
                  status='SIMULATION_PASS' if passed else 'FAIL',
                  task_version='fixed_speed_v1', assessment_revision='fixed_speed_reference_v1',
                  scope='FIXED_TARGET_SPEED_PARAMETERIZED_SCREEN')
    return result


def assess_traction_priority(values, scene, summary, config, diagnostics, *, case_id):
    """Keep physical gates and verify straight recovery separately from the pit."""
    from .adaptive_speed import PRIORITY_TASK, RECOVERY_DISTANCE_M

    result = assess(values, scene, summary, config.settle_s, config.crossing_kph)
    events, metrics = event_checks(values, scene, summary, config, diagnostics,
                                   case_id=case_id, task_version=PRIORITY_TASK)
    criteria = result['criteria']
    criteria.pop('speed_tracking')
    criteria.update({key: events[key] for key in (
        'event_diagnostics_complete', 'phase_completion', 'event_scene_coverage', 'finite_progress')})
    rear = np.minimum(values['exp_X_L2'], values['exp_X_R2'])
    clear = scene['start_station_m']+scene['length_m']+config.event.radius_m
    valid_runout = np.flatnonzero(rear >= clear + RECOVERY_DISTANCE_M)
    criteria['straight_runout_completed'] = bool(valid_runout.size and rear[-1] >= clear + RECOVERY_DISTANCE_M - .05)
    final_phase = summary.get('phase')
    criteria['stationary_terminal_state'] = (final_phase == 'COMPLETE' and criteria['stop_hold'])
    # Attribute slip by measured axle position, independently of controller phase.
    read = lambda name: np.asarray(values['exp_'+name])*si_factor(name)
    loaded = np.column_stack([(read('Fz_'+w)>300) & (read('CmpT_'+w+'i')>.0001) for w in WHEELS])
    slip = np.column_stack([read('AVy_'+w)*read('RRE_'+w+'i') - read('Vx') +
                            read('AVz')*(read('Y_'+w)-read('Yo')) for w in WHEELS])
    t = values['time_s']
    front = np.maximum(values['exp_X_L1'], values['exp_X_R1'])
    moving_in_pit = (front >= scene['start_station_m']-config.event.radius_m) & (rear < clear)
    flat = rear >= clear
    flat_brake = rear >= clear+RECOVERY_DISTANCE_M
    for key, window in (('pit',moving_in_pit),('runout',flat & ~flat_brake),('post_runout',flat_brake)):
        selected = loaded & (window & (t>=config.settle_s))[:, None]
        result['metrics'][key+'_loaded_slip_peak_m_s'] = float(np.max(abs(slip[selected]))) if selected.any() else None
    result['metrics'].update(event_raw_crossings=metrics['event_raw_crossings'],
                             event_longest_uncommanded_stall_s=metrics['event_longest_uncommanded_stall_s'],
                             final_rear_runout_m=float(rear[-1]-clear))
    positions = np.flatnonzero(flat & (t>=config.settle_s))
    if positions.size:
        after_clear = t >= t[positions[0]]
        settled_flat = t >= t[positions[0]] + .30
        speed = read('Vx')
        static = (t>1.) & (t<config.settle_s)
        yaw = np.rad2deg(read('Yaw') - np.median(read('Yaw')[static]))
        yaw_rate = np.rad2deg(read('AVz'))
        reverse_distance = float(np.trapz(np.maximum(-speed[after_clear],0.), t[after_clear]))
        minimum_speed = float(speed[after_clear].min())
        yaw_peak = float(np.max(abs(yaw[after_clear])))
        yaw_rate_p95 = float(np.percentile(abs(yaw_rate[settled_flat]),95)) if settled_flat.any() else None
        result['metrics'].update(flat_min_speed_m_s=minimum_speed, flat_reverse_distance_m=reverse_distance,
                                 flat_yaw_peak_deg=yaw_peak, flat_yaw_rate_p95_deg_s=yaw_rate_p95)
    else:
        minimum_speed = -float('inf')
        reverse_distance = yaw_peak = float('inf')
        yaw_rate_p95 = None
    criteria['forward_after_exit'] = minimum_speed >= -.02 and reverse_distance <= .01
    criteria['flat_heading_stable'] = yaw_peak <= 3. and yaw_rate_p95 is not None and yaw_rate_p95 <= 8.
    flat_states = [r['phase'] for r in diagnostics if r.get('event',{}).get('flat_exit_latched')]
    phase_order = {'RUNOUT': 0, 'STOPPING': 1, 'COMPLETE': 2}
    sequence = [phase_order.get(phase, -1) for phase in flat_states]
    criteria['flat_phase_monotonic'] = bool(sequence and sequence[0] == 0 and
                                           all(a <= b for a,b in zip(sequence,sequence[1:])))
    passed = all(criteria.values())
    result.update(status='SIMULATION_PASS' if passed else 'FAIL', simulation_pass=passed,
                  task_version=PRIORITY_TASK, assessment_revision='traction_with_flat_runout_v2',
                  scope='TRACTION_PRIORITY_PARAMETERIZED_SCREEN')
    return result
