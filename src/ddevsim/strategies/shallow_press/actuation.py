"""SI execution layer: sampled wheel feedback plus continuous command slew.

Motor sampling and feedback delay are explicit research assumptions. Integration
refinement changes neither control sample period. No tire-force cancellation.
"""
import math
import numpy as np
from .fast_load import FastLoadFeedback
from . import short_exit
from .contact_kinematics import WheelMotion
from .traction import flat_road_torque, slip_limited_torque, transfer_contact_torque


CONTACT_TRUST = {'PREPARE': .8, 'ENTRY': .5, 'UNLOADED': 0.,
                 'RECONTACT': .35, 'CLIMB': .50}


def _clip(value,lower,upper):
    # Small fixed-size, finite-bound arrays dominate this sampled loop.
    # Ufuncs avoid the general np.clip dispatch path; order is unchanged.
    return np.minimum(np.maximum(value,lower),upper)


class CrawlActuation:
    def __init__(self,config):
        self.passive_reference = False
        self.edge_damping = False
        self.short_exit_scale = 0.
        self.config=config;self.command=np.zeros(9);self.motor_target=np.zeros(4)
        self.next_motor=0.;self.motor_ticks=0
        self.contact=np.zeros(4,bool);self.contact_since=np.full(4,np.nan)
        self.previous_slip=None;self.previous_slip_time=None;self.slip_acceleration=np.zeros(4)
        self.previous_body_speed=None
        self.body_acceleration=0.
        self.wheel_motion=WheelMotion() if config.event.exit_contact_transport_blend else None
        self.load_loop=FastLoadFeedback(config) if (config.fast_load_gain or config.event.edge_damper_compensation) else None
        self.load_correction=np.zeros(4)
        self.cap=np.array([config.torque_limit_nm]*4+[config.force_limit_n]*4+[math.radians(220)])
        self.rate=np.array([config.actuation_torque_rate_nm_s]*4+[config.force_rate_n_s]*4+[math.radians(400)])

    def step(self,t,stamp,feedback,target,origin,scene,dt,fault=False,event_context=None):
        c=self.config;target=np.array(target,float).copy()
        stale=fault or t-stamp>c.max_age_s
        if stale:
            target[:]=0
            self.previous_slip=None;self.previous_slip_time=None;self.slip_acceleration[:]=0
            self.previous_body_speed=None
            self.body_acceleration=0.
            self.load_correction[:]=0
            if self.wheel_motion is not None:
                self.wheel_motion.reset()
        if t+1e-8>=self.next_motor:
            self.next_motor+=c.motor_period_s*max(1,math.floor((t-self.next_motor+1e-8)/c.motor_period_s)+1)
            self.motor_ticks+=1;desired=target[:4].copy()
            if c.mode in ('full','traction') and not stale:
                w=('L1','R1','L2','R2')
                radii=np.array([feedback['RRE_'+n+'i'] for n in w])
                spin=np.array([feedback['AVy_'+n] for n in w])
                # Outer speed PI owns target-speed tracking. This loop uses
                # measured translation to suppress tire slip, avoiding a second
                # hard wheel-speed brake when gravity accelerates the body.
                # Measured rolling velocity; outer feedback owns yaw correction.
                local=feedback['Vx']-feedback['AVz']*np.array([feedback['Y_'+n]-feedback['Yo'] for n in w])
                if self.wheel_motion is not None:
                    rolling=self.wheel_motion.observe(stamp,feedback)
                    station=np.array([feedback['X_'+n] for n in w])
                    lateral=np.array([feedback['Y_'+n] for n in w])
                    covered=abs(lateral-scene['center_y_m'])<scene['width_m']/2-scene['edge_transition_m']
                    end=scene['start_station_m']+scene['length_m']
                    exit_window=_clip((.25-abs(station-end))/.14,0.,1.)
                    local+=c.event.exit_contact_transport_blend*covered*exit_window*_clip(rolling-local,-.25,.25)
                slip=spin*radii-local
                elapsed=0. if self.previous_slip_time is None else t-self.previous_slip_time
                if self.previous_slip is None or not 0<elapsed<=2*c.motor_period_s:
                    self.slip_acceleration[:]=0
                else:
                    derivative=_clip((slip-self.previous_slip)/elapsed,-50.,50.)
                    self.slip_acceleration+=(1-math.exp(-elapsed/.01))*(derivative-self.slip_acceleration)
                self.previous_slip=slip.copy();self.previous_slip_time=t
                load=np.array([feedback['Fz_'+n] for n in w])
                compression=np.array([feedback['CmpT_'+n+'i'] for n in w])
                was=self.contact.copy()
                self.contact=np.where((load<150)|(compression<=0),False,
                    np.where((load>300)&(compression>.0001),True,self.contact))
                self.slip_acceleration[was!=self.contact]=0.
                correction=-c.motor_slip_gain*slip-c.motor_slip_derivative*self.slip_acceleration
                self.contact_since=np.where(self.contact&~was,t,self.contact_since)
                self.contact_since=np.where(self.contact,self.contact_since,np.nan)
                restored=np.where(self.contact,_clip((t-self.contact_since-.02)/.10,0,1),0)
                limit=np.where(self.contact,np.minimum(c.torque_limit_nm,.85*scene.get('friction',.7)*load*radii),0)
                # Ramp nominal drive/brake demand after contact restoration.
                # Slip correction must remain available during that ramp: a
                # spinning wheel cannot wait120ms for braking to be restored.
                # Total corrective torque still obeys load, amplitude and slew.
                priority = c.traction_priority and event_context is not None
                phase = event_context.get('longitudinal_phase') if priority else None
                if priority:
                    capacity = limit * (.35+.65*restored)
                    if not event_context.get('settled') or phase in ('SETTLE','LEVELING'):
                        # Zero propulsion during settling still needs wheel
                        # damping to remove the tire model's angular motion.
                        desired = _clip(correction,-limit,limit)
                    elif (phase == 'COMPLETE' or event_context.get('brake_released')):
                        if c.flat_exit_brake:
                            desired = np.zeros(4)
                        else:
                            # Dissipate wheel motion at standstill. Positive
                            # torque is possible only on a reversing wheel.
                            desired = _clip(-c.motor_slip_gain*spin*radii, -capacity, capacity)
                    elif phase == 'RECOVERY':
                        desired = _clip(correction,-np.minimum(capacity,80.),np.minimum(capacity,80.))
                    elif event_context.get('flat_exit_latched'):
                        total = float(target[:4].sum())
                        if phase == 'STOPPING':
                            total = min(total,0.)
                        paired = flat_road_torque(total, capacity, slip, .25)
                        # Preserve wheel damping during braking and remove
                        # any yaw moment from the damping while driving.
                        if phase == 'RUNOUT':
                            correction = _clip(correction,-60.,60.)
                            side_delta = ((correction[0]+correction[2]) -
                                          (correction[1]+correction[3]))/4.
                            correction -= side_delta*np.array([1.,-1.,1.,-1.])
                        desired = _clip(paired+correction,-capacity,capacity)
                    else:
                        desired = slip_limited_torque(target[:4], capacity, slip, .25)
                        if self.edge_damping and scene['depth_m'] > .02:
                            # Lead the delayed wheel response around both edges.
                            station = np.array([feedback['X_'+n] for n in w])
                            distance = station - scene['start_station_m']
                            edge = np.minimum(abs(distance), abs(distance-scene['length_m']))
                            near = _clip((.34-edge)/.16, 0., 1.)
                            preview = slip + .018*self.slip_acceleration
                            trim = _clip(-80.*preview, -32., 32.) * near
                            if c.edge_speed_kph and phase == 'CROSSING':
                                held = event_context['body_speed_at_outer_tick_m_s']
                                fresh = _clip(385.*(held-feedback['Vx']), -85., 85.)
                                desired = slip_limited_torque(target[:4]+fresh, capacity, slip, .25)
                            if c.edge_speed_kph:
                                # Damp the tire transient even before the leading lip.
                                trim = _clip(-135.*(slip + .009*self.slip_acceleration), -40., 40.)
                            desired = _clip(desired+trim, -capacity, capacity)
                            if self.short_exit_scale and phase == 'CROSSING':
                                if .04 < scene['length_m']-distance[0] < .20:
                                    desired = short_exit.redistribute(desired,capacity,slip,
                                                                      scene['length_m']-distance,self.short_exit_scale)
                else:
                    if c.fixed_reference and event_context is not None:
                        held_speed = event_context.get('body_speed_at_outer_tick_m_s')
                        if held_speed is not None:
                            # Replace the held proportional error's delayed velocity
                            # with the fresh one. The outer loop still owns the target
                            # and integral, and contact/friction gates remain active.
                            desired += float(_clip(c.speed_kp * (held_speed - feedback['Vx']), -150., 150.))
                        if c.event.speed_accel_gain:
                            speed=float(feedback['Vx'])
                            if self.previous_body_speed is not None and 0.<elapsed<=2*c.motor_period_s:
                                rate=float(_clip((speed-self.previous_body_speed)/elapsed,-8.,8.))
                                self.body_acceleration += -math.expm1(-elapsed/.022)*(rate-self.body_acceleration)
                            else:
                                self.body_acceleration=0.
                            self.previous_body_speed=speed
                            reference_accel=event_context.get('reference_acceleration_m_s2',0.)
                            depth=float(_clip((scene['depth_m']-.02)/.04,0.,1.))
                            trim=float(_clip(c.event.speed_accel_gain*(reference_accel-self.body_acceleration),-180.,180.))
                            desired+=depth*trim
                    nominal=_clip(desired,-limit*restored,limit*restored)
                    if c.event.state_torque_transfer and event_context is not None and event_context.get('phases'):
                        phases=event_context['phases']
                        stage_trust=np.array([CONTACT_TRUST.get(phase,1.) for phase in phases])
                        gain=c.event.state_torque_transfer*float(_clip((scene['depth_m']-.015)/.025,0.,1.))
                        trust=np.where(self.contact,1.-gain*(1.-stage_trust),0.)
                        nominal=transfer_contact_torque(desired,limit*restored,trust)
                    desired=_clip(nominal+correction,-limit,limit)
                if c.policy=='event_crawl' and event_context is not None:
                    phases=event_context.get('phases',[])
                    if len(phases)!=4:raise ValueError('event motor context requires four phases')
                    air=np.array([p not in ('BYPASS','APPROACH','RECOVERED') for p in phases])&~self.contact
                    sync_limit=min(c.torque_limit_nm,c.event.airborne_sync_limit_nm,float(event_context.get('airborne_sync_limit_nm',0)))
                    sync=_clip(-float(event_context.get('airborne_sync_gain',0))*slip,-sync_limit,sync_limit)
                    desired=np.where(air,sync,desired)
            self.motor_target=desired
            flat_exit = (c.traction_priority and event_context is not None and
                         event_context.get('flat_exit_latched'))
            if flat_exit:
                self.load_correction[:] = 0.
            elif self.load_loop is not None and c.mode in ('full','suspension') and not stale:
                w=('L1','R1','L2','R2')
                get=lambda p:np.array([feedback[p+n] for n in w])
                damper_force = get('Fd_') if c.event.edge_damper_compensation else None
                self.load_correction=self.load_loop.step(t,get('Fz_'),get('Jnc_'),get('X_'),get('Y_'),scene,
                    c.motor_period_s,damper_force=damper_force)
        if stale:self.motor_target[:]=0
        if self.load_loop is not None and not stale:
            if self.edge_damping and scene['depth_m'] > .02 and not (event_context or {}).get('flat_exit_latched'):
                # Reduce the climb impact using measured hub station, not elapsed time.
                stations = np.array([feedback['X_'+n] for n in ('L1','R1','L2','R2')])
                track = np.array([feedback['Y_'+n] for n in ('L1','R1','L2','R2')])
                covered = abs(track-scene['center_y_m']) < scene['width_m']/2
                lead = max(0., feedback['Vx'])*.095
                remaining = scene['start_station_m']+scene['length_m']-stations
                pulse = _clip(1.-abs(remaining-.05-lead)/.13,0.,1.)
                target[4:8] -= min(2400., 50000.*(scene['depth_m']-.02))*pulse*covered
                if self.short_exit_scale and .035 < remaining[0] < .25:
                    front_load = np.array([feedback['Fz_L1'], feedback['Fz_R1']])
                    target[4:6] -= short_exit.relief(remaining,front_load,self.short_exit_scale)
            target[4:8]=_clip(target[4:8]+self.load_correction,-c.force_working_limit_n,c.force_working_limit_n)
        # Comparison only. Cut the four active requests downstream of every
        # outer and fast correction, before slew limits and E1 actuator dynamics.
        if self.passive_reference:
            target[4:8] = 0.
        desired=_clip(np.concatenate((self.motor_target,target[4:])), -self.cap,self.cap)
        self.command=_clip(self.command+_clip(desired-self.command,-self.rate*dt,self.rate*dt),-self.cap,self.cap)
        return self.command.copy()
