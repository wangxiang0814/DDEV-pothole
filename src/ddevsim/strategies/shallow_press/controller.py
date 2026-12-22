"""Expert two: spatial preview, bounded feedforward and classical feedback."""
import math
import numpy as np
from ddevsim.runtime.contracts import ControlCommand,StrategyStatus
from ddevsim.vehicle_profiles.tuned_ii import CENTERED_PAYLOAD_PROFILE_ID
from .config import ShallowPressConfig
from .preview import wheel_support_height,exit_relief,grade_torque_feedforward,climb_resistance_envelope
from .traction import allocate_torque
from .body_control import modal_feedback

WHEELS=('L1','R1','L2','R2')
BODY_REFERENCE = ('Yo', 'Zo', 'Roll_E', 'Pitch', 'Yaw')
REQUIRED=('Xo','Yo','Zo','Vx','Roll_E','Pitch','Yaw','AVx','AVy','AVz','Az_SM','XCG_TM','YCG_TM')+tuple(
    p+w+s for p,s in (('X_',''),('Y_',''),('Jnc_',''),('JncR_',''),('Fz_',''),('Fx_',''),('CmpT_','i'),('AVy_',''),('RRE_','i')) for w in WHEELS)


class ShallowPressStrategy:
    implemented=True

    def __init__(self): self.context=None

    def reset(self,context):
        self.centered_payload = context.vehicle_id == CENTERED_PAYLOAD_PROFILE_ID
        if (context.strategy_id != 'shallow_press' or
                (context.vehicle_id != 'tuned_ii_20261005' and not self.centered_payload) or
                'scenario' not in context.config):
            raise ValueError('shallow_press requires same-vehicle scenario context')
        self.config=ShallowPressConfig(**dict(context.config.get('controller',{})))
        if self.config.policy!='legacy' and not getattr(self,'supports_event_policy',False):
            raise ValueError('event policy requires EventCrawlStrategy')
        self.preview_s=self.config.preview_s;self.reference_bandwidth=self.config.reference_bandwidth
        if self.config.preview_schedule:
            schedule=np.asarray(self.config.preview_schedule)
            self.preview_s=float(np.interp(self.config.crossing_kph,schedule[:,0],schedule[:,1]))
            self.reference_bandwidth=float(np.interp(self.config.crossing_kph,schedule[:,0],schedule[:,2]))
        if abs(context.control_period_s-self.config.control_period_s)>1e-10: raise ValueError('control periods differ')
        self.scene=dict(context.config['scenario'])
        wheel_support_height(np.zeros((4,2)),self.scene)
        self.context=context; self.command=np.zeros(9); self.last_t=None; self.origin=None
        self.phase='SETTLE'; self.completed=False; self.failures=set(); self.records=[]
        self.j0=np.zeros(4); self.fz0=np.zeros(4); self.r=np.zeros(4); self.rd=np.zeros(4)
        self.filtered_load=np.zeros(4); self.filtered_vz=0.; self.previous_z=None
        self.integral=0.; self.speed_reference=0.; self.stop_since=None
        self.entered=np.zeros(4,bool); self.crossed=np.zeros(4,bool); self.last_x=None
        self.static_reference_ready = False
        self._settled_samples = []

    def _project(self,desired,dt):
        c=self.config
        cap=np.array([c.torque_limit_nm]*4+[c.force_limit_n]*4+[math.radians(220)])
        rate=np.array([c.actuation_torque_rate_nm_s]*4+[c.force_rate_n_s]*4+[math.radians(400)])
        self.command=np.clip(self.command+np.clip(desired-self.command,-rate*dt,rate*dt),-cap,cap)
        return ControlCommand(tuple(self.command[:4]),tuple(self.command[4:8]),float(self.command[8]))

    def _target_speed(self,target,x,xs,t,dt,finished):return target

    def _advance_speed(self,target,dt):
        self.speed_reference+=float(np.clip(target-self.speed_reference,-self.config.acceleration_m_s2*dt,self.config.acceleration_m_s2*dt))

    def _rear_clear(self, stations, behind, end):
        return behind and bool(min(stations[2:])>end+.263+.7)

    def _speed_torque(self, speed, dt):
        c = self.config
        error=self.speed_reference-speed; proposed=self.integral+error*dt
        common=c.speed_kp*error+c.speed_ki*proposed
        if abs(common)<400 or common*error<0: self.integral=proposed
        return 4*float(np.clip(c.speed_kp*error+c.speed_ki*self.integral,-400,400))

    def _drive_request(self,total,grade_torque,x,dt):return total

    def _climb_assist_weight(self, speed):
        return float(np.clip((self.speed_reference-speed)/max(.2*self.speed_reference,.03),0,1))

    def _torque_priority(self, stations, lateral):
        return None

    def _on_allocated(self,total,torques,dt):pass

    def _steer(self, x, dt):
        return float(np.clip(-6.1*(x['Yo']-self.origin['Yo'])-12*(x['Yaw']-self.origin['Yaw'])-2*x['AVz'],
                             -math.radians(220),math.radians(220)))

    def _force_request(self,ff,feedback,x,j,load,dt):return ff+feedback

    def _suspension_points(self, positions, velocity):
        return positions + self.preview_s * velocity

    def step(self,observation):
        if self.context is None: raise RuntimeError('reset required')
        t=observation.time_s; c=self.config
        dt=c.control_period_s if self.last_t is None else t-self.last_t
        if dt<=0: raise ValueError('monotonic control time required')
        if dt>c.control_period_s*1.5: self.failures.add('CONTROL_GAP')
        self.last_t=t
        if not observation.valid or t-observation.observed_at_s>c.max_age_s:
            self.failures.add('STALE'); self.phase='FEEDBACK_FAULT'; self.integral=0
            self.previous_z=None
            return self._project(np.zeros(9),min(dt,c.control_period_s))
        observation.require(REQUIRED); x=observation.values_si
        get=lambda name:np.array([x[name+w] for w in WHEELS])
        xs=get('X_'); ys=get('Y_'); j=get('Jnc_'); jr=get('JncR_'); load=np.maximum(get('Fz_'),0)
        if self.origin is None:
            self.origin={n:x[n] for n in BODY_REFERENCE}
            self.last_x=xs.copy()
        if t<c.settle_s:
            self.j0=j.copy(); self.fz0=load.copy(); self.filtered_load=load.copy()
            self.origin={n:x[n] for n in self.origin}; self.previous_z=x['Zo']
            if self.centered_payload and t >= max(0., c.settle_s - 1.0):
                self._settled_samples.append(np.r_[j, load, [x[n] for n in BODY_REFERENCE]])
            return self._project(np.zeros(9),dt)
        if self.centered_payload and not self.static_reference_ready:
            anchor = np.median(self._settled_samples, axis=0) if self._settled_samples else None
            if anchor is None or not np.isfinite(anchor).all() or np.any(anchor[4:8] <= 300.):
                self.failures.add('STATIC_REFERENCE')
                self.phase = 'FEEDBACK_FAULT'
                return self._project(np.zeros(9), dt)
            self.j0, self.fz0 = anchor[:4], anchor[4:8]
            self.filtered_load = self.fz0.copy()
            self.origin = dict(zip(BODY_REFERENCE, anchor[8:]))
            self._settled_samples.clear()
            self.static_reference_ready = True
        self.filtered_load+=(1-math.exp(-dt/.06))*(load-self.filtered_load)
        vz=0. if self.previous_z is None else (x['Zo']-self.previous_z)/dt
        self.previous_z=x['Zo']; self.filtered_vz+=(1-math.exp(-dt/.08))*(vz-self.filtered_vz)
        start=self.scene['start_station_m']; end=start+self.scene['length_m']
        covered=(abs(ys-self.scene['center_y_m'])<self.scene['width_m']/2-.05)
        self.entered|=covered&(self.last_x<start)&(xs>=start)
        self.crossed|=self.entered&(self.last_x<end+.263)&(xs>=end+.263)
        self.last_x=xs.copy()
        expected = (np.array([False, True, False, True]) if self.context.scenario_id == 'right_track'
                    else np.array([True, False, True, False]) if self.context.scenario_id == 'left_track'
                    else np.ones(4, bool))
        behind=bool(np.all(self.crossed[expected]))
        rear_clear=self._rear_clear(xs,behind,end)
        if behind and rear_clear:
            self.phase='STOPPING'
            if abs(x['Vx'])<.025:
                if self.stop_since is None: self.stop_since=t
                if t-self.stop_since>1.5: self.completed=True; self.phase='COMPLETE'
            else: self.stop_since=None
        else: self.phase='CROSSING' if xs[:2].max()>start-.6 else 'APPROACH'
        target=c.cruise_kph/3.6
        if xs[:2].max()>start-1.0 and min(xs[2:])<end+.263+.3: target=min(target,c.crossing_kph/3.6)
        if behind and rear_clear: target=0.
        reference_roll=self.origin['Roll_E'];reference_pitch=self.origin['Pitch']
        reference_roll_rate=0.;reference_pitch_rate=0.
        if c.body_leveling_s:
            progress=float(np.clip((t-c.settle_s)/c.body_leveling_s,0,1))
            transition=progress*progress*(3-2*progress)
            reference_roll*=1-transition
            reference_roll_rate=-self.origin['Roll_E']*6*progress*(1-progress)/c.body_leveling_s
            if not self.centered_payload:
                reference_pitch*=1-transition
                reference_pitch_rate=-self.origin['Pitch']*6*progress*(1-progress)/c.body_leveling_s
            if t<c.settle_s+c.body_leveling_s:target=0.;self.phase='LEVELING'
        target=self._target_speed(target,x,xs,t,dt,behind and rear_clear)
        if max(abs(x['Roll_E']),abs(x['Pitch']))>math.radians(8):
            self.failures.add('ATTITUDE'); target=min(target,.15)
        self._advance_speed(target,dt)
        total=self._speed_torque(x['Vx'],dt)
        radii=np.clip(np.array([x['RRE_'+w+'i'] for w in WHEELS]),.18,.3)
        local_speed=x['Vx']-x['AVz']*(ys-x['Yo'])
        slip=get('AVy_')*radii-local_speed
        effective=np.where(np.array([x['CmpT_'+w+'i'] for w in WHEELS])>0,load,0)
        # Begin coasting before the short unloading/edge-contact transition;
        # finite torque slew cannot remove arbitrary torque instantaneously.
        edge_distance=abs(xs-start)
        coast=np.clip((edge_distance-.04)/.20,0,1)
        effective*=np.where(covered,coast,1.)
        velocity=max(x['Vx'],0)*np.array([math.cos(x['Yaw']),math.sin(x['Yaw'])])
        points=self._suspension_points(np.column_stack((xs,ys)),velocity)
        torque_preview=self.preview_s if c.torque_preview_s is None else c.torque_preview_s
        torque_points=np.column_stack((xs,ys))+torque_preview*velocity
        grade_torque=grade_torque_feedforward(torque_points,self.scene,self.filtered_load,radii,c.grade_torque_gain)
        # Preview climbing resistance only. The existing speed feedback owns
        # downhill braking; signed grade FF previously overbraked entry.
        assist_weight=self._climb_assist_weight(x['Vx'])
        resistance=climb_resistance_envelope(torque_points,self.scene,self.filtered_load,radii,c.grade_torque_gain,
            c.climb_geometry_lag_m,[math.cos(x['Yaw']),math.sin(x['Yaw'])])
        climb_torque=resistance*assist_weight
        if c.mode in ('full','traction'):total+=float(climb_torque.sum())
        total=self._drive_request(total,grade_torque,x,dt)
        if c.mode in ('full','traction'):
            torques=allocate_torque(total,effective,slip,x['Yaw']-self.origin['Yaw'],x['AVz'],
                                    self.scene['friction'],radii,c.slip_gain,priority=self._torque_priority(xs,ys))
        else: torques=np.full(4,total/4)
        self._on_allocated(total,torques,dt)
        geometric=wheel_support_height(points,self.scene)
        rdd=np.clip(self.reference_bandwidth**2*(geometric-self.r)-2*self.reference_bandwidth*self.rd,-1.5,1.5)
        self.rd=np.clip(self.rd+rdd*dt,-.25,.25); self.r+=self.rd*dt
        relative_x=xs-x['Xo']; relative_y=ys-x['Yo']
        corner_v=self.filtered_vz+x['AVx']*relative_y-x['AVy']*relative_x
        attitude=relative_y*(x['Roll_E']-reference_roll)-relative_x*(x['Pitch']-reference_pitch)
        ff=-c.spring_n_m*self.r-c.damper_n_s_m*self.rd-c.wheel_mass_kg*rdd
        ff+=exit_relief(points,self.scene,c.exit_relief_n)
        feedback=-c.height_gain*(x['Zo']-self.origin['Zo'])-c.attitude_gain*attitude-c.skyhook_gain*corner_v
        if c.body_modal_blend:
            cosine=math.cos(x['Yaw']);sine=math.sin(x['Yaw'])
            dx=xs-x['XCG_TM'];dy=ys-x['YCG_TM']
            cx=cosine*(x['XCG_TM']-x['Xo'])+sine*(x['YCG_TM']-x['Yo'])
            cy=-sine*(x['XCG_TM']-x['Xo'])+cosine*(x['YCG_TM']-x['Yo'])
            roll=x['Roll_E']-self.origin['Roll_E'];pitch=x['Pitch']-self.origin['Pitch']
            heave=x['Zo']-self.origin['Zo']+cy*roll-cx*pitch
            heave_rate=self.filtered_vz+cy*x['AVx']-cx*x['AVy']
            modal=modal_feedback(cosine*dx+sine*dy,-sine*dx+cosine*dy,
                heave,heave_rate,x['Roll_E']-reference_roll,x['Pitch']-reference_pitch,
                x['AVx']-reference_roll_rate,x['AVy']-reference_pitch_rate,
                c.height_gain,c.attitude_gain,c.skyhook_gain,c.attitude_damping_gain)
            feedback=(1-c.body_modal_blend)*feedback+c.body_modal_blend*modal
        feedback+=c.travel_gain*(j-self.j0-self.r)+c.load_gain*(self.fz0-self.filtered_load)
        feedback+=c.groundhook_gain*(corner_v+jr-self.rd)
        force=np.clip(self._force_request(ff,feedback,x,j,load,dt),-c.force_working_limit_n,c.force_working_limit_n)
        if c.mode in ('passive','traction'): force[:]=0
        steer=self._steer(x,dt)
        command=self._project(np.r_[torques,force,steer],dt)
        self.records.append(dict(time_s=t,phase=self.phase,speed_reference_m_s=self.speed_reference,
            body_reference_rad=[reference_roll,reference_pitch],
            geometric_road_m=geometric.tolist(),road_reference_m=self.r.tolist(),
            grade_torque_feedforward_nm=grade_torque.tolist(),
            climb_torque_feedforward_nm=climb_torque.tolist(),
            exit_assist_weight=assist_weight,
            climb_resistance_estimate_nm=resistance.tolist(),
            feedforward_n=ff.tolist(),feedback_n=feedback.tolist(),slip_m_s=slip.tolist(),target_force_n=force.tolist()))
        return command

    def status(self):
        return StrategyStatus(self.phase,self.completed,next(iter(sorted(self.failures)),None)) if self.context is not None else StrategyStatus('NOT_INITIALIZED')

    def summary(self):
        if self.context is None: return dict(task_status='NOT_INITIALIZED')
        result = dict(strategy_id='shallow_press',implemented=True,task_status='UNASSESSED',phase=self.phase,
            reference_settings=dict(preview_s=self.preview_s,reference_bandwidth=self.reference_bandwidth,
                torque_preview_s=self.preview_s if self.config.torque_preview_s is None else self.config.torque_preview_s),
            completed=self.completed,wheel_entered=self.entered.tolist(),wheel_crossed=self.crossed.tolist(),
            failure_reasons=sorted(self.failures),unassessed=['REAL_CHASSIS_GEOMETRY','REAL_ACTUATOR_POWER'])
        if self.centered_payload and self.static_reference_ready:
            result['centered_static_reference'] = dict(wheel_load_n=self.fz0.tolist(), jounce_m=self.j0.tolist(),
                                                       settled_attitude={k: float(v) for k, v in self.origin.items()})
        return result
