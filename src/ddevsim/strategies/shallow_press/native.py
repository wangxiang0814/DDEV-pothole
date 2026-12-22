"""Causal native/SI bridge; the strategy never consumes native units."""
from collections import deque
import math
import re
from ddevsim.vehicle_profiles.mf52 import release_constant_brake
import numpy as np
from ddevsim.runtime.contracts import Observation
from ddevsim.units import si_factor
from .controller import REQUIRED
from .config import ShallowPressConfig
from .actuation import CrawlActuation
from .contact_kinematics import HUB_REQUIRED


def low_speed_comparison(text,speed_m_s):
    """Independent low-speed tyre variant; shared legacy recipe stays exact."""
    if not math.isfinite(speed_m_s) or not 0<speed_m_s<=2:
        raise ValueError('invalid low speed regularizer')
    for key in ('VLOW_KAPPA','VLOW_ALPHA'):
        text,count=re.subn(r'(?m)^'+key+r'[ \t]+0\.2[ \t]*$',
                           key+' '+format(speed_m_s*3.6,'.9g'),text)
        if count!=4:raise ValueError('expected legacy four-tire low speed values')
    return text


def contact_patch_comparison(text,length_m):
    """Optional independent plant, NOT a correction to the shared vehicle.

    VS Tire Models (2018), pp48-49: two longitudinal road samples supply
    averaged height and secant slope. Length is a research assumption.
    """
    if not math.isfinite(length_m) or not 0<=length_m<=.3:
        raise ValueError('invalid comparison contact length')
    if length_m==0:return text
    # The solver echo declares this configurable-function length in mm.
    result,count=re.subn(r'(?m)^L_CONTACT_X_CONSTANT[ \t]+0[ \t]*$',
                         'L_CONTACT_X_CONSTANT '+format(length_m*1000,'.9g'),text)
    if count!=4:raise ValueError('expected four point contact tires')
    return result


BRAKE_PRESSURE_IMPORTS = tuple("IMP_PBK_"+wheel for wheel in ("L1","R1","L2","R2"))


def install_flat_exit_brakes(model, import_names):
    """Append native wheel-cylinder pressures after the regular action ports."""
    par = model / "run_all.par"
    sim = model / "simfile.sim"
    text = par.read_text(encoding="utf-8")
    steer = "IMPORT IMP_STEER_SW Replace 0.0! 0"
    if text.count(steer) != 1 or any(name in import_names for name in BRAKE_PRESSURE_IMPORTS):
        raise ValueError("expected the unmodified nine-port action interface")
    imports = "".join(f"\nIMPORT {name} Replace 0.0! 1" for name in BRAKE_PRESSURE_IMPORTS)
    sim_text, count = re.subn(rf"(?m)^PORTS_IMP {len(import_names)}$",
                             f"PORTS_IMP {len(import_names)+len(BRAKE_PRESSURE_IMPORTS)}",
                             sim.read_text(encoding="utf-8"))
    if count != 1:
        raise ValueError("native import count does not match the original action interface")
    par.write_text(text.replace(steer, steer+imports), encoding="utf-8")
    sim.write_text(sim_text, encoding="utf-8")
    return [*import_names, *BRAKE_PRESSURE_IMPORTS]


class NativePreviewBridge:
    def __init__(self,strategy,exports,step_s=.0005,delay_s=0.,motor_delay_s=.002):
        if not 0<step_s<=.001 or not 0<=delay_s<=.08 or not 0<=motor_delay_s<=.08: raise ValueError('invalid time settings')
        self.strategy=strategy; self.names=tuple(exports); self.index={n:i for i,n in enumerate(exports)}
        self.config=getattr(strategy,'config',ShallowPressConfig())
        required=REQUIRED
        if self.config.event.edge_damper_compensation:
            required += tuple('Fd_'+wheel for wheel in ('L1', 'R1', 'L2', 'R2'))
        if self.config.event.exit_contact_transport_blend:
            required = tuple(dict.fromkeys(required+HUB_REQUIRED))
        self.factors={n:si_factor(n) for n in required}
        if any(n not in self.index for n in required): raise ValueError('missing native observation')
        self.step_s=step_s; self.delay=delay_s; self.history=deque(); self.last_tick=None
        self.motor_history=deque();self.motor_delay=motor_delay_s
        self.command=(0.,)*9; self.outer_command=(0.,)*9; self.rows=[]
        self.brake_pressure_mpa = 0.
        self.actuation=CrawlActuation(self.config);self.last_time=None
        self.centered_reference_synced = False

    def __call__(self,t,exports):
        observed=max(0,t-self.step_s)
        values={n:float(exports[self.index[n]])*f for n,f in self.factors.items()}
        self.history.append((observed,values))
        self.motor_history.append((observed,values))
        while len(self.history)>1 and self.history[1][0]<=observed-self.delay+1e-8:self.history.popleft()
        while len(self.motor_history)>1 and self.motor_history[1][0]<=observed-self.motor_delay+1e-8:self.motor_history.popleft()
        stamp,feedback=self.history[0]
        motor_stamp,motor_feedback=self.motor_history[0]
        outer=self.last_tick is None or observed-self.last_tick>=self.config.control_period_s-1e-8
        if outer:
            self.last_tick=observed
            c=self.strategy.step(Observation(observed,stamp,True,feedback))
            self.outer_command=tuple(c.wheel_torque_nm)+tuple(c.suspension_force_n)+(c.steering_wheel_angle_rad,)
            load_loop = self.actuation.load_loop
            if (load_loop is not None and not self.centered_reference_synced and
                    getattr(self.strategy, 'static_reference_ready', False)):
                load_loop.set_reference(self.strategy.fz0)
                self.centered_reference_synced = True
        dt=self.step_s if self.last_time is None else t-self.last_time
        if dt<=0:raise ValueError('monotonic native time required')
        self.last_time=t
        applied=self.actuation.step(observed,motor_stamp,motor_feedback,self.outer_command,
            getattr(self.strategy,'origin',None),
            getattr(self.strategy,'scene',{}),dt,getattr(self.strategy,'phase','')=='FEEDBACK_FAULT',
            event_context=getattr(self.strategy,'motor_context',None))
        self.command=tuple(applied[:8])+(math.degrees(applied[8]),)
        if self.config.flat_exit_brake:
            requested = self.strategy.brake_pressure_mpa
            self.brake_pressure_mpa += max(-10.*dt, min(10.*dt, requested-self.brake_pressure_mpa))
            self.command += (self.brake_pressure_mpa,)*4
        if outer:
            row=dict(observed_time_s=observed,command_start_s=observed,command_end_s=t,
                     feedback_time_s=stamp,motor_feedback_time_s=motor_stamp)
            row.update({'diag_fast_load_n_'+w:float(v) for w,v in zip(('L1','R1','L2','R2'),self.actuation.load_correction)})
            if self.config.event.edge_damper_compensation:
                row.update({'diag_damper_compensation_n_'+w:float(v) for w,v in zip(
                    ('L1','R1','L2','R2'),self.actuation.load_loop.damper_correction)})
            row.update({'exp_'+n:float(exports[i]) for i,n in enumerate(self.names)})
            names=tuple('IMP_MYUSM_'+w for w in ('L1','R1','L2','R2'))+tuple('IMP_FS_'+w for w in ('L1','R1','L2','R2'))+('IMP_STEER_SW',)
            if self.config.flat_exit_brake:
                names += BRAKE_PRESSURE_IMPORTS
            row.update({'imp_'+n:v for n,v in zip(names,self.command)})
            self.rows.append(row)
        return self.command
