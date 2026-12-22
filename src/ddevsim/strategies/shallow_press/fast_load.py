"""Opt-in sampled, bounded load feedback; uses the explicit fast sensor delay.

The flat static load is a research reference, not a guarantee of feasible contact.
The existing body loop remains responsible for posture; no measured-force inversion.
"""
import math
import numpy as np
from .suspension_geometry import seat_kinematics


class FastLoadFeedback:
    def __init__(self,config):
        self.config=config;self.anchor=None;self.filtered=None
        self.filtered_damper = np.zeros(4)
        self.damper_correction = np.zeros(4)

    def set_reference(self, load):
        self.anchor = np.asarray(load, dtype=float).copy()
        self.filtered = self.anchor.copy()

    def step(self,t,load,jounce,x,y,scene,dt,*,damper_force=None):
        c=self.config;load=np.maximum(np.asarray(load,float),0)
        if load.shape!=(4,) or not np.isfinite(load).all() or dt<=0:raise ValueError('invalid load feedback')
        if t<c.settle_s:
            self.set_reference(load)
            return np.zeros(4)
        if self.anchor is None:raise ValueError('fast load feedback requires static initialization')
        self.filtered+=(1-math.exp(-dt/c.fast_load_filter_s))*(load-self.filtered)
        _,mu=seat_kinematics(jounce)
        start=scene['start_station_m'];end=start+scene['length_m']
        reference=self.anchor
        if c.event.exit_load_reduction:
            to_exit=end-np.asarray(x)
            climb=np.clip((.44-to_exit)/.25,0.,1.)*np.clip((to_exit+.12)/.20,0.,1.)
            depth=np.clip((scene['depth_m']-.02)/.04,0.,1.)
            reference=self.anchor*(1.-c.event.exit_load_reduction*climb*depth)
        raw=c.fast_load_gain*(reference-self.filtered)/mu
        window=np.clip((np.asarray(x)-(start-.35))/.20,0,1)*np.clip((end+.55-np.asarray(x))/.20,0,1)
        window*=abs(np.asarray(y)-scene['center_y_m'])<scene['width_m']/2-scene['edge_transition_m']
        correction = window*np.clip(raw,-c.fast_load_limit_n,c.fast_load_limit_n)
        if c.event.edge_damper_compensation:
            # Cancel a fraction of the measured passive damper force, in
            # native spring-seat force units. Preserve damping and prevent
            # the counterforce from pulling up a lightly loaded wheel.
            self.filtered_damper += -math.expm1(-dt/.006)*(damper_force-self.filtered_damper)
            edge_distance = np.minimum(abs(x-start), abs(x-end))
            edge_window = np.clip((.45-edge_distance)/.25, 0., 1.)
            counterforce = np.clip(-c.event.edge_damper_compensation*self.filtered_damper, -1500., 1500.)
            retention = np.clip((load/np.maximum(self.anchor, 300.)-.25)/.35, 0., 1.)
            counterforce = np.where(counterforce < 0., counterforce*retention, counterforce)
            self.damper_correction = edge_window*window*counterforce
            correction += self.damper_correction
        return correction
