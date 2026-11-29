"""Pure lazy control-normal conditioner; raw estimator state is never modified."""
from copy import deepcopy
import numpy as np


class ControlNormal:
    def __init__(self,time_constant_s=.2,control_dt_s=.005):
        self.tau=float(time_constant_s);self.dt=float(control_dt_s)
        if not np.isfinite([self.tau,self.dt]).all() or min(self.tau,self.dt)<=0:raise ValueError('positive finite filter constants')
        self.reset()

    def reset(self):
        self.active=False;self.index=None;self.control=None
        self.activation_index=None;self.last=None

    def snapshot(self):return deepcopy(self.last)

    def update(self,raw_normal,time_s,activate=False):
        now=float(time_s)
        if not np.isfinite(now) or now<0:raise ValueError('finite nonnegative time')
        index=int(round(now/self.dt))
        if abs(now-index*self.dt)>1e-7:raise ValueError('control-grid time')
        if self.index is not None:
            if index<self.index:raise ValueError('backwards time')
            if index==self.index:return self.snapshot()
            if index!=self.index+1:raise ValueError('missing control update')
        raw=np.asarray(raw_normal,float)
        if raw.shape!=(3,) or not np.isfinite(raw).all() or abs(np.linalg.norm(raw)-1.)>1e-10:raise ValueError('unit finite raw normal')
        previous=raw.copy() if self.control is None else self.control.copy()
        initializing=bool(activate and not self.active)
        if initializing:
            self.active=True;self.activation_index=index
        blend=self.dt/(self.tau+self.dt) if self.active and not initializing else 0.
        if not self.active or initializing:control=raw.copy()
        else:
            mixed=previous+blend*(raw-previous);length=np.linalg.norm(mixed)
            if length<1e-12:raise ValueError('antipodal control-normal blend')
            control=mixed/length
        self.control=control.copy();self.index=index
        self.last=dict(time_s=now,control_index=index,active=self.active,initialized_now=initializing,
            activation_control_index=self.activation_index,blend=blend,
            raw_normal=raw.copy(),previous_control_normal=previous,control_normal=control.copy())
        return self.snapshot()
