"""Isolated reference-rate ablation; frozen sampled controllers stay unchanged.

These are bounds on requested joint rates, NOT actual joint accelerations or
torque guarantees. The limiter runs in live feedback and every private rollout,
and its history is included in policy memory. No solved live contacts are read.
"""
from dataclasses import dataclass
import numpy as np

from .velocity_capture_sampling import VelocityCaptureDH, VelocityCaptureSamplingDH
from .phase_capture_sampling import PhaseCaptureDH


@dataclass(frozen=True)
class ReferenceLimits:
    joint_speed_rad_s: float = 20.
    joint_slew_rad_s2: float = 100.

    def __post_init__(self):
        if not np.isfinite([self.joint_speed_rad_s,self.joint_slew_rad_s2]).all() or min(
                self.joint_speed_rad_s,self.joint_slew_rad_s2) <= 0:
            raise ValueError('Reference limits must be finite and positive')


def bounded_rate_reference(request, previous, dt, limits):
    target = np.clip(np.asarray(request,float),-limits.joint_speed_rad_s,limits.joint_speed_rad_s)
    return np.clip(target,np.asarray(previous)-limits.joint_slew_rad_s2*dt,
                   np.asarray(previous)+limits.joint_slew_rad_s2*dt)


class ReferenceRateMixin:
    def __init__(self,*args,limits=None,**kwargs):
        super().__init__(*args,**kwargs)
        self.reference_limits = limits or ReferenceLimits()
        self.limited_joint_reference = np.zeros(3)
        self.limiter_time = None
        self.reference_history = []
        self._restoring_reference = False

    def set_reference(self,xy,qvel,belt,acceleration):
        if self._restoring_reference:
            return super().set_reference(xy,qvel,belt,acceleration)
        now = float(self.plant.data.time)
        dt = self.plant.dt if self.limiter_time is None else max(0.,now-self.limiter_time)
        rates = np.asarray(qvel,float).copy()
        raw = rates[6:9].copy()
        self.limited_joint_reference = bounded_rate_reference(raw,
            self.limited_joint_reference,dt,self.reference_limits)
        rates[6:9] = self.limited_joint_reference
        self.limiter_time = now
        self.reference_history.append(dict(time_s=now,raw_joint_rates=raw.tolist(),
            accepted_joint_rates=rates[6:9].tolist()))
        return super().set_reference(xy,rates,belt,acceleration)

    def memory(self):
        return dict(**super().memory(),limited_joint_reference=self.limited_joint_reference.copy(),
                    limiter_time=self.limiter_time)

    def restore_memory(self,state):
        self._restoring_reference = True
        try: super().restore_memory(state)
        finally: self._restoring_reference = False
        self.limited_joint_reference = state['limited_joint_reference'].copy()
        self.limiter_time = state['limiter_time']


class RegulatedVelocityCaptureDH(ReferenceRateMixin,VelocityCaptureDH):
    pass


class RegulatedPhaseCaptureDH(ReferenceRateMixin,PhaseCaptureDH):
    pass


class RegulatedCaptureSamplingDH(VelocityCaptureSamplingDH):
    def __init__(self,*args,phase_priority=False,limits=None,**kwargs):
        super().__init__(*args,**kwargs)
        cls = RegulatedPhaseCaptureDH if phase_priority else RegulatedVelocityCaptureDH
        self.base = cls(self.plant,self.base.design.base,model=self.model_options,limits=limits)
        self.roll = cls(self.prediction,self.roll.design.base,model=self.model_options,limits=limits)
        self.base.task_path = self.roll.task_path = self.path
