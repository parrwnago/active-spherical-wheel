"""Goal-aware release of the exact H control-normal filter, without re-tuning."""
from pathlib import Path
from copy import deepcopy
import importlib.util
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('i103_exact_H_filter',ROOT/'results/gap_coordinated_recovery_20261129/feature/normal_filter.py')
h=importlib.util.module_from_spec(spec);spec.loader.exec_module(h)


def quintic(x):
    x=float(np.clip(x,0.,1.));return x*x*x*(10.+x*(-15.+6.*x))


class GoalAwareControlNormal(h.ControlNormal):
    def __init__(self,settings):
        self.settings=dict(settings);self.nominal_tau=float(settings['moving_time_constant_s'])
        super().__init__(self.nominal_tau,float(settings['control_dt_s']))

    def reset(self):
        super().reset();self.tau=self.nominal_tau
        self.ever_activated=False;self.original_activation_index=None
        self.stop_entry_index=None;self.release_index=None;self.release_completed_index=None
        self.goal_mode='moving';self.internal_reset_count=0
        self.planned_velocity=None;self.planned_acceleration=None

    def set_plan(self,velocity,acceleration):
        values=[]
        for value in [velocity,acceleration]:
            a=np.asarray(value,float)
            if a.shape!=(2,) or not np.isfinite(a).all():raise ValueError('finite two-dimensional plan inputs')
            values.append(a.copy())
        self.planned_velocity,self.planned_acceleration=values

    def update(self,raw_normal,time_s,activate=False):
        cfg=self.settings;now=float(time_s)
        if not np.isfinite(now) or now<0:raise ValueError('finite nonnegative time')
        index=int(round(now/self.dt))
        if abs(now-index*self.dt)>1e-7:raise ValueError('control-grid time')
        if self.index is not None:
            if index<self.index:raise ValueError('backwards time')
            if index==self.index:return self.snapshot()
            if index!=self.index+1:raise ValueError('missing control update')
        raw=np.asarray(raw_normal,float)
        if raw.shape!=(3,) or not np.isfinite(raw).all() or abs(np.linalg.norm(raw)-1)>1e-10:raise ValueError('unit finite raw normal')
        if self.planned_velocity is None or self.planned_acceleration is None:raise RuntimeError('Current plan must be captured before filter update')
        speed=float(np.linalg.norm(self.planned_velocity));acceleration=float(np.linalg.norm(self.planned_acceleration))
        eligible=bool(self.ever_activated and not activate and speed<=cfg['stop_speed_m_s'] and acceleration<=cfg['stop_acceleration_m_s2'])
        if self.goal_mode=='moving':
            if eligible:
                if self.stop_entry_index is None:self.stop_entry_index=index
                if index-self.stop_entry_index>=round(cfg['stop_dwell_s']/self.dt):
                    self.goal_mode='release';self.release_index=index
            else:self.stop_entry_index=None
        reset_now=False;fraction=0.;pre_reset=None
        if self.goal_mode=='release':
            fraction=float(np.clip((index-self.release_index)*self.dt/cfg['release_duration_s'],0.,1.))
            if index-self.release_index>=round(cfg['release_duration_s']/self.dt):
                pre_reset=None if self.control is None else self.control.copy()
                # Clear only the inherited filter state. Goal/activation history
                # survives this internal reset; explicit reset clears both.
                super().reset();self.internal_reset_count+=1;reset_now=True
                self.goal_mode='native_goal';self.release_completed_index=index;self.tau=0.
            else:self.tau=self.nominal_tau*(1.-quintic(fraction))
        elif self.goal_mode=='moving':self.tau=self.nominal_tau
        else:self.tau=0.;fraction=1.
        result=super().update(raw,time_s,activate=False if self.goal_mode=='native_goal' else activate)
        if result['active'] and not self.ever_activated:
            self.ever_activated=True;self.original_activation_index=result['activation_control_index']
        goal=dict(mode=self.goal_mode,eligible_stop_intent=eligible,ever_activated=self.ever_activated,
            original_activation_control_index=self.original_activation_index,stop_entry_control_index=self.stop_entry_index,
            release_start_control_index=self.release_index,release_completed_control_index=self.release_completed_index,
            release_fraction=fraction,effective_time_constant_s=self.tau,nominal_time_constant_s=self.nominal_tau,
            planned_velocity=self.planned_velocity.copy(),planned_acceleration=self.planned_acceleration.copy(),
            planned_speed_m_s=speed,planned_acceleration_m_s2=acceleration,
            internal_reset_now=reset_now,internal_reset_count=self.internal_reset_count,
            control_normal_before_internal_reset=pre_reset,
            permanently_raw_until_reset=self.goal_mode=='native_goal')
        result['goal_release']=goal;self.last=deepcopy(result)
        return self.snapshot()
