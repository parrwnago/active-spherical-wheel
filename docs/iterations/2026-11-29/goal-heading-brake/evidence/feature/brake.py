"""Observed-stop latch and bounded native reaction-shell heading arithmetic."""
from copy import deepcopy
import numpy as np

def quintic(x):
    x=float(np.clip(x,0.,1.));return x*x*x*(10.+x*(-15.+6.*x))

def heading_torque(yaw,target,world_z_rate,vertical,loads,cfg):
    loads=np.asarray(loads,float);error=float((yaw-target+np.pi)%(2*np.pi)-np.pi)
    error_used=float(np.clip(error,-cfg['heading_error_limit_rad'],cfg['heading_error_limit_rad']))
    total=float(sum(loads));free=[j+1 for j in range(2) if loads[j]<=cfg['free_shell_load_fraction']*total] if total>0 else []
    eligible=bool(free and abs(vertical)>=cfg['minimum_vertical_lever']);wanted=-(cfg['heading_gain_Nm_rad']*error_used+cfg['heading_damping_Nm_s_rad']*world_z_rate)
    horizontal=float(np.sqrt(max(1.-vertical*vertical,0.)));limit=min(cfg['total_shell_torque_cap_Nm'],cfg['horizontal_reaction_budget_Nm']/max(horizontal,1e-6));torque=np.zeros(5)
    if eligible:torque[free]=float(np.clip(-wanted/vertical,-limit,limit))/len(free)
    return torque,dict(yaw_rad=float(yaw),target_heading_rad=float(target),error_rad=error,error_used_rad=error_used,world_z_rate_rad_s=float(world_z_rate),axis_vertical=float(vertical),horizontal_lever=horizontal,inferred_loads_N=loads.copy(),free_shell_indices=free,eligible=eligible,wanted_yaw_reaction_Nm=float(wanted),total_torque_limit_Nm=float(limit),unramped_torque=torque.copy())

class GoalHeadingBrake:
    def __init__(self,settings):self.settings=dict(settings);self.reset()
    def reset(self):
        self.index=None;self.stop_entry=None;self.latch_index=None;self.target=None;self.last=None
    def update(self,time_s,Hactive,planned_velocity,planned_acceleration,Gmode,yaw,world_z_rate,vertical,loads):
        cfg=self.settings;dt=cfg['control_dt_s'];now=float(time_s);index=int(round(now/dt))
        if not np.isfinite(now) or now<0 or abs(now-index*dt)>1e-7:raise ValueError('control-grid finite nonnegative time')
        if self.index is not None:
            if index<self.index:raise ValueError('backwards time')
            if index==self.index:return deepcopy(self.last)
            if index!=self.index+1:raise ValueError('missing control update')
        velocity=np.asarray(planned_velocity,float);acceleration=np.asarray(planned_acceleration,float);loads=np.asarray(loads,float)
        if velocity.shape!=(2,) or acceleration.shape!=(2,) or loads.shape!=(4,) or not np.isfinite(np.r_[velocity,acceleration,loads,yaw,world_z_rate,vertical]).all():raise ValueError('finite correctly shaped inputs')
        eligible=bool(Hactive and Gmode!='shift' and np.linalg.norm(velocity)<=cfg['stop_speed_m_s'] and np.linalg.norm(acceleration)<=cfg['stop_acceleration_m_s2'])
        if self.latch_index is None:
            self.stop_entry=(index if self.stop_entry is None else self.stop_entry) if eligible else None
            if self.stop_entry is not None and index-self.stop_entry>=round(cfg['stop_dwell_s']/dt):self.latch_index=index;self.target=float(yaw)
        ramp=0. if self.latch_index is None else quintic((index-self.latch_index)*dt/cfg['ramp_s'])
        torque,diag=heading_torque(yaw,float(yaw) if self.target is None else self.target,world_z_rate,vertical,loads,cfg)
        used=torque*ramp
        result=dict(diag,control_index=index,time_s=now,H_filter_active=bool(Hactive),Gmode=Gmode,planned_velocity=velocity.copy(),planned_acceleration=acceleration.copy(),eligible_stop_intent=eligible,stop_entry_control_index=self.stop_entry,latch_control_index=self.latch_index,latched_heading_rad=self.target,ramp=ramp,latched=self.latch_index is not None,goal_heading_command=used.copy(),mode='waiting' if self.latch_index is None else 'ramp' if ramp<1 else 'brake')
        self.index=index;self.last=deepcopy(result);return deepcopy(result)
