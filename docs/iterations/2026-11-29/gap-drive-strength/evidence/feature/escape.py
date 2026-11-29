"""Pure I97 bounded extra rate-tracking torque, using supplied observations.

Only the extra torque is slew limited. Native commands remain live, and their
headroom has priority. Slew/return memory can oppose the instantaneous tracking
error, so no passivity, stability or full-command slew guarantee is claimed.
"""
from copy import deepcopy
import numpy as np


def quintic(x):
    x=float(np.clip(x,0.,1.))
    return x*x*x*(10.+x*(-15.+6.*x))


def vector(value,size,name):
    result=np.asarray(value,float)
    if result.shape!=(size,) or not np.isfinite(result).all():raise ValueError(name)
    return result


def unit(value,name):
    result=vector(value,3,name);length=np.linalg.norm(result)
    if length<1e-12:raise ValueError(name)
    return result/length


class EscapeTorque:
    def __init__(self,settings,weight_N,radius_m,gap_half_m,gap_margin_m):
        self.settings=dict(settings)
        self.weight=float(weight_N);self.radius=float(radius_m)
        self.gap_half=float(gap_half_m);self.gap_margin=float(gap_margin_m)
        if not np.isfinite([self.weight,self.radius,self.gap_half,self.gap_margin]).all() or min(self.weight,self.radius,self.gap_half)<=0 or self.gap_margin<0:raise ValueError('geometry')
        self.reset()

    def reset(self):
        self.mode='idle';self.reason='idle';self.attempted=False
        self.index=None;self.entry_count=0;self.recovered_count=0
        self.start_index=None;self.return_index=None
        self.direction=np.zeros(2);self.extra=np.zeros(3)
        self.return_origin=np.zeros(3);self.last=None

    def update(self,time_s,desired_velocity,actual_velocity,loads_N,axis_world,
               normal_world,body_up_world,angular_speed,joint_reference,
               joint_velocity,native_command,bounds):
        cfg=self.settings;now=float(time_s);dt=cfg['control_dt_s']
        if not np.isfinite(now) or now<0:raise ValueError('time')
        index=int(round(now/dt))
        if abs(now-index*dt)>1e-7:raise ValueError('control-grid time')
        if self.index is not None:
            if index<self.index:raise ValueError('backwards time')
            if index==self.index:return deepcopy(self.last)
            if index!=self.index+1:raise ValueError('missing control update')
        first=self.index is None;self.index=index
        desired=vector(desired_velocity,2,'desired');actual=vector(actual_velocity,2,'actual')
        loads=vector(loads_N,4,'loads');raw=vector(joint_reference,3,'joint reference')
        measured=vector(joint_velocity,3,'joint velocity');native=vector(native_command,5,'native command')
        cap=vector(bounds,5,'bounds')
        if np.any(loads<0) or np.any(cap<=0):raise ValueError('nonnegative loads/positive bounds')
        axis=unit(axis_world,'axis');normal=unit(normal_world,'normal');up=unit(body_up_world,'up')
        omega=float(angular_speed)
        if not np.isfinite(omega) or omega<0:raise ValueError('angular speed')
        total=float(loads.sum());shares=loads/max(total,1e-30)
        demand=float(np.linalg.norm(desired));speed=float(np.linalg.norm(actual))
        horizontal=float(np.linalg.norm(axis[:2]));across_axis=axis[:2]/max(horizontal,1e-30)
        across=float(desired@across_axis)
        tilt=float(np.degrees(np.arctan2(np.linalg.norm(up[:2]),up[2])))
        native_at_limit=bool(np.any(abs(native)>=cap-cfg['native_limit_tolerance']))
        native_feasible=bool(np.all(abs(native)<=cap))
        unsafe=tilt>=cfg['abort_body_tilt_deg'] or omega>=cfg['abort_angular_speed_rad_s'] or native_at_limit
        supported=total>=cfg['minimum_load_fraction']*self.weight
        in_gap=self.radius*abs(float(axis@normal))<=self.gap_half+self.gap_margin
        both=min(shares[:2])>=cfg['entry_shell_share'] and shares[2:].sum()<=cfg['maximum_belt_share']
        eligible=(supported and in_gap and both and horizontal>cfg['minimum_horizontal_axis_norm'] and demand>cfg['requested_speed_m_s'] and speed<cfg['stopped_speed_m_s'] and abs(across)>=cfg['minimum_across_fraction']*demand and not unsafe)
        step_count=0 if first else 1
        if self.mode=='idle' and not self.attempted:
            self.entry_count=self.entry_count+step_count if eligible else 0
            if self.entry_count>=round(cfg['entry_dwell_s']/dt):
                self.mode='drive';self.reason='persistent_two_rim_travel_stall';self.attempted=True
                self.start_index=index;self.direction=(1. if across>=0 else -1.)*across_axis
        if self.mode=='drive':
            along=float(actual@self.direction)
            self.recovered_count=self.recovered_count+step_count if along>=cfg['recovered_speed_m_s'] else 0
            reason=None
            if unsafe:reason='native_limit_or_attitude_safety'
            elif demand<=cfg['stop_fraction']*cfg['requested_speed_m_s']:reason='stop_requested'
            elif float(desired@self.direction)<-cfg['reverse_fraction']*demand:reason='direction_reversed'
            elif not supported:reason='support_lost'
            elif min(shares[:2])<=cfg['release_shell_share'] or shares[2:].sum()>cfg['maximum_belt_share']:reason='rim_support_released'
            elif self.recovered_count>=round(cfg['recovered_dwell_s']/dt):reason='travel_recovered'
            elif index-self.start_index>=round((cfg['rise_s']+cfg['hold_s'])/dt):reason='bounded_pulse_timeout'
            if reason is not None:
                self.mode='return';self.reason=reason;self.return_index=index
                self.return_origin=self.extra.copy()
        budget=cfg['extra_cap_fraction']*cap[:3]
        max_slew=cfg['slew_quintic_factor']*budget/cfg['rise_s']
        error=raw-measured;pd=budget*np.tanh(error/cfg['tracking_error_scale_rad_s'])
        envelope=0.
        if self.mode=='drive':
            envelope=quintic((index-self.start_index)*dt/cfg['rise_s'])
            target=envelope*pd
        elif self.mode=='return':
            envelope=1.-quintic((index-self.return_index)*dt/cfg['return_s'])
            target=envelope*self.return_origin
        else:target=np.zeros(3)
        previous=self.extra.copy()
        # This limiter protects the new term even if native rate references jump.
        smooth=previous+np.clip(target-previous,-max_slew*dt,max_slew*dt)
        if native_feasible:
            lower=np.maximum(-budget,-cap[:3]-native[:3]);upper=np.minimum(budget,cap[:3]-native[:3])
            used=np.clip(smooth,lower,upper)
        else:
            lower=upper=np.zeros(3);used=np.zeros(3)
        headroom_changed=bool(not np.array_equal(used,smooth))
        if self.mode=='return' and index-self.return_index>=round(cfg['return_s']/dt):
            # Roundoff-only cleanup; an actual slew backlog remains a return.
            used[np.abs(used)<1e-14]=0.
            if not np.any(used):self.mode='done'
        self.extra=used.copy()
        extra5=np.r_[used,0.,0.]
        result=dict(time_s=now,control_index=index,mode=self.mode,reason=self.reason,
            attempted=self.attempted,eligible=bool(eligible),entry_dwell_s=self.entry_count*dt,
            pulse_start_control_index=self.start_index,return_start_control_index=self.return_index,
            return_origin_torque_Nm=self.return_origin.copy(),
            latched_direction_xy=self.direction.copy(),inferred_load_shares=shares.copy(),
            requested_speed_m_s=demand,actual_speed_m_s=speed,across_velocity_m_s=across,
            in_gap=bool(in_gap),supported=bool(supported),body_tilt_deg=tilt,
            native_at_physical_limit=native_at_limit,native_presync_feasible=native_feasible,
            joint_rate_error_rad_s=error.copy(),instantaneous_pd_torque_Nm=pd.copy(),
            envelope=envelope,ramped_target_torque_Nm=target.copy(),
            previous_extra_torque_Nm=previous,slew_limited_torque_Nm=smooth.copy(),
            used_extra_torque_Nm=used.copy(),extra_presync_command=extra5,
            extra_budget_Nm=budget.copy(),extra_slew_limit_Nm_s=max_slew.copy(),
            headroom_lower_Nm=lower.copy(),headroom_upper_Nm=upper.copy(),
            headroom_projection_changed=headroom_changed,
            actual_extra_slew_exceeded=bool(np.any(abs(used-previous)>max_slew*dt+1e-12)),
            tracking_error_product_Nm_rad_s=used*error,
            instantaneous_tracking_direction_opposed=bool(np.any(used*error< -1e-14)),
            native_presync_command=native.copy(),used_presync_command=native+extra5,
            explicit_native_infeasible_fallback=not native_feasible)
        self.last=deepcopy(result)
        return deepcopy(result)
