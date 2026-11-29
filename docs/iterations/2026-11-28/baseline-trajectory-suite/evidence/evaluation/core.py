"""Pure I91 fixed-baseline trajectory metrics and prospective acceptance rules."""
from pathlib import Path
import importlib.util
from types import SimpleNamespace
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
LEGACY_PATH=ROOT/'results/tangent_heading_routes_20261127/evaluation/metrics.py'
spec=importlib.util.spec_from_file_location('i91_frozen_i76_geometry',LEGACY_PATH)
legacy=importlib.util.module_from_spec(spec);spec.loader.exec_module(legacy)


def stats(values):return legacy.stats(np.asarray(values,float))


def clock(route,definitions):
    c=definitions['clock'];end=c['start_s']+c['moving_duration_s'][route]
    return dict(start=c['start_s'],moving_end=end,end=end+c['goal_hold_s'],final_start=end+c['goal_hold_s']-c['final_window_s'])


def mask(t,lo,hi,terminal=True,tolerance=1e-8):
    t=np.asarray(t,float);return (t>=lo-tolerance)&((t<=hi+tolerance) if terminal else (t<hi-tolerance))


def boolean_runs(t,good,wanted=True,dt=.005,tolerance=1e-8):
    t,good=np.asarray(t,float),np.asarray(good,bool);out=[];start=None
    for i in range(len(t)):
        if good[i]!=wanted:
            if start is not None:out.append((start,i-1));start=None
            continue
        if start is None:start=i
        elif abs(t[i]-t[i-1]-dt)>tolerance:out.append((start,i-1));start=i
    if start is not None:out.append((start,len(t)-1))
    return out


def first_dwell(t,good,lo,hi,dwell=2.,dt=.005,tolerance=1e-8):
    ids=np.flatnonzero(mask(t,lo,hi,True,tolerance))
    if not len(ids):return dict(entry_s=None,confirmation_s=None,complete=False,later_qualifying_exits=[],final_good_tail_start_s=None)
    local_good=np.asarray(good,bool)[ids];local_t=np.asarray(t,float)[ids]
    runs=boolean_runs(local_t,local_good,True,dt,tolerance);qualified=[(a,b) for a,b in runs if local_t[b]-local_t[a]>=dwell-tolerance]
    entry=confirmation=None
    if qualified:
        a,b=qualified[0];entry=float(local_t[a]);confirmation=float(local_t[a]+dwell)
    exits=[]
    if confirmation is not None:
        for a,b in boolean_runs(local_t,local_good,False,dt,tolerance):
            if local_t[a]>=confirmation-tolerance and local_t[b]-local_t[a]>=.1-tolerance:exits.append(dict(start_s=float(local_t[a]),end_s=float(local_t[b])))
    tail=None
    if runs and runs[-1][1]==len(ids)-1 and local_t[runs[-1][1]]-local_t[runs[-1][0]]>=dwell-tolerance:tail=float(local_t[runs[-1][0]])
    return dict(entry_s=entry,confirmation_s=confirmation,complete=bool(entry is not None),later_qualifying_exits=exits,final_good_tail_start_s=tail)


def command_metrics(raw):
    t=raw['time_s'];held=np.asarray(raw['command_held_after_row'],bool);d=np.r_[np.diff(t),0.]
    u,r,p,b=[np.asarray(raw[k]) for k in ['exact_applied','exact_requested','exact_previous_applied','exact_input_bounds']]
    finite=bool(np.isfinite(np.r_[u.ravel(),r.ravel(),p.ravel(),b.ravel()]).all())
    result=dict(final_unheld_excluded=True,held_seconds=float(d[held].sum()),
        applied_bounds_ok=bool(finite and (b>0).all() and np.all(abs(u[held])<=b[held]+1e-12)),
        clip_identity=bool(np.array_equal(u[held],np.clip(r[held],-b[held],b[held]))),
        previous_applied_identity=bool(np.array_equal(p[1:],u[:-1])),
        requested_peak_abs=np.max(abs(r[held]),axis=0).tolist() if held.any() else None,
        applied_peak_abs=np.max(abs(u[held]),axis=0).tolist() if held.any() else None,
        dimensional_applied_step_peak=np.max(abs(u[held]-p[held]),axis=0).tolist() if held.any() else None)
    for name,cap in [('own',b),('original_design',np.broadcast_to(np.array([1.5,.6,.6,.3,.3]),b.shape))]:
        clipped=abs(r)>cap+1e-12;exceed=abs(u)>cap+1e-12;step=np.linalg.norm((u-p)/cap,axis=1)
        result[name]=dict(clipped_any_seconds=float(d[held&clipped.any(axis=1)].sum()),
            clipped_each_seconds=np.sum(d[held,None]*clipped[held],axis=0).tolist(),
            applied_exceeded_any_seconds=float(d[held&exceed.any(axis=1)].sum()),
            normalized_step=stats(step[held]))
    return result


def signals(raw,route):
    q,v=raw['exact_qpos'],raw['exact_qvel'];R=legacy.rotation(q[:,3:7]);Rref=legacy.rotation(raw['exact_reference_quat'])
    up,ref=R[:,:,2],Rref[:,:,2];omega=np.einsum('nij,nj->ni',R,v[:,3:6]);xy=q[:,:2]
    path=legacy.geometric_polyline(route,4097)
    return dict(time_s=raw['time_s'],xy=xy,path_xy=path,
        timed_error_m=np.linalg.norm(xy-raw['exact_reference_xy'],axis=1),geometric_error_m=legacy.polyline_distance(xy,path),
        goal_distance_m=np.linalg.norm(xy-path[-1],axis=1),xy_speed_m_s=np.linalg.norm(v[:,:2],axis=1),
        timed_velocity_residual_m_s=np.linalg.norm(v[:,:2]-raw['exact_reference_velocity_m_s'],axis=1),
        native_up_error_deg=np.degrees(np.arctan2(np.linalg.norm(np.cross(up,ref),axis=1),np.sum(up*ref,axis=1))),
        absolute_tilt_deg=np.degrees(np.arctan2(np.linalg.norm(up[:,:2],axis=1),up[:,2])),
        total_angular_speed_rad_s=np.linalg.norm(v[:,3:6],axis=1),world_z_speed_abs_rad_s=abs(omega[:,2]),
        unwrapped_yaw_rad=np.unwrap(np.arctan2(R[:,1,0],R[:,0,0])))


def settling(t,s,c,definitions):
    cfg=definitions['settling'];dt=definitions['clock']['control_dt_s'];tol=definitions['clock']['grid_tolerance_s']
    position=(s['goal_distance_m']<=cfg['goal_distance_m']+1e-12)&(s['xy_speed_m_s']<=cfg['xy_speed_m_s']+1e-12)
    balance=(s['native_up_error_deg']<=cfg['native_up_error_deg']+1e-12)&(s['absolute_tilt_deg']<=cfg['absolute_tilt_deg']+1e-12)
    motion=position&balance;total=motion&(s['total_angular_speed_rad_s']<=cfg['total_angular_speed_rad_s']+1e-12)
    historic=position&(s['native_up_error_deg']<=cfg['native_up_error_deg']+1e-12)&(s['world_z_speed_abs_rad_s']<=cfg['historic_world_z_speed_rad_s']+1e-12)
    final=mask(t,c['final_start'],c['end']);complete=bool(final.sum()==int(round(cfg['required_final_span_s']/dt))+1 and abs(t[-1]-c['end'])<=tol and np.all(abs(np.diff(t[final])-dt)<=tol))
    maxima={k:stats(s[k][final]) for k in ['goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s']}
    row=dict(final_window_complete=complete,final_samples=int(final.sum()),final2s=maxima,
        position_speed_balance_passed=bool(complete and motion[final].all()),
        total_angular_rotation_passed=bool(complete and (s['total_angular_speed_rad_s'][final]<=cfg['total_angular_speed_rad_s']+1e-12).all()),
        required_settling_passed=bool(complete and total[final].all()),
        historical_world_z_four_condition_passed=bool(complete and historic[final].all()),
        goal_hold_total_angular=first_dwell(t,total,c['moving_end'],c['end'],cfg['hold_dwell_s'],dt,tol),
        goal_hold_position_speed_balance=first_dwell(t,motion,c['moving_end'],c['end'],cfg['hold_dwell_s'],dt,tol))
    return row


def summarize(raw,summary,route,definitions):
    c=clock(route,definitions);t=np.asarray(raw['time_s'],float);dt=definitions['clock']['control_dt_s'];tol=definitions['clock']['grid_tolerance_s'];n=len(t)
    if n<2:raise ValueError('At least two native precision rows required')
    s=signals(raw,route);full=mask(t,0,c['end']);moving=mask(t,c['start'],c['moving_end'],False)
    complete=bool(n==int(round(c['end']/dt))+1 and abs(t[0])<=tol and abs(t[-1]-c['end'])<=tol and np.all(abs(np.diff(t)-dt)<=tol))
    held=np.asarray(raw['command_held_after_row'],bool);cmd=command_metrics(raw)
    f=lambda key,m:stats(s[key][m])
    acceleration=np.linalg.norm((raw['exact_qvel'][10:,:3]-raw['exact_qvel'][:-10,:3])/.05,axis=1)
    accgood=full[10:]&full[:-10]&(abs(t[10:]-t[:-10]-.05)<=tol)
    tracking=dict(moving_geometric_rms_m=f('geometric_error_m',moving)['rms'],moving_geometric_peak_m=f('geometric_error_m',moving)['maximum'],
        moving_timed_rms_m=f('timed_error_m',moving)['rms'],full_timed_peak_m=f('timed_error_m',full)['maximum'],final_goal_error_m=float(s['goal_distance_m'][-1]))
    attitude=dict(native_up_peak_deg=f('native_up_error_deg',full)['maximum'],native_up_rms_deg=f('native_up_error_deg',full)['rms'],absolute_tilt_peak_deg=f('absolute_tilt_deg',full)['maximum'])
    motion=dict(planar_speed_peak_m_s=f('xy_speed_m_s',full)['maximum'],acceleration_50ms_3d_peak_m_s2=stats(acceleration[accgood])['maximum'],
        total_angular_speed_peak_rad_s=f('total_angular_speed_rad_s',full)['maximum'],world_z_speed_peak_rad_s=f('world_z_speed_abs_rad_s',full)['maximum'],
        accumulated_abs_world_z_rotation_rad=float(np.trapz(s['world_z_speed_abs_rad_s'][full],t[full])))
    settle=settling(t,s,c,definitions);checks=[]
    add=lambda name,actual,limit,ok:checks.append(dict(name=name,actual=actual,limit=limit,passed=bool(ok)))
    add('complete_no_physical_failure',bool(summary.get('completed') and summary.get('failure') is None and complete),True,bool(summary.get('completed') and summary.get('failure') is None and complete))
    for key,limit in definitions['practical_screen'].items():
        group=tracking if key in tracking else attitude if key in attitude else motion;value=group[key]
        add(key,value,limit,value is not None and np.isfinite(value) and value<=limit+1e-12)
    add('final2s_position_speed_balance',settle['position_speed_balance_passed'],True,settle['position_speed_balance_passed'])
    add('final2s_full_platform_rotation',settle['total_angular_rotation_passed'],True,settle['total_angular_rotation_passed'])
    trajectory=SimpleNamespace(route_id=route,start_s=c['start'],duration_s=c['moving_end']-c['start'])
    ref=legacy.planned_xy_reference(trajectory,t)
    finite=bool(np.isfinite(raw['exact_qpos']).all() and np.isfinite(raw['exact_qvel']).all() and np.isfinite(raw['exact_requested']).all() and np.isfinite(raw['exact_applied']).all())
    contiguous=bool(abs(t[0])<=tol and t[-1]<=c['end']+tol and np.all(abs(np.diff(t)-dt)<=tol))
    integrity=dict(finite_state_and_commands=finite,contiguous_native_grid=contiguous,held_mask=bool(np.array_equal(held,np.arange(n)<n-1)),
        applied_bounds=cmd['applied_bounds_ok'],clipping_identity=cmd['clip_identity'],previous_input_identity=cmd['previous_applied_identity'],
        operating_bounds=bool(np.array_equal(raw['exact_input_bounds'],np.broadcast_to(definitions['bounds']['operating'],raw['exact_input_bounds'].shape))),
        original_reference_xy=bool(np.allclose(raw['exact_reference_xy'],ref['reference_xy'],atol=1e-10,rtol=0)),
        original_reference_velocity=bool(np.allclose(raw['exact_reference_velocity_m_s'],ref['reference_velocity'],atol=1e-10,rtol=0)),
        original_reference_acceleration=bool(np.allclose(raw['exact_reference_acceleration_m_s2'],ref['reference_acceleration'],atol=1e-10,rtol=0)),
        no_live_truth_read=bool(raw['no_truth_or_terrain_read_during_command'].all()),native_feedback=bool(raw['native_feedback_boundary_verified'].all()),
        native_observer_single_update=bool((raw['native_observer_update_count']==1).all()),
        physical_previous_input_matches=bool(raw['mirror_previous_applied_matches_physical'].all()),
        free_heading=bool(not np.any(raw['exact_heading_command'])))
    cfg=definitions['recovery_band'];band=(s['geometric_error_m']<=cfg['geometric_distance_m'])&(s['timed_velocity_residual_m_s']<=cfg['timed_velocity_residual_m_s'])&(s['native_up_error_deg']<=cfg['native_up_error_deg'])&(s['absolute_tilt_deg']<=cfg['absolute_tilt_deg'])
    departures=[]
    for a,b in boolean_runs(t,band,False,dt,tol):
        if t[b]-t[a]>=cfg['qualifying_exit_s']-tol and t[b]>=c['start']-tol:
            return_info=first_dwell(t,band,max(c['start'],float(t[b])+dt),c['end'],cfg['dwell_s'],dt,tol)
            departures.append(dict(start_s=float(t[a]),end_s=float(t[b]),duration_s=float(t[b]-t[a]),peak_geometric_distance_m=float(s['geometric_error_m'][a:b+1].max()),
                subsequent_2s_entry_s=return_info['entry_s'],right_censored=return_info['entry_s'] is None))
    row=dict(route_id=route,clock=c,rows=n,completed=bool(summary.get('completed')),failure=summary.get('failure'),integrity=integrity,tracking=tracking,attitude=attitude,motion=motion,commands=cmd,settling=settle,
        recovery=dict(scope=definitions['recovery_interpretation'],good_fraction_moving=float(np.mean(band[moving])) if moving.any() else None,qualifying_departures=departures),
        performance_checks=checks,performance_passed=all(x['passed'] for x in checks),evidence_valid=all(integrity.values()))
    row['decision']='INVALID_EVIDENCE' if not row['evidence_valid'] else 'PASS_FIXED_BASELINE_CASE' if row['performance_passed'] else 'LIMITATIONS_REMAIN'
    return row,s
