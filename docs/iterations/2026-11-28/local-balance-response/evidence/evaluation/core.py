"""Pure prospective I90 frame, timing and prediction-error arithmetic."""
import numpy as np


def rotation(q):
    q=np.asarray(q,float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>1e-6:
        raise ValueError('Finite unit quaternion required')
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
        [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
        [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def quat_product(a,b):
    aw,ax,ay,az=a;bw,bx,by,bz=b
    return np.array([aw*bw-ax*bx-ay*by-az*bz,aw*bx+ax*bw+ay*bz-az*by,
        aw*by-ax*bz+ay*bw+az*bx,aw*bz+ax*by-ay*bx+az*bw])


def constant_velocity_qpos(qpos,qvel,dt):
    q=np.asarray(qpos,float).copy();v=np.asarray(qvel,float)
    q[:3]+=dt*v[:3];q[7:10]+=dt*v[6:9]
    angle=float(np.linalg.norm(v[3:6])*dt)
    vector=.5*dt*v[3:6] if angle<1e-12 else np.sin(.5*angle)*v[3:6]/np.linalg.norm(v[3:6])
    q[3:7]=quat_product(q[3:7],np.r_[np.cos(.5*angle),vector])
    q[3:7]/=np.linalg.norm(q[3:7]);return q


def angular_world(qpos,qvel):
    return np.array([rotation(q[3:7])@v[3:6] for q,v in zip(qpos,qvel)])


def angle_degrees(a,b):
    a,b=np.asarray(a,float),np.asarray(b,float)
    a=a/np.linalg.norm(a,axis=-1,keepdims=True);b=b/np.linalg.norm(b,axis=-1,keepdims=True)
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.einsum('...i,...i->...',a,b)))


def vector_stats(value):
    a=np.asarray(value,float)
    norm=np.linalg.norm(a,axis=-1) if a.ndim>1 else abs(a)
    return dict(rows=len(a),rms=float(np.sqrt(np.mean(norm*norm))),maximum=float(norm.max()),
        component_mean=np.mean(a,axis=0).tolist())


def dynamic_summary(actual,predicted,rule):
    actual,predicted=np.asarray(actual,float),np.asarray(predicted,float)
    a,e=vector_stats(actual),vector_stats(predicted-actual)
    rms_limit=max(rule['rms_floor'],rule['relative_rms']*a['rms'])
    max_limit=max(rule['max_floor'],rule['relative_max']*a['maximum'])
    improvement_limit=(1-rule['required_rms_reduction_vs_nochange'])*a['rms']
    gates=dict(informative_actual_increment=a['rms']>rule['rms_floor'],
        increment_rms_error=e['rms']<=rms_limit,increment_max_error=e['maximum']<=max_limit,
        rms_better_than_nochange=e['rms']<=improvement_limit)
    return dict(actual_increment=a,predicted_increment=vector_stats(predicted),error=e,
        nochange_error=a,rms_error_limit=rms_limit,max_error_limit=max_limit,
        nochange_improvement_error_limit=improvement_limit,gates=gates)


def match_indices(times,wanted,tolerance=1e-8):
    t,wanted=np.asarray(times,float),np.asarray(wanted,float)
    ids=[]
    for value in wanted:
        hit=np.flatnonzero(abs(t-value)<=tolerance)
        if len(hit)!=1:raise ValueError('Each exact timestamp requires one state')
        ids.append(hit[0])
    return np.asarray(ids,int)


def derive(prediction,actual_qpos,actual_qvel,target_quat,dt):
    q0,v0=prediction['start_qpos'],prediction['start_qvel']
    qp,vp=prediction['predicted_qpos'],prediction['predicted_qvel']
    actual_qpos,actual_qvel=np.asarray(actual_qpos),np.asarray(actual_qvel)
    w0=angular_world(q0,v0);wa=angular_world(actual_qpos,actual_qvel);wp=angular_world(qp,vp)
    up0=np.array([rotation(q[3:7])[:,2] for q in q0])
    upa=np.array([rotation(q[3:7])[:,2] for q in actual_qpos]);upp=np.array([rotation(q[3:7])[:,2] for q in qp])
    qcv=np.array([constant_velocity_qpos(q,v,dt) for q,v in zip(q0,v0)])
    upcv=np.array([rotation(q[3:7])[:,2] for q in qcv]);desired_up=np.array([rotation(q)[:,2] for q in target_quat])
    return dict(time_s=prediction['time_s'],end_time_s=prediction['end_time_s'],
        actual_velocity_increment=actual_qvel[:,:3]-v0[:,:3],predicted_velocity_increment=vp[:,:3]-v0[:,:3],
        velocity_error=vp[:,:3]-actual_qvel[:,:3],
        actual_angular_world_increment=wa-w0,predicted_angular_world_increment=wp-w0,
        angular_world_error=wp-wa,actual_angular_world=wa,predicted_angular_world=wp,
        up_direction_error_deg=angle_degrees(upp,upa),nochange_up_direction_error_deg=angle_degrees(upcv,upa),
        actual_native_up_error_deg=angle_degrees(upa,desired_up),predicted_native_up_error_deg=angle_degrees(upp,desired_up),
        start_native_up_error_deg=angle_degrees(up0,desired_up),
        joint_rate_error=vp[:,6:9]-actual_qvel[:,6:9],position_error=qp[:,:3]-actual_qpos[:,:3])


def summarize(signals,definitions,mask=None):
    if mask is None:mask=np.ones(len(signals['time_s']),bool)
    s={k:np.asarray(v)[mask] for k,v in signals.items()}
    if not len(s['time_s']):raise ValueError('Nonempty scoring group required')
    v=dynamic_summary(s['actual_velocity_increment'],s['predicted_velocity_increment'],definitions['dynamic_increment_gate']['velocity'])
    w=dynamic_summary(s['actual_angular_world_increment'],s['predicted_angular_world_increment'],definitions['dynamic_increment_gate']['world_angular_velocity'])
    up=vector_stats(s['up_direction_error_deg']);rules=definitions['up_direction_error_deg']
    gates={**{'velocity_'+k:b for k,b in v['gates'].items()},**{'world_angular_'+k:b for k,b in w['gates'].items()},
        'up_direction_rms':up['rms']<=rules['rms_max'],'up_direction_max':up['maximum']<=rules['maximum_max']}
    return dict(rows=len(s['time_s']),velocity=v,world_angular_velocity=w,up_direction_error_deg=up,
        constant_velocity_up_error_deg=vector_stats(s['nochange_up_direction_error_deg']),
        joint_rate_error_rad_s=vector_stats(s['joint_rate_error']),position_error_m=vector_stats(s['position_error']),
        native_up_error_difference_deg=vector_stats(s['predicted_native_up_error_deg']-s['actual_native_up_error_deg']),
        gates=gates,adequacy_passed=all(gates.values()))
