"""I112 independent kinematic endpoint and baseline arithmetic; no dynamics."""
from __future__ import annotations
import numpy as np
import mujoco


def vector_statistics(values):
    x=np.asarray(values,float)
    scalar=x.ndim==1
    if scalar:x=x[:,None]
    if x.ndim!=2 or not len(x):raise ValueError('Nonempty row vectors required')
    valid=np.isfinite(x).all(axis=1)
    if not valid.all():return dict(count=len(x),rows=len(x),valid_rows=int(valid.sum()),finite=False,rms=None,maximum=None,component_mean=None)
    squared=np.einsum('ij,ij->i',x,x)
    mean=x.mean(axis=0)
    return dict(count=len(x),rows=len(x),valid_rows=len(x),finite=True,rms=float(np.sqrt(squared.mean())),maximum=float(np.sqrt(squared.max())),component_mean=float(mean[0]) if scalar else mean.tolist())


def angle_degrees(a,b):
    a,b=np.asarray(a,float),np.asarray(b,float)
    if a.shape!=b.shape or a.shape[-1]!=3:raise ValueError('Equal 3-vector shapes required')
    na,nb=np.linalg.norm(a,axis=-1),np.linalg.norm(b,axis=-1)
    good=np.isfinite(a).all(axis=-1)&np.isfinite(b).all(axis=-1)&(na>1e-15)&(nb>1e-15)
    a=np.divide(a,na[...,None],out=np.full_like(a,np.nan),where=good[...,None]);b=np.divide(b,nb[...,None],out=np.full_like(b,np.nan),where=good[...,None])
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.sum(a*b,axis=-1)))


def constant_rate_up(up,omega_world,horizon_s):
    up,w=np.asarray(up,float),np.asarray(omega_world,float);dt=float(horizon_s)
    if up.shape!=w.shape or up.shape[-1]!=3 or dt<=0:raise ValueError('Equal up/rate vectors and positive horizon required')
    size=np.linalg.norm(w,axis=-1);axis=np.divide(w,size[...,None],out=np.zeros_like(w),where=size[...,None]>0)
    angle=size*dt;c,s=np.cos(angle)[...,None],np.sin(angle)[...,None]
    return up*c+np.cross(axis,up)*s+axis*np.sum(axis*up,axis=-1)[...,None]*(1.-c)


class Kinematics:
    """Whole robot COM from MuJoCo subtree kinematics, not primary algebra."""
    def __init__(self,model):
        self.model=model;self.data=mujoco.MjData(model)
        self.fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork')
        if self.fork<0:raise ValueError('Named free fork required')
        descendants=[]
        for body in range(model.nbody):
            at=body
            while at and at!=self.fork:at=int(model.body_parentid[at])
            if at==self.fork:descendants.append(body)
        self.robot_mass=float(model.body_mass[descendants].sum())
        if not np.isclose(self.robot_mass,model.body_subtreemass[self.fork],atol=1e-12,rtol=0):raise ValueError('Robot subtree mass differs')
    def state(self,qpos,qvel):
        q,v=np.asarray(qpos,float),np.asarray(qvel,float)
        if q.shape!=(self.model.nq,) or v.shape!=(self.model.nv,) or not np.isfinite(q).all() or not np.isfinite(v).all():
            raise ValueError('Finite model-sized state required')
        if abs(np.linalg.norm(q[3:7])-1.)>1e-6:raise ValueError('Unit measured/predicted quaternion required')
        self.data.qpos[:]=q;self.data.qvel[:]=v
        mujoco.mj_kinematics(self.model,self.data);mujoco.mj_comPos(self.model,self.data)
        mujoco.mj_comVel(self.model,self.data);mujoco.mj_subtreeVel(self.model,self.data)
        spatial=np.empty(6);mujoco.mj_objectVelocity(self.model,self.data,mujoco.mjtObj.mjOBJ_BODY,self.fork,spatial,0)
        rotation=self.data.xmat[self.fork].reshape(3,3).copy()
        return dict(root_position=q[:3].copy(),root_velocity=v[:3].copy(),
            COM_position=self.data.subtree_com[self.fork].copy(),COM_velocity=self.data.subtree_linvel[self.fork].copy(),
            omega_world=spatial[:3].copy(),body_up=rotation[:,2].copy(),body_rotation=rotation,
            world_rate_transform_error=float(np.max(abs(spatial[:3]-rotation@v[3:6]))))
    def states(self,qpos,qvel):
        values=[self.state(q,v) for q,v in zip(qpos,qvel,strict=True)]
        return {name:np.asarray([row[name] for row in values]) for name in values[0]}


def vector_gate(actual_increment,predicted_increment,rules):
    actual=np.asarray(actual_increment,float);pred=np.asarray(predicted_increment,float)
    if actual.shape!=pred.shape or actual.ndim!=2 or actual.shape[1]!=3:raise ValueError('Equal N-by3 increments required')
    a=vector_statistics(actual);e=vector_statistics(pred-actual)
    if not(a['finite'] and e['finite']):
        return dict(actual_increment=a,error=e,constant_current_velocity_error=a,checks=dict(finite=False,rms=False,maximum=False,improvement=False),informative=False,accuracy_passed=False,status='FAIL')
    rms_limit=max(float(rules['rms_floor']),float(rules['relative_rms'])*a['rms'])
    max_limit=max(float(rules['max_floor']),float(rules['relative_max'])*a['maximum'])
    benefit_limit=(1.-float(rules['required_rms_reduction']))*a['rms']
    informative=bool(a['rms']>float(rules['rms_floor']))
    checks=dict(finite=True,rms=e['rms']<=rms_limit,maximum=e['maximum']<=max_limit,
        improvement=e['rms']<=benefit_limit if informative else None)
    passed=all(value for value in checks.values() if value is not None)
    return dict(actual_increment=a,error=e,constant_current_velocity_error=a,rms_limit=rms_limit,maximum_limit=max_limit,
        improvement_limit=benefit_limit,relative_rms_improvement=None if a['rms']==0 else 1.-e['rms']/a['rms'],
        checks=checks,informative=informative,accuracy_passed=passed,status='FAIL' if not passed else ('PASS' if informative else 'INCONCLUSIVE'))


def endpoint_metrics(start,predicted,actual,horizon_s,rules,integrity_passed=True):
    groups={}
    for metric in ('root_velocity','COM_velocity','omega_world'):
        kind='angular' if metric=='omega_world' else 'linear'
        name='world_angular_velocity' if metric=='omega_world' else metric
        groups[name]=vector_gate(actual[metric]-start[metric],predicted[metric]-start[metric],rules[kind])
    up=angle_degrees(predicted['body_up'],actual['body_up'])
    baseline_up=constant_rate_up(start['body_up'],start['omega_world'],horizon_s)
    up_stats=vector_statistics(up);baseline_up_stats=vector_statistics(angle_degrees(baseline_up,actual['body_up']))
    up_checks=dict(finite=up_stats['finite'],rms=up_stats['finite'] and up_stats['rms']<=rules['up_rms_deg'],maximum=up_stats['finite'] and up_stats['maximum']<=rules['up_max_deg'])
    positions={}
    signals={'up_error_deg':up,'constant_rate_up_error_deg':angle_degrees(baseline_up,actual['body_up'])}
    for name in ('root','COM'):
        error=predicted[name+'_position']-actual[name+'_position']
        baseline=start[name+'_position']+horizon_s*start[name+'_velocity']-actual[name+'_position']
        positions[name]=dict(endpoint_error=vector_statistics(error),constant_velocity_error=vector_statistics(baseline),crossY_error=vector_statistics(error[:,1]))
        signals[name+'_position_error']=error;signals[name+'_constant_velocity_position_error']=baseline
    for metric in ('root_velocity','COM_velocity','omega_world'):
        signals[metric+'_actual_increment']=actual[metric]-start[metric]
        signals[metric+'_predicted_increment']=predicted[metric]-start[metric]
        signals[metric+'_error']=predicted[metric]-actual[metric]
    accurate=bool(integrity_passed and all(g['accuracy_passed'] for g in groups.values()) and all(up_checks.values()))
    informative=all(g['informative'] for g in groups.values())
    status='FAIL' if not accurate else ('PASS' if informative else 'INCONCLUSIVE')
    return dict(dynamic_groups=groups,up_endpoint_error_deg=up_stats,constant_rate_up_baseline_error_deg=baseline_up_stats,
        up_checks=up_checks,position_descriptive=positions,integrity_passed=bool(integrity_passed),accuracy_passed=accurate,
        all_dynamic_groups_informative=informative,status=status,
        qualification='Fixed horizon endpoint screen, all supplied starts retained. Informative is strict actual vector RMS > prospective horizon-specific floor. FAIL takes precedence over low excitation; position diagnostics do not rescue dynamic gates.'),signals
