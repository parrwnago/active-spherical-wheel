"""Pure frame/filter/ledger arithmetic for I110; no simulator dependencies."""
import numpy as np


def unit(v):
    v=np.asarray(v,float);length=float(np.linalg.norm(v))
    return v/length if length>1e-15 else np.full(v.shape,np.nan)


def rotation(q):
    w,x,y,z=unit(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def qmul(a,b):
    w,x,y,z=np.asarray(a);v,i,j,k=np.asarray(b)
    return np.array([w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v])


def qconj(q):
    q=np.asarray(q,float);return q*np.array([1.,-1.,-1.,-1.])


def rotvec_quat(v):
    v=np.asarray(v,float);angle=float(np.linalg.norm(v))
    return np.array([1.,0.,0.,0.]) if angle<1e-12 else np.r_[np.cos(angle/2),np.sin(angle/2)*v/angle]


def intrinsic(force,moment,radius):
    force,moment=np.asarray(force,float),np.asarray(moment,float);squared=float(force@force)
    if squared<1e-12:return np.full(3,np.nan)
    lateral=-np.cross(force,moment)/(radius*squared);excess=float(lateral@lateral)
    return unit(lateral) if excess>=1 else unit(np.sqrt(1.-excess)*force/np.sqrt(squared)+lateral)


def angle_deg(a,b):
    a,b=np.asarray(a,float),np.asarray(b,float)
    dot=np.sum(a*b,axis=-1)/(np.linalg.norm(a,axis=-1)*np.linalg.norm(b,axis=-1))
    return np.degrees(np.arccos(np.clip(dot,-1.,1.)))


def normal_step(previous,raw,axis,is_rim,hold,loaded,dt=.005,normal_tau=.02,rim_tau=.2):
    previous=np.asarray(previous,float)
    if not loaded or not np.all(np.isfinite(raw)):
        return previous.copy(),previous.copy()
    innovation=np.asarray(raw,float)-previous
    if is_rim:
        along=(innovation@axis)*np.asarray(axis)
        mixed=previous+dt/(rim_tau+dt)*(innovation-along)+(0. if hold else dt/(rim_tau+dt))*along
    else:mixed=previous+dt/(normal_tau+dt)*innovation
    return unit(mixed),mixed


def tilt_quat(normal,acceleration,lean_factor,gravity=9.81,max_deg=28.):
    lean=np.asarray(acceleration,float)/gravity-lean_factor*np.asarray(normal,float)[:2]
    size=float(np.linalg.norm(lean));limit=np.sin(np.radians(max_deg))
    if size>limit:lean=lean*limit/size;size=limit
    vector=np.zeros(3) if size<1e-12 else np.arcsin(size)*np.array([-lean[1],lean[0],0.])/size
    return rotvec_quat(vector)


def support_command(normal,loads,shaft_axis,shell_axis,weight,radius):
    loads=np.asarray(loads,float);total=float(np.sum(loads));out=np.zeros(5)
    out[0]=weight*radius*np.cross(shaft_axis,normal)[2]
    if total>1e-6:
        shell=weight*radius*np.cross(shell_axis,normal)[2]
        out[1:3]=shell*loads[:2]/total
    return out


def lqr_blocks(gain,error):
    slices=dict(position=slice(0,3),attitude=slice(3,6),joint_position=slice(6,9),
        linear_velocity=slice(9,12),angular_velocity=slice(12,15),joint_velocity=slice(15,18))
    return {name:-gain[:,part]@error[part] for name,part in slices.items()}


def preview_targets(pre,delta,weights):
    result=np.full(5,np.nan);active=np.asarray(weights)>1e-12
    result[active]=np.asarray(pre)[active]+np.asarray(delta)[active]/np.asarray(weights)[active]
    return result


def first_dwell(time,signal,threshold,after=5.,until=13.,dwell=.05):
    time,signal=np.asarray(time),np.asarray(signal);window=(time>=after-1e-8)&(time<=until+1e-8)
    indices=np.flatnonzero(window);run=None
    for index in indices:
        good=bool(np.isfinite(signal[index]) and abs(signal[index])>=threshold)
        if good and run is None:run=index
        if not good:run=None
        if run is not None and time[index]-time[run]>=dwell-1e-8:
            return dict(observed=True,entry_s=float(time[run]),confirmation_s=float(time[index]),
                left_censored_at_focus_start=bool(run==indices[0]))
    return dict(observed=False,entry_s=None,confirmation_s=None,left_censored_at_focus_start=False)


def stat(values):
    a=np.asarray(values,float);finite=np.isfinite(a);v=a[finite]
    return dict(count=int(a.size),finite_count=int(np.sum(finite)),
        minimum=None if not len(v) else float(v.min()),maximum=None if not len(v) else float(v.max()),
        rms=None if not len(v) else float(np.sqrt(np.mean(v*v))))
