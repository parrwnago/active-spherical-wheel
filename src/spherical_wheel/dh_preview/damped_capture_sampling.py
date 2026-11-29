"""Damped motion-reference allocation for vanishing contact authority.

Least-squares kinematics is a reference generator, not the physical contact
solver. A small singular value should reduce accepted task motion rather than
create a huge reference joint speed. This does not prove force feasibility.
"""
from types import FunctionType
import mujoco
import numpy as np

from .model_based_sampling import ComputedCaptureDH
from .phase_capture_sampling import release_fraction
from .velocity_capture_sampling import VelocityCaptureDH,VelocityCaptureSamplingDH
from .regulated_capture_sampling import ReferenceRateMixin,ReferenceLimits


def damped_allocation(rows,target,scales,damping=.02):
    matrix=np.asarray(rows)*np.asarray(scales)
    augmented=np.vstack([matrix,damping*np.eye(matrix.shape[1])])
    return np.asarray(scales)*np.linalg.lstsq(augmented,
        np.r_[target,np.zeros(matrix.shape[1])],rcond=None)[0]


def damped_reference(plant,velocity,normal,support,side,phase_priority=False):
    model,data=plant.model,plant.data
    radius=float(plant.config['geometry']['sphere_radius_m'])
    offset=support['offset']
    index=(0 if side>0 else 1) if side else (0 if offset>=0 else 1)
    belt=support['region']=='belt'
    name='carrier' if belt else ('shell_A','shell_B')[index]
    point=data.qpos[:3]-radius*np.asarray(normal)
    speed=np.asarray(velocity).copy()
    if support['region']=='rim':
        if not side:index=int(np.argmin(support['gaps']))
        name=('shell_A','shell_B')[index]
        point=data.qpos[:3]+support['points'][index]
        if phase_priority:speed*=release_fraction(support,side,.0005)
    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
    jac=np.zeros((3,model.nv));mujoco.mj_jac(model,data,jac,None,point,body)
    rows=np.zeros((3,6));rows[:,0]=jac[:,2];rows[:,1:4]=jac[:,6:9]
    if belt:
        geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,('belt_A','belt_B')[index])
        rows[:,4+index]=data.geom_xmat[geom].reshape(3,3)[:,1]
    result=damped_allocation(rows,-jac[:,:2]@speed,[.3,4.,4.,4.,.3,.3])
    return np.r_[speed,result[0],np.zeros(3),result[1:4]],np.r_[np.zeros(3),result[4:]]


class DampedVelocityDH(ReferenceRateMixin,VelocityCaptureDH):
    command=FunctionType(VelocityCaptureDH.command.__code__,dict(VelocityCaptureDH.command.__globals__,
        conditional_rim_reference=damped_reference),'command',VelocityCaptureDH.command.__defaults__,
        VelocityCaptureDH.command.__closure__)


def phase_damped_reference(*args):
    return damped_reference(*args,phase_priority=True)


class DampedPhaseDH(DampedVelocityDH):
    command=FunctionType(VelocityCaptureDH.command.__code__,dict(VelocityCaptureDH.command.__globals__,
        conditional_rim_reference=phase_damped_reference),'command',VelocityCaptureDH.command.__defaults__,
        VelocityCaptureDH.command.__closure__)

    def measure(self):
        state,phase,axis,match=super().measure()
        from .model_based_sampling import geometric_support
        support=geometric_support(self.plant,self.normal)
        state[:2]*=release_fraction(support,self.support_side,self.capture_model.release_gap_m)
        return state,phase,axis,match


class DampedCaptureSamplingDH(VelocityCaptureSamplingDH):
    def __init__(self,*args,phase_priority=False,**kwargs):
        super().__init__(*args,**kwargs)
        cls=DampedPhaseDH if phase_priority else DampedVelocityDH
        limits=ReferenceLimits(joint_speed_rad_s=4.,joint_slew_rad_s2=20.)
        self.base=cls(self.plant,self.base.design.base,model=self.model_options,limits=limits)
        self.roll=cls(self.prediction,self.roll.design.base,model=self.model_options,limits=limits)
        self.base.task_path=self.roll.task_path=self.path
