"""Mode-separated DH feedback and finite-candidate predictive gap control.

Original v4 code stays frozen. New feedback uses encoder/pose geometry, not
instantaneous solver contact labels. Predictions use a separate MuJoCo model;
actual rim, multiple-contact and airborne transitions remain physics outcomes.
"""
from dataclasses import dataclass
import copy
import time

import mujoco
import numpy as np

from .fire_test_controller import DHReferenceV4


def rim_support_offsets(axis, normal, radius, half_gap):
    """Lowest points of the two ideal circular equatorial rims, relative to O.

    Analytic geometry guide only: actual collision uses the unchanged faceted
    meshes. R and half_gap are independent. A/B have axial offsets +/-gap.
    """
    axis, normal = np.asarray(axis, float), np.asarray(normal, float)
    if axis.shape!=(3,) or normal.shape!=(3,) or not np.isclose(axis@axis,1.) or not np.isclose(normal@normal,1.):
        raise ValueError('Require unit rim axis and ground normal in one frame')
    if not 0 <= half_gap < radius:
        raise ValueError('Require 0 <= half_gap < radius')
    tangent = normal - axis*(axis@normal)
    size = np.linalg.norm(tangent)
    if size < 1e-10:
        raise ValueError('Rim support is not unique with its axis normal to the plane')
    radial = -np.sqrt(radius**2-half_gap**2)*tangent/size
    return np.array([radial+half_gap*axis, radial-half_gap*axis])


def geometry_rolling_reference(plant,velocity):
    """Encoder/known-flat-geometry allocation; no contact labels or forces."""
    velocity=np.asarray(velocity,float)
    model,data=plant.model,plant.data
    axis_joint=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'shell_A_joint')
    axis=data.xaxis[axis_joint].copy()
    radius=float(plant.config['geometry']['sphere_radius_m'])
    gap=float(plant.config['geometry']['equatorial_gap_half_m'])
    offset=-radius*axis[2]
    cap=np.cos(np.radians(plant.config['geometry']['polar_cap_angle_deg']))
    belt=abs(axis[2])>=cap
    side=0 if offset>=0 else 1
    body_name='carrier' if belt else 'shell_'+('A' if side==0 else 'B')
    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,body_name)
    point=data.qpos[:3]-np.array([0.,0.,radius])
    if not belt and abs(offset)<gap:
        point=data.qpos[:3]+rim_support_offsets(axis,[0.,0.,1.],radius,gap)[side]
    jac=np.zeros((3,model.nv));mujoco.mj_jac(model,data,jac,None,point,body)
    rows=np.zeros((2,5));rows[:,:3]=jac[:2,6:9]
    if belt:
        geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'belt_'+('A' if side==0 else 'B'))
        rows[:,3+side]=data.geom_xmat[geom].reshape(3,3)[:2,1]
    scales=np.array([5.,5.,5.,.3,.3])
    allocated=scales*np.linalg.lstsq(rows*scales,-velocity,rcond=1e-7)[0]
    return np.r_[velocity,0.,0.,0.,0.,allocated[:3]],np.r_[np.zeros(3),allocated[3:]]


class GroupedShellGains:
    """Keep interpolation inside one shell-contact design group and cap band."""
    def __init__(self, base):
        self.base=base
        self.weight_A=1.
        self.belt_gains=base.belt_gains
        self.geo=base.geo

    def belt_weight(self,*args,**kwargs):
        return self.base.belt_weight(*args,**kwargs)

    def for_side(self,phase,side):
        q=float(np.mod(phase,2*np.pi))
        phases=self.base.shell_phases
        band=(phases<np.pi) if q<np.pi else (phases>=np.pi)
        mask=band & ((np.cos(phases)<0) if side==0 else (np.cos(phases)>=0))
        p,g=phases[mask],self.base.shell_gains[mask]
        if not len(p):raise RuntimeError('Empty shell gain group')
        x=np.clip(q,p[0],p[-1])
        if len(p)==1:return g[0].copy()
        j=int(np.clip(np.searchsorted(p,x),1,len(p)-1))
        f=(x-p[j-1])/(p[j]-p[j-1])
        return (1-f)*g[j-1]+f*g[j]

    def shell_gain(self,phase):
        weight=float(np.clip(self.weight_A,0.,1.))
        if weight==1:return self.for_side(phase,0)
        if weight==0:return self.for_side(phase,1)
        return weight*self.for_side(phase,0)+(1-weight)*self.for_side(phase,1)


@dataclass(frozen=True)
class GapPolicy:
    shift_m: float=0.
    blend_m: float=0.
    preparation: float=0.
    shaft_bias_Nm: float=0.
    lean_pitch_rad: float=0.


class GeometryGapDH(DHReferenceV4):
    """v5: grouped gains, optional encoder-based anticipation/preparation."""
    def __init__(self,plant,design,belt_enabled=True,policy=None):
        terrain=getattr(plant,'terrain',None)
        if terrain is not None and not terrain.is_flat:
            raise ValueError('This gap controller currently supports flat terrain only')
        super().__init__(plant,GroupedShellGains(design),belt_enabled)
        self.policy=policy or GapPolicy()
        self.reference_path=None
        self.normal=np.array([0.,0.,1.])
        self.half_gap=float(plant.config['geometry']['equatorial_gap_half_m'])
        self.shell_bodies=[mujoco.mj_name2id(plant.model,mujoco.mjtObj.mjOBJ_BODY,'shell_'+s) for s in ('A','B')]

    def axial_offset(self):
        axis=self.plant.data.xaxis[self.jA]
        return -self.R*float(axis@self.normal)

    def measure(self):
        state,phase,axis,match=super().measure()
        state[3]-=getattr(self,'lean_scale',1.)*self.policy.lean_pitch_rad
        return state,phase,axis,match

    def command(self):
        if self.reference_path is not None:
            xy,velocity,acceleration=self.reference_path(float(self.plant.data.time))
            qvel,rolling=geometry_rolling_reference(self.plant,velocity)
            self.set_reference(xy,qvel,rolling[3:],acceleration)
        offset=self.axial_offset()-self.policy.shift_m
        if self.policy.blend_m>0:
            a=float(np.clip(.5+.5*offset/self.policy.blend_m,0.,1.))
            weight=a*a*(3-2*a)
        else:weight=float(offset>=0.)
        self.design.weight_A=weight
        u=super().command()
        if abs(self.axial_offset())<self.half_gap+.012:
            u[0]+=getattr(self,'bias_scale',1.)*self.policy.shaft_bias_Nm
        if self.policy.preparation>0 and abs(self.axial_offset())<self.half_gap+.012:
            axis=self.plant.data.xaxis[self.jA].copy()
            points=rim_support_offsets(axis,self.normal,self.R,self.half_gap)
            projection=np.eye(3)-np.outer(self.normal,self.normal)
            for side,probability in enumerate((weight,1-weight)):
                jac=np.zeros((3,self.plant.model.nv))
                point=self.plant.data.qpos[:3]+points[side]
                mujoco.mj_jac(self.plant.model,self.plant.data,jac,None,point,self.shell_bodies[side])
                lever=projection@jac[:,7+side]
                other=projection@(jac@self.plant.data.qvel)-lever*self.plant.data.qvel[7+side]
                target=-float(lever@other)/(float(lever@lever)+.004**2)
                target=float(np.clip(target,-20.,20.))
                torque=np.clip(.025*(target-self.plant.data.qvel[7+side]),-.6,.6)
                blend=self.policy.preparation*(1-probability)
                u[1+side]=(1-blend)*u[1+side]+blend*torque
        return u

    def memory(self):
        return dict(belt=self.belt.copy(),deficit=self.deficit,belt_request=self.belt_request,
                    target_yaw=self.target_yaw,away=getattr(self,'away',None),
                    mode_log=self.mode_log[-1:],anchor=self.anchor.copy(),
                    velocity=self.reference_velocity.copy(),reference_belt=self.reference_belt.copy(),
                    acceleration=self.reference_acceleration.copy())

    def restore_memory(self,state):
        self.belt=state['belt'].copy();self.deficit=state['deficit'];self.belt_request=state['belt_request']
        self.target_yaw=state['target_yaw'];self.away=state['away'];self.mode_log=state['mode_log'].copy()
        self.set_reference(state['anchor'],state['velocity'],state['reference_belt'],state['acceleration'])


@dataclass
class SamplingParameters:
    horizon_steps: int=32
    execute_steps: int=4
    activation_m: float=.016
    phase_uncertainty_m: float=.0008
    risk: float=.5
    preparation: float=.35
    recovery_horizon_steps: int=128
    lean_steps: int=30

    def __post_init__(self):
        if self.execute_steps<1 or self.horizon_steps<self.execute_steps:
            raise ValueError('Prediction horizon must include the executed command block')
        if not 0<=self.risk<=1 or self.phase_uncertainty_m<0 or self.activation_m<=0:
            raise ValueError('Invalid risk, uncertainty or activation range')
        if not 0<=self.preparation<=.35:
            raise ValueError('Shell preparation blend must stay within [0, 0.35]')
        if self.recovery_horizon_steps<self.lean_steps+self.execute_steps:
            raise ValueError('Recovery preview must include the lean pulse and recovery')


class FlatPredictionPlant:
    """Private model/data; live mutable arrays never serve as rollout state."""
    def __init__(self,live):
        self.model=copy.copy(live.model)
        for name in ('geom_surfacevel','body_mass','geom_user'):
            if np.shares_memory(getattr(self.model,name),getattr(live.model,name)):
                raise RuntimeError('Prediction model aliases the live model')
        self.data=mujoco.MjData(self.model)
        self.config=copy.deepcopy(live.config)
        self.dt=live.dt;self.substeps=live.substeps;self.bounds=live.bounds.copy()
        self.fork_id=live.fork_id
        self.all_belt_ids=list(live.all_belt_ids)
        self.belt_ids=list(live.belt_ids);self.smooth_belt_ids=list(live.smooth_belt_ids)
        self.last_input=np.zeros(5)

    def reset_from(self,live,phase_shift=0.):
        mujoco.mj_copyData(self.data,self.model,live.data)
        self.data.qpos[7]+=phase_shift
        # Future external pushes are not passed to the planner.
        self.data.xfrc_applied[:]=0.;self.data.qfrc_applied[:]=0.
        # Solver warm starts are not available from robot encoders/IMU. Do
        # not seed mode decisions with the live solver's previous reactions.
        self.data.qacc_warmstart[:]=0.
        self.model.geom_surfacevel[:]=live.model.geom_surfacevel
        mujoco.mj_forward(self.model,self.data)

    def step(self,u):
        u=np.clip(u,-self.bounds,self.bounds)
        self.data.ctrl[:]=u[:3]
        self.model.geom_surfacevel[self.all_belt_ids]=0.
        self.model.geom_surfacevel[self.belt_ids,1]=u[3:]
        for side,geom in enumerate(self.smooth_belt_ids):
            if geom>=0:self.model.geom_surfacevel[geom,1]=u[3+side]
        self.model.flg_surfacevel=1
        self.last_input[:]=u
        for _ in range(self.substeps):mujoco.mj_step(self.model,self.data)
        mujoco.mj_forward(self.model,self.data)

    def bad_contact(self):
        floor=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
        for contact in self.data.contact:
            if contact.efc_address<0 or floor not in contact.geom:continue
            other=int(contact.geom[1] if int(contact.geom[0])==floor else contact.geom[0])
            if self.model.geom_bodyid[other]==self.fork_id:return True
        return False


def contact_label(model,data):
    """Diagnostics only; neither live mode labels nor loads select an action."""
    floor=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
    loads={};rim=False
    force=np.zeros(6)
    for index,contact in enumerate(data.contact):
        if contact.efc_address<0 or floor not in contact.geom:continue
        other=int(contact.geom[1] if int(contact.geom[0])==floor else contact.geom[0])
        name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,other) or ''
        group=next((s for s in ('shell_A','shell_B','belt_A','belt_B') if name.startswith(s)),None)
        if group is None:continue
        mujoco.mj_contactForce(model,data,index,force)
        if force[0]>.001:loads[group]=loads.get(group,0.)+float(force[0])
        if force[0]>.001 and name.startswith('shell_') and model.geom_user[other,3]==1:rim=True
    total=sum(loads.values())
    if total<.001:return 'air'
    if min(loads.get('shell_A',0.),loads.get('shell_B',0.))>.05*total:return 'dual_rim' if rim else 'dual_shell'
    dominant=max(loads,key=loads.get)
    return dominant+('_rim' if rim and dominant.startswith('shell') else '')


def contact_cost_metrics(model,data):
    floor=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'floor')
    total=slip2=0.
    wrench=np.zeros(6);jac=np.zeros((3,model.nv))
    for index,contact in enumerate(data.contact):
        if contact.efc_address<0 or floor not in contact.geom:continue
        other=int(contact.geom[1] if int(contact.geom[0])==floor else contact.geom[0])
        name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,other) or ''
        if not name.startswith(('shell_','belt_')):continue
        mujoco.mj_contactForce(model,data,index,wrench)
        load=max(0.,float(wrench[0]))
        if load<.001:continue
        mujoco.mj_jac(model,data,jac,None,contact.pos,int(model.geom_bodyid[other]))
        velocity=jac@data.qvel
        if name.startswith('belt_'):velocity+=data.geom_xmat[other].reshape(3,3)@model.geom_surfacevel[other,:3]
        slip2+=load*float(velocity[:2]@velocity[:2]);total+=load
    return total,slip2/max(total,1e-9)


class SamplingGapDH:
    """v6: robust finite-candidate feedback-policy MPC near the equatorial gap.

    Each candidate has one shared first command across all uncertainty
    branches. Later feedback uses newly measured/predicted state at 200 Hz;
    policy selection runs every four ticks. The torque is never held open
    loop for those four ticks. Modes arise from contact simulation.
    """
    def __init__(self,plant,design,path,params=None,belt_enabled=True):
        self.plant=plant;self.design=design;self.path=path
        self.params=params or SamplingParameters()
        self.base=GeometryGapDH(plant,design,belt_enabled)
        self.prediction=FlatPredictionPlant(plant)
        self.roll=GeometryGapDH(self.prediction,design,belt_enabled)
        self.base.reference_path=path;self.roll.reference_path=path
        prep=self.params.preparation
        self.candidates=[GapPolicy(),GapPolicy(0.,0.,prep),GapPolicy(-.002,0.,prep),
                         GapPolicy(.002,0.,prep),GapPolicy(-.005,0.,prep),GapPolicy(.005,0.,prep),
                         GapPolicy(0.,.002,prep),GapPolicy(0.,0.,prep,-.12),GapPolicy(0.,0.,prep,.12),
                         GapPolicy(0.,0.,prep,-.25),GapPolicy(0.,0.,prep,.25)]
        self.standard_candidates=self.candidates.copy()
        self._horizon=self.params.horizon_steps
        self.remaining=0;self.held=np.zeros(5);self.previous=0
        self.previous_policy=GapPolicy();self.recovery_active=False
        self.diagnostics=[]
        self.vref=np.zeros(9);self.beltref=np.zeros(2);self.acceleration=np.zeros(2)

    def set_reference(self,xy,qvel,belt,acceleration):
        self.base.set_reference(xy,qvel,belt,acceleration)
        self.vref=np.asarray(qvel).copy();self.beltref=np.asarray(belt).copy();self.acceleration=np.asarray(acceleration).copy()

    def cost(self,u,step):
        data=self.prediction.data
        xy,velocity,acceleration=self.path(float(data.time))
        rotation=data.xmat[self.prediction.fork_id].reshape(3,3)
        up=np.r_[np.asarray(acceleration)/9.81,1.]
        up/=np.linalg.norm(up)
        angle=np.arccos(np.clip(rotation[:,2]@up,-1.,1.))
        if not np.isfinite(data.qpos).all() or self.prediction.bad_contact() or angle>np.radians(40):
            return 1e6+1e4*(self._horizon-step),True
        position=np.sum((data.qpos[:2]-xy)**2)/.05**2
        speed=np.sum((data.qvel[:2]-velocity)**2)/.15**2
        tilt=(angle/np.radians(4.))**2
        spin=np.sum((data.qvel[7:9]/30.)**2)
        load,slip2=contact_cost_metrics(self.prediction.model,data)
        contact=.5 if load<.05*1.86*9.81 else .05*slip2/.1**2
        impact=.1*max(0.,load/(1.86*9.81)-2.)**2
        cost=2*position+.3*speed+2.*tilt+.03*spin+.002*np.sum((u/self.plant.bounds)**2)+contact+impact
        if step==self._horizon-1:cost+=20*position+8*tilt+speed
        return float(cost),False

    def plan(self):
        start=time.perf_counter();memory=self.base.memory()
        xy,_,_=self.path(float(self.plant.data.time))
        in_opening=abs(self.base.axial_offset())<self.base.half_gap
        error=np.linalg.norm(xy-self.plant.data.qpos[:2])
        if in_opening and error>.006 and np.linalg.norm(self.plant.data.qvel[:2])<.025:
            self.recovery_active=True
        stuck=self.recovery_active and in_opening and error>.006
        # A slow double-rim start needs a posture maneuver, not arbitrary
        # single-shell gain handovers or torques on a supposedly free shell.
        # Keep that recovery policy family until the whole rim zone is left.
        self.candidates=[GapPolicy()] if self.recovery_active else self.standard_candidates.copy()
        if stuck:
            self.candidates += [GapPolicy(lean_pitch_rad=np.radians(angle))
                                for angle in (-6.,-4.,4.,6.)]
        self._horizon=max(self.params.horizon_steps,self.params.recovery_horizon_steps) if stuck else self.params.horizon_steps
        uncertainty=self.params.phase_uncertainty_m/self.base.R
        shifts=(-uncertainty,0.,uncertainty) if uncertainty>0 else (0.,)
        scores=[];first=[];memories=[];traces=[];feasible=[]
        for number,policy in enumerate(self.candidates):
            self.prediction.reset_from(self.plant)
            self.roll.restore_memory(memory);self.roll.policy=policy
            self.roll.bias_scale=1.
            self.roll.lean_scale=1.
            command=np.clip(self.roll.command(),-self.plant.bounds,self.plant.bounds)
            after=self.roll.memory()
            branch_cost=[];branch_trace=[];branch_failed=[]
            for shift in shifts:
                self.prediction.reset_from(self.plant,shift)
                self.roll.restore_memory(after);self.roll.policy=policy
                value=0.;labels=[]
                for step in range(self._horizon):
                    if step==0:u=command
                    else:
                        # Sample a short pulse followed by feedback, so the
                        # prediction can see recovery after crossing the rim.
                        self.roll.bias_scale=float(step<8)
                        self.roll.lean_scale=float(step<self.params.lean_steps)
                        u=np.clip(self.roll.command(),-self.plant.bounds,self.plant.bounds)
                    self.prediction.step(u)
                    cost,bad=self.cost(u,step)
                    value+=cost
                    labels.append(contact_label(self.prediction.model,self.prediction.data))
                    if bad:break
                branch_cost.append(value);branch_trace.append(labels);branch_failed.append(bad)
            risk=self.params.risk
            valid=not any(branch_failed)
            scores.append((1-risk)*float(np.mean(branch_cost))+risk*float(max(branch_cost))+.01*(policy!=self.previous_policy)+(0. if valid else 1e8))
            feasible.append(valid)
            first.append(command);memories.append(after);traces.append(branch_trace)
        selected=int(np.argmin(scores))
        self.base.restore_memory(memories[selected]);self.base.policy=self.candidates[selected]
        self.held=first[selected].copy();self.previous=selected
        self.previous_policy=self.candidates[selected]
        self.remaining=self.params.execute_steps-1
        self.diagnostics.append(dict(time_s=float(self.plant.data.time),selected=selected,scores=scores,
                                     selected_mode_traces=traces[selected],wall_s=time.perf_counter()-start,
                                     shared_first_action=True,shared_action_steps=1,phase_shifts_rad=list(shifts),
                                     predicted_feasible=feasible[selected],all_candidates_failed=not any(feasible)))
        self.diagnostics[-1].update(recovery_preview=bool(stuck),horizon_steps=self._horizon,
                                   selected_policy=vars(self.candidates[selected]),recovery_strategy=self.recovery_active)
        return self.held.copy()

    def command(self):
        if self.remaining>0:
            self.remaining-=1
            age=self.params.execute_steps-1-self.remaining
            self.base.bias_scale=float(age<8)
            self.base.lean_scale=float(age<self.params.lean_steps)
            self.held=np.clip(self.base.command(),-self.plant.bounds,self.plant.bounds)
            return self.held.copy()
        offset=abs(self.base.axial_offset())
        # Plan only near the gap. The rest retains the corrected DH policy.
        xy,_,_=self.path(float(self.plant.data.time))
        idle=(offset<self.base.half_gap and np.linalg.norm(xy-self.plant.data.qpos[:2])<.006
              and np.linalg.norm(self.plant.data.qvel[:2])<.025)
        preparing=float(self.plant.data.time)<float(getattr(self.path,'start_s',0.))
        if offset<self.params.activation_m and not (idle or preparing):return self.plan()
        if offset>=self.params.activation_m:self.recovery_active=False
        self.base.policy=GapPolicy()
        return self.base.command()
