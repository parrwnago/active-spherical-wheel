"""I111 frame, full-reference, rolling, cache and information-boundary contracts."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import json
import copy
import numpy as np
import pytest
import mujoco
from spherical_wheel.tilt_reference import tilt_quaternion,tilt_angular_velocity

HERE=Path(__file__).resolve().parent
def module(p,name):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
m=module(HERE/'adapter.py','i111_test_adapter');math=m.math
provider_module=module(HERE/'ideal_provider.py','i111_test_provider')
CFG=json.loads((HERE/'settings.json').read_text())


def test_minimal_up_rate_matches_independent_chart_difference_and_body_frame():
    theta=np.array([.2,-.15]);rate=np.array([.06,.08]);eps=1e-6
    eq=tilt_quaternion(np.array([-.04,.03]));actual=math.qmul([np.cos(.4),0,0,np.sin(.4)],tilt_quaternion([.1,.2]))
    q=tilt_quaternion(theta);result=math.minimal_up_rate(q,tilt_angular_velocity(theta,rate),eq,math.rotation(actual))
    up_plus=math.rotation(math.qmul(eq,tilt_quaternion(theta+eps*rate)))[:,2]
    up_minus=math.rotation(math.qmul(eq,tilt_quaternion(theta-eps*rate)))[:,2]
    derivative=(up_plus-up_minus)/(2*eps)
    np.testing.assert_allclose(np.cross(result['omega_world'],result['desired_up_world']),derivative,atol=1e-9,rtol=0)
    assert abs(result['omega_world']@result['desired_up_world'])<1e-14
    np.testing.assert_allclose(math.rotation(actual)@result['omega_body'],result['omega_world'],atol=1e-14)


def test_rolling_compensates_nonzero_body_rotation_at_every_record():
    rows=np.zeros((2,2,5));rows[:,0,0]=.12;rows[:,1,1]=-.1
    jrot=np.array([[[0,.12,0],[-.1,0,0]],[[0,.12,0],[-.1,0,0]]])
    result=math.allocate(rows,jrot,[.06,0.],[.04,.03,.0],CFG)
    assert not result['bounded_fallback']
    np.testing.assert_allclose(result['matrix']@result['drive']+np.tile([.06,0.],2)+result['rotation_velocity_xy'].reshape(-1),0.,atol=1e-14)
    old=math.allocate(rows,jrot,[.06,0.],[0.,0.,0.],CFG)
    assert not np.array_equal(result['drive'],old['drive'])


def test_bounded_fallback_reports_infeasible_residual_without_false_identity():
    cfg=copy.deepcopy(CFG);cfg['drive_reference_bounds']=[.01]*5
    rows=np.zeros((1,2,5));rows[0,0,0]=.12;rows[0,1,1]=.12
    result=math.allocate(rows,np.zeros((1,2,3)),[1.,1.],np.zeros(3),cfg)
    assert result['bounded_fallback'] and result['solver_success']
    assert np.max(abs(result['drive']))<=.01+1e-12
    assert np.linalg.norm(result['residual_xy'])>1.


XML='''<mujoco><size nuser_geom="5"/><worldbody><body name="fork" pos="0 0 .12"><freejoint/><inertial mass="1" pos="0 0 .2" diaginertia=".01 .01 .01"/><geom name="fork_geom" type="sphere" size=".01" contype="0" conaffinity="0"/>
<body name="carrier"><joint name="shaft_joint" axis="0 1 0"/><inertial mass=".2" pos="0 0 0" diaginertia=".001 .001 .001"/><geom name="belt_A_smooth" type="sphere" size=".12" contype="0" conaffinity="0"/><geom name="belt_B_smooth" type="sphere" size=".12" contype="0" conaffinity="0"/>
<body name="shell_A"><joint name="shell_A_joint" axis="1 0 0"/><inertial mass=".2" pos="0 0 0" diaginertia=".001 .001 .001"/><geom name="shell_A_smooth" type="sphere" size=".12" contype="0" conaffinity="0"/></body>
<body name="shell_B"><joint name="shell_B_joint" axis="1 0 0"/><inertial mass=".2" pos="0 0 0" diaginertia=".001 .001 .001"/><geom name="shell_B_smooth" type="sphere" size=".12" contype="0" conaffinity="0"/></body></body></body></worldbody></mujoco>'''


class Controller:
    def __init__(self):
        model=mujoco.MjModel.from_xml_string(XML);data=mujoco.MjData(model);mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        fork=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'fork');self.carrier_id=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'carrier')
        self.plant=SimpleNamespace(model=model,data=data,fork_id=fork,bounds=np.array([1.5,.6,.6,.6,.6]),last_input=np.zeros(5))
        def error(q,v):
            delta=np.zeros(model.nv);mujoco.mj_differentiatePos(model,delta,1.,q,data.qpos)
            return np.r_[delta,data.qvel-v]
        self.plant.error=error
        self.params=SimpleNamespace(rolling_allocation='least_squares',max_lean_deg=28.,lean_gain=1.,shaft_error='rolling',heading_actuation='shells',support_feedforward=1.)
        self._tilt_reference=None;self._yaw_error=None;self._held=None;self._vref=np.zeros(9);self.radius=.12;self.lean_factor=.973
        self.ordinary=dict(equilibrium=dict(qpos=np.r_[0.,0.,.12,1.,0.,0.,0.,0.,0.,0.],u=np.zeros(5)))
        self.K=np.arange(90,dtype=float).reshape(5,18)/9000.
        self.locator=SimpleNamespace(records=self.records)
        self.has_contact=True
    def records(self,*args):
        if not self.has_contact:return []
        model=self.plant.model;geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'shell_A_smooth')
        return [dict(name='shell_A_smooth',geom=geom,body=int(model.geom_bodyid[geom]),pos=np.array([0.,0.,0.]),normal=np.array([0.,0.,1.]),normal_force=18.,force=np.array([0.,0.,18.]),friction=.7,tangent_force_norm=0.)]
    def support_torque(self,normal,loads):
        out=np.zeros(5);out[0]=.2*normal[0];out[1]=.2*normal[1]*loads['shell_A']/max(sum(loads.values()),1e-12)
        return out
    def _terrain_feedback(self,q,v,ff,normal,measurement,touching):
        if touching:self._held=dict(vref=v.copy(),feedforward=ff.copy(),loads=copy.deepcopy(measurement['loads_N']),gain=self.K.copy())
        load=measurement['loads_N'] if self._held is None else self._held['loads']
        error,feedback_v=m.native_error(self,q,v,normal);support=self.support_torque(normal,load)
        return ff+support-self.K@error,dict(K=self.K.copy(),error=error,reference_qvel=feedback_v,support_torque=support)


def command(c,adapter,time,theta):
    c.plant.data.time=float(time);q=c.ordinary['equilibrium']['qpos'].copy();q[:2]=[.02,0.];q[3:7]=tilt_quaternion(theta);raw_quat=q[3:7].copy()
    v=np.r_[.06,0.,0.,0.,0.,0.,0.,0.,0.];ff=np.zeros(5);normal=np.array([.01,-.02,np.sqrt(1-.01**2-.02**2)])
    loads=dict(shell_A=18. if c.has_contact else 0.,shell_B=0.,belt_A=0.,belt_B=0.)
    with adapter.command_context(v[:2]):
        c.locator.records(c.plant.data,np.zeros(3),np.zeros(3))
        request,returned=c._terrain_feedback(q,v,ff,normal,dict(loads_N=loads),c.has_contact)
    c._vref=v
    applied=np.clip(request,-c.plant.bounds,c.plant.bounds)
    info=dict(reference_qpos=q,reference_qvel=v,reference_quat=raw_quat,rolling_feedforward=ff,
        feedback_reference_qvel=returned['reference_qvel'],feedback_gain=returned['K'],error=returned['error'],
        estimate=dict(normal=normal),support_command=returned['support_torque'],equilibrium_command=np.zeros(5),
        lqr_command=-returned['K']@returned['error'],transition_command_delta=np.zeros(5),heading_command=np.zeros(5),fade_command_delta=np.zeros(5),
        requested=request,clipping_command_delta=applied-request)
    applied,info,diag=adapter.finish(applied,info);adapter.validate(info,q[:2],np.zeros(2),diag)
    return applied,info,diag


def zero_provider(time,lead):
    return dict(current_xy=np.array([.06*time,0.]),future_xy=np.array([.06*(time+lead),0.]),current_normal=np.array([0.,0.,1.]),future_normal=np.array([0.,0.,1.]),current_query_time_s=time,future_query_time_s=time+lead)


def test_zero_contrast_C_P_prefix_is_bit_exact_and_used_quat_corrected():
    c,p=Controller(),Controller();C=m.FeatureAdapter(c,'C');P=m.FeatureAdapter(p,'P',zero_provider)
    for index in range(30):
        theta=np.array([.03*np.sin(index/10),.01]);ca,ci,cd=command(c,C,index*.005,theta);pa,pi,pd=command(p,P,index*.005,theta)
        assert ca.tobytes()==pa.tobytes()
        for key in ['reference_qpos','reference_qvel','reference_quat','rolling_feedforward','lqr_command']:
            assert ci[key].tobytes()==pi[key].tobytes()
        assert pd['reference_generator']['preview_contrast_norm_rad']==0.
        np.testing.assert_array_equal(ci['reference_quat'],cd['used_reference_quat'])
    assert np.linalg.norm(cd['reference_generator']['omega_world'])>0.
    assert not np.array_equal(cd['raw_native_reference_quat'],ci['reference_quat'])


def test_current_holding_gain_and_used_cache_survive_preview_and_dropout():
    c=Controller()
    def preview(time,lead):
        value=zero_provider(time,lead)
        if time>0.:value['future_normal']=np.array([0.,-.1,np.sqrt(.99)])
        return value
    a=m.FeatureAdapter(c,'P',preview)
    _,info,first=command(c,a,0.,[0.,0.]);command(c,a,.005,[0.,0.]);_,info,second=command(c,a,.010,[0.,0.])
    assert second['reference_generator']['contrast_projection_active']
    assert np.linalg.norm(second['reference_generator']['map_contrast_rad'])<=np.radians(2.)+1e-15
    assert np.linalg.norm(second['used_reference_qvel'][3:6])>0.
    np.testing.assert_array_equal(second['holding_normal'],second['current_native_control_normal'])
    np.testing.assert_array_equal(second['native_gain'],c.K)
    held=copy.deepcopy(c._held);c.has_contact=False
    _,_,third=command(c,a,.015,[0.,0.])
    assert third['allocation']['mode']=='dropout_hold_used_cache'
    np.testing.assert_array_equal(third['allocation']['drive'],np.r_[held['vref'][6:],held['feedforward'][3:]])
    np.testing.assert_array_equal(c._held['vref'],held['vref'])


def test_current_variant_rejects_map_provider_and_P_requires_it():
    with pytest.raises(ValueError):m.FeatureAdapter(Controller(),'C',zero_provider)
    with pytest.raises(ValueError):m.FeatureAdapter(Controller(),'P')


def test_provider_clones_geometry_and_uses_nominal_stations_only():
    class Terrain:
        def __init__(self,slope=.1):self.slope=slope
        def spec(self):return dict(slope=self.slope)
        @classmethod
        def from_spec(cls,s):return cls(**s)
        def normal_at(self,x,y):return np.array([-self.slope*x,0.,1.])/np.sqrt(1+(self.slope*x)**2)
    class Path:
        def spec(self):return dict(speed=.06)
        def __call__(self,t):return np.array([min(.06*t,1.2),0.]),np.array([.06,0.]),np.zeros(2)
    original=Terrain();provider=provider_module.IdealTerrainProvider(original,Path());original.slope=100.
    pair=provider.query_pair(5.,.5)
    np.testing.assert_allclose(pair['current_xy'],[.3,0.],atol=1e-15);np.testing.assert_allclose(pair['future_xy'],[.33,0.],atol=1e-15)
    assert pair['current_normal'][0]>-.1 and provider.pair_queries==1 and provider.normal_queries==2


def test_solver_failure_is_exposed_even_when_reference_fallback_is_bounded(monkeypatch):
    def failed(*args,**kwargs):return SimpleNamespace(success=False,x=np.zeros(5))
    monkeypatch.setattr(math,'lsq_linear',failed)
    cfg=copy.deepcopy(CFG);cfg['drive_reference_bounds']=[.01]*5
    rows=np.zeros((1,2,5));rows[0,0,0]=.12;rows[0,1,1]=.12
    result=math.allocate(rows,np.zeros((1,2,3)),[1.,1.],np.zeros(3),cfg)
    assert result['bounded_fallback'] and not result['solver_success']
    assert result['mode']=='bounded_solver_failure_clip'
    assert np.max(abs(result['drive']))<=.01
