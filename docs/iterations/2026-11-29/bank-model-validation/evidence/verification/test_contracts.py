"""I112 independent frame, COM, baseline and gate contracts; no physics."""
from pathlib import Path
import importlib.util
import numpy as np
import mujoco
import pytest
s=importlib.util.spec_from_file_location('i112_independent_math',Path(__file__).with_name('math_checks.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
XML='''<mujoco><worldbody><body name="fork"><freejoint/><inertial mass="1" pos="0 0 .2" diaginertia=".1 .1 .1"/><body name="carrier" pos=".1 0 0"><joint axis="0 1 0"/><inertial mass=".5" pos=".05 0 .03" diaginertia=".1 .1 .1"/><body name="shell" pos="0 0 .1"><joint axis="1 0 0"/><inertial mass=".2" pos="0 .03 0" diaginertia=".1 .1 .1"/></body></body></body></worldbody></mujoco>'''
RULES=dict(linear=dict(rms_floor=.0002,max_floor=.001,relative_rms=.2,relative_max=.35,required_rms_reduction=.2),angular=dict(rms_floor=.002,max_floor=.01,relative_rms=.2,relative_max=.35,required_rms_reduction=.2),up_rms_deg=.01,up_max_deg=.05)

def test_articulated_wholeCOM_velocity_matches_kinematic_finite_difference(monkeypatch):
    monkeypatch.setattr(mujoco,'mj_step',lambda *a:pytest.fail('No physics allowed'))
    model=mujoco.MjModel.from_xml_string(XML);fk=m.Kinematics(model);q=model.qpos0.copy();q[-2:]=[.3,-.2];v=np.array([.03,-.04,.01,.2,-.1,.3,.4,-.2]);value=fk.state(q,v);eps=1e-6
    plus,minus=q.copy(),q.copy();mujoco.mj_integratePos(model,plus,v,eps);mujoco.mj_integratePos(model,minus,v,-eps)
    derivative=(fk.state(plus,v)['COM_position']-fk.state(minus,v)['COM_position'])/(2*eps)
    np.testing.assert_allclose(value['COM_velocity'],derivative,atol=5e-11,rtol=0)
    assert np.linalg.norm(value['COM_velocity']-value['root_velocity'])>.01
    assert fk.robot_mass==pytest.approx(1.7)


def test_object_angular_velocity_uses_actual_rotated_body_frame():
    model=mujoco.MjModel.from_xml_string(XML);fk=m.Kinematics(model);q=model.qpos0.copy();angle=.7;q[3:7]=[np.cos(angle/2),0,0,np.sin(angle/2)];v=np.zeros(model.nv);v[3:6]=[1.,.2,-.3]
    value=fk.state(q,v);R=np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1.]])
    np.testing.assert_allclose(value['omega_world'],R@v[3:6],atol=1e-14)
    assert value['world_rate_transform_error']<1e-14
    assert not np.allclose(value['omega_world'],v[3:6])


def test_up_angle_resolves_tiny_rotations_and_opposite_directions():
    tiny=1e-8;u=np.array([[0.,0.,1.],[0.,0.,1.]]);v=np.array([[np.sin(tiny),0.,np.cos(tiny)],[0.,0.,-1.]])
    np.testing.assert_allclose(m.angle_degrees(u,v),[np.degrees(tiny),180.],atol=1e-13)


def test_constant_worldrate_baseline_rotates_up_instead_of_freezing_it():
    up=np.array([[0.,0.,1.],[0.,0.,1.]]);omega=np.array([[np.pi,0.,0.],[0.,0.,2.]])
    got=m.constant_rate_up(up,omega,.5)
    np.testing.assert_allclose(got,[[0.,-1.,0.],[0.,0.,1.]],atol=1e-14)


def test_vector_RMS_is_norm_perrow_not_component_RMS():
    value=m.vector_statistics([[3.,4.,0.],[0.,0.,0.]])
    assert value['rms']==pytest.approx(np.sqrt(12.5));assert value['maximum']==5.


def test_strict_floor_noninformative_and_failure_priority():
    r=RULES['linear'];actual=np.array([[r['rms_floor'],0.,0.]])
    g=m.vector_gate(actual,actual,r);assert g['status']=='INCONCLUSIVE' and g['checks']['improvement'] is None
    actual[0,0]=np.nextafter(r['rms_floor'],np.inf);g=m.vector_gate(actual,actual,r);assert g['status']=='PASS'
    g=m.vector_gate(np.zeros((1,3)),np.array([[.1,0.,0.]]),r);assert g['status']=='FAIL' and not g['informative']


def test_nonfinite_prediction_is_not_dropped_from_summary():
    g=m.vector_gate(np.zeros((2,3)),[[0.,0.,0.],[np.nan,0.,0.]],RULES['linear'])
    assert g['status']=='FAIL' and g['error']['count']==2 and g['error']['rms'] is None


def test_input_alignment_rejects_shifted_recorded_command_slice():
    spec=importlib.util.spec_from_file_location('i112_independent_verify_test',Path(__file__).with_name('verify.py'));verify=importlib.util.module_from_spec(spec);spec.loader.exec_module(verify)
    q=np.zeros((8,10));q[:,3]=1.;v=np.zeros((8,9));u=np.arange(40,dtype=float).reshape(8,5)/100.
    normal=np.tile([0.,0.,1.],(8,1));point=np.zeros((8,3));loads=np.tile([18.,0.,0.,0.],(8,1));friction=np.ones(8)
    native=dict(time_s=np.arange(8)*.005,exact_qpos=q,exact_qvel=v,exact_applied=u,exact_previous_applied=np.vstack([np.zeros(5),u[:-1]]),exact_estimated_normal=normal,exact_estimated_contact_point_m=point,exact_estimated_support_loads_N=loads,estimated_friction=friction,command_held_after_row=np.ones(8,bool))
    ids=np.array([1,2,3]);nodes=ids[:,None]+[0,1]
    p=dict(source_index=ids,end_source_index=ids+1,node_source_index=nodes,replay_source_index=nodes[:,:-1],time_s=native['time_s'][ids],node_time_s=native['time_s'][nodes],replay_time_s=native['time_s'][nodes[:,:-1]],horizon_s=np.full(3,.005),horizon_steps=np.ones(3,int),predicted_qpos=q[nodes],predicted_qvel=v[nodes],previous_applied=native['exact_previous_applied'][ids],replay_commands=u[nodes[:,:-1]],prediction_success=np.ones(3,bool),completed_holds=np.ones(3,int),trajectory_valid=np.ones((3,2),bool))
    p.update(estimated_normal=normal[ids],estimated_point=point[ids],estimated_load_N=loads[ids].sum(axis=1),estimated_friction=friction[ids],source_model_unchanged=np.ones(3,bool),start_arguments_unchanged=np.ones(3,bool),fitted_plane_normal=normal[ids],fitted_plane_point=point[ids],plane_offset_m=np.zeros(3))
    d=dict(control_dt_s=.005,time_tolerance_s=1e-8,start_s=.005,last_start_s=.015,conditions=dict(short=dict(expected_starts=3,horizon_steps=1,horizon_s=.005,start_stride_s=.005)))
    assert all(verify.alignment(p,native,'short',d)[2].values())
    p['replay_commands']=u[nodes[:,:-1]+1]
    assert not verify.alignment(p,native,'short',d)[2]['actual_fine_replay_commands']
