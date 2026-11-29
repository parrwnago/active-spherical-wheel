from pathlib import Path
import importlib.util
import numpy as np
import mujoco
p=Path(__file__).with_name('verify.py');spec=importlib.util.spec_from_file_location('i110_independent_contracts',p);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)

def test_world_angular_velocity_is_rotated_to_body_coordinates():
 state=np.zeros(24);state[5:9]=[np.sqrt(.5),0,0,np.sqrt(.5)];state[12:15]=[1.,0.,0.];state[9:12]=[.1,.2,.3]
 q,dq=v.state_qv(state)
 np.testing.assert_allclose(dq[3:6],[0.,-1.,0.],atol=1e-14,rtol=0)
 np.testing.assert_array_equal(dq[:3],[.1,.2,.3])
 np.testing.assert_allclose(v.rotation(q[3:7])@dq[3:6],state[12:15],atol=1e-14,rtol=0)
 assert abs(float(v.angle(np.array([[0.,0.,1.]]),np.array([[0.,1.,0.]]))[0])-90)<1e-12

def test_internal_hinge_motion_changes_COM_velocity_with_stationary_root():
 xml='<mujoco><worldbody><body name="fork"><freejoint/><inertial mass="1" pos="0 0 0" diaginertia="1 1 1"/><body><joint type="hinge" axis="0 0 1"/><inertial mass="1" pos="1 0 0" diaginertia="1 1 1"/></body></body></worldbody></mujoco>'
 model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model);data.qvel[-1]=2.
 mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);mujoco.mj_comVel(model,data);mujoco.mj_subtreeVel(model,data)
 np.testing.assert_allclose(data.subtree_linvel[1],[0.,1.,0.],atol=1e-14,rtol=0)
 assert not np.any(data.qvel[:3])

def test_zero_normal_tangent_force_and_hold_quadrature_are_distinct_from_pressure():
 rows=np.zeros((2,16));rows[:,4:7]=[0.,0.,1.];rows[:,12]=1;rows[0,7:10]=[0.,2.,0.];rows[1,7:10]=[0.,0.,3.]
 result,diagnostic=v.force_reduce({'contact_rows':rows,'time_s':np.array([.001]),'contact_offsets':np.array([0,2])})
 np.testing.assert_array_equal(result['all'][0],[0.,2.,3.]);np.testing.assert_array_equal(result['pressure_normal_sum'][0],[0.,0.,3.]);assert diagnostic['zero_normal_nonzero_tangent_rows']==1
 samples=np.array([0.,10.,0.,10.,0.]);mass=2.;delta_v=samples.sum()*.001/mass
 assert mass*delta_v/.005==samples.mean() and samples.mean()!=samples[-1]

def test_direct_recorded_clip_identity_tolerates_regrouped_component_roundoff():
 p={k:np.zeros((1,5)) for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta']};p['exact_equilibrium_command'][0,0]=.1;p['exact_rolling_feedforward'][0,0]=.2;p['exact_support_command'][0,0]=.3;p.update(exact_feedback_gain=np.zeros((1,5,18)),exact_error=np.zeros((1,18)),exact_requested=np.array([[.1+(.2+.3),0,0,0,0]]),exact_input_bounds=np.full((1,5),1.5));p['exact_applied']=p['exact_requested'].copy()
 reconstructed=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
 assert not np.array_equal(reconstructed,p['exact_applied'])
 lqr_error,ledger_error=v.ledger_checks(p);assert lqr_error==0 and 0<ledger_error<1e-11
