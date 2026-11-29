from pathlib import Path
import importlib.util
import numpy as np
s=importlib.util.spec_from_file_location('i111_independent_math',Path(__file__).with_name('math_checks.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)

def test_minimal_up_rate_world_body_frames_and_parallel_spin():
 eq=m.rotation_vector([0,0,np.pi/2]);actual=m.rotation_vector([0,np.pi/2,0]);r=m.minimal_up_rate([0.,0.],[.2,0.],eq,actual)
 np.testing.assert_allclose(r['world'],[0.,.2,0.],atol=1e-10);np.testing.assert_allclose(r['body'],actual.T@np.array([0,.2,0]),atol=1e-10)
 r=m.minimal_up_rate([.3,-.2],[.1,.2],eq,actual);assert abs(r['world']@r['up_world'])<1e-12
 np.testing.assert_allclose(np.cross(r['world'],r['up_world']),r['up_dot_world'],atol=2e-10)

def test_rotating_contact_velocity_includes_body_and_internal_joint():
 import mujoco
 model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><body name="base"><freejoint/><geom type="sphere" size=".1" mass="1"/><body name="arm" pos="1 0 0"><joint type="hinge" axis="0 0 1"/><geom type="sphere" pos="1 0 0" size=".1" mass="1"/></body></body></worldbody></mujoco>');data=mujoco.MjData(model);data.qpos[:]=[0,0,0,np.sqrt(.5),0,0,np.sqrt(.5),0];mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data);point=np.array([0.,2.,0.]);jac=np.zeros((3,7));mujoco.mj_jac(model,data,jac,None,point,2);velocity=np.array([0.,0.,0.,0.,0.,.3,.4]);expected=np.array([-.3*2-.4,0.,0.]);np.testing.assert_allclose(jac@velocity,expected,atol=1e-12)
 # At the lower point r=(0,0,-R), positive body angular X drives surface +Y.
 np.testing.assert_allclose(np.cross([.2,0.,0.],[0.,0.,-.1]),[0.,.02,0.],atol=1e-14)

def test_box_constrained_rolling_KKT_has_correct_active_signs():
 good=m.allocation_optimality(np.eye(2),[2.,-.5],[1.,-.5],np.ones(2),np.ones(2));assert good['passed']
 wrong=m.allocation_optimality(np.eye(2),[2.,-.5],[-1.,-.5],np.ones(2),np.ones(2));assert not wrong['passed']
