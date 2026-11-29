from pathlib import Path
import importlib.util
import numpy as np
ROOT=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('i108_independent_contract_math',ROOT/'verify.py');m=importlib.util.module_from_spec(s);s.loader.exec_module(m)

def test_full_rotation_detects_horizontal_spin_hidden_by_yaw():
 q=np.array([[1.,0.,0.,0.]])
 R=m.v.rotations(q)
 omega=np.einsum('nij,nj->ni',R,np.array([[.2,0.,0.]]))
 assert abs(omega[0,2])==0
 assert np.linalg.norm(omega[0])>.05

def test_enabled_held_step_excludes_unheld_terminal_and_pre_enable():
 t=np.array([19.995,20.,20.005,20.010]);u=np.array([.5,.510,.525,-.6]);previous=np.array([0.,.5,.510,.525]);held=np.array([True,True,True,False])
 assert abs(m.enabled_held_step(t,u,previous,held,20.)-.015)<1e-14

def test_acceleration_window_requires_both_endpoints_inside():
 t=np.arange(3990,4021)*.005;window=m.v.mask(t,20.,20.1);good=window.copy();good[:10]=False;good[10:]&=window[:-10]
 assert not good[10:20].any()
 assert good[20:].all()

def test_polyline_distance_clamps_to_finite_segments():
 line=np.array([[0.,0.],[1.,0.],[1.,1.]]);points=np.array([[-1.,0.],[.5,.1],[2.,2.]])
 np.testing.assert_allclose(m.v.polyline(points,line),[1.,.1,np.sqrt(2)],atol=1e-14,rtol=0)
