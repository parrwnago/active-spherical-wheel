"""Focused I113 route-frame/crossing/fixed-final-window contracts."""
from pathlib import Path
import importlib.util
import numpy as np
s=importlib.util.spec_from_file_location('i113_primary_contracts',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)

def test_phase_errors_are_invariant_under_declared_site_frame():
 xy=np.array([[.3,.1],[.5,-.2]]);ref=np.array([[.2,0.],[.4,-.1]]);tan=np.array([[1.,0.],[0.,1.]]);a=m.frame_errors(xy,ref,tan);theta=np.deg2rad(113);R=np.array([[np.cos(theta),-np.sin(theta)],[np.sin(theta),np.cos(theta)]]);origin=np.array([-2.4,10.]);b=m.frame_errors(xy@R.T+origin,ref@R.T+origin,tan@R.T)
 for x,y in zip(a,b):np.testing.assert_allclose(x,y,atol=2e-15)
 np.testing.assert_allclose(a[1],[.1,-.1]);np.testing.assert_allclose(a[2],[.1,-.1])

def test_curved_phase_cross_is_not_initial_fixed_axis_projection():
 timed,along,cross=m.frame_errors([[.1,1.]],[[0.,1.]],[[0.,1.]])
 np.testing.assert_allclose([timed[0],along[0],cross[0]],[.1,0.,-.1]);assert (np.array([.1,1.])-np.array([0.,1.]))[1]==0.

def test_self_crossing_distance_and_position_do_not_verify_motion_branch():
 path=np.array([[-1.,-1.],[1.,1.],[-1.,1.],[1.,-1.]]);point=np.array([[0.,0.]]);assert m.core.legacy.polyline_distance(point,path)[0]==0.;timed,_,_=m.frame_errors(point,point,[[2**-.5,2**-.5]]);assert timed[0]==0.;actual_velocity=np.array([1.,-1.]);reference_velocity=np.array([1.,1.]);assert np.linalg.norm(actual_velocity-reference_velocity)==2.

def test_fixed_final_coverage_cannot_be_replaced_by_early_last_two_seconds():
 from types import SimpleNamespace
 d=dict(start_s=1.,moving_duration_s=dict(s=45.),end_s=dict(s=56.),final_span_s=2.)
 path=lambda t:(np.zeros(2),np.zeros(2),np.zeros(2));clock=m.clock(d,'s',path);assert clock['final_start_s']==54. and clock['end_s']==56.
 t=np.arange(0.,53.+.0025,.005);assert m.core.mask(t,54.,56.).sum()==0;assert m.core.mask(t,51.,53.).sum()==401
