"""Focused independent arithmetic contracts; no simulation or outcome arrays."""
import importlib.util
from pathlib import Path
import numpy as np

spec=importlib.util.spec_from_file_location('i96_verify_contract',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_polyline_clamps_endpoints_and_projects_interior():
    actual=m.polyline(np.array([[-1.,0.],[.5,.2],[2.,1.]]),np.array([[0.,0.],[1.,0.]]))
    np.testing.assert_allclose(actual,[1.,.2,np.sqrt(2)])


def test_quaternion_up_and_frame_rotation():
    R=m.rotation(np.array([[1.,0,0,0],[np.sqrt(.5),np.sqrt(.5),0,0]]))
    np.testing.assert_allclose(R[0],np.eye(3));np.testing.assert_allclose(R[1,:,2],[0,-1,0],atol=1e-15)
    np.testing.assert_allclose(m.angle(R[:,:,2],np.tile([0,0,1],(2,1))),[0,90])


def test_both_acceleration_endpoints_must_be_in_window():
    t=np.arange(21)*.005;window=m.mask(t,.025,.075);used=window.copy();used[:10]=False;used[10:] &= window[:-10]
    np.testing.assert_array_equal(np.flatnonzero(used),[15])
    value=np.arange(21,dtype=float);s=m.stat(t,value,used)
    assert s==dict(maximum=15.,rms=15.,peak_time_s=.075)


def test_first_state_difference_handles_candidate_early_stop():
    t=np.arange(5)*.005;a=np.zeros((5,2));b=np.zeros((3,2));b[2,1]=1
    assert m.first(t,a,b)==.01 and m.first(t,a,b*0) is None
