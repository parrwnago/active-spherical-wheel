from pathlib import Path
import importlib.util
import numpy as np
spec=importlib.util.spec_from_file_location('i100_independent_test',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def test_acceleration_window_needs_both_endpoints():
 t=np.arange(21)*.005;x=np.arange(21,dtype=float);mask=m.v.mask(t,.05,.1);mask[:10]=False;mask[10:]&=m.v.mask(t,.05,.1)[:-10]
 assert np.flatnonzero(mask).tolist()==[20]
def test_independent_angle_is_yaw_invariant():
 q=np.array([[1.,0,0,0],[np.cos(.3),0,0,np.sin(.3)]]);R=m.v.rotations(q);np.testing.assert_allclose(m.v.angle(R[:,:,2],np.tile([0,0,1.],(2,1))),[0,0],atol=1e-14)
def test_signed_zero_is_seen_by_byte_comparison():
 assert not m.v.exact(np.array([-0.]),np.array([0.]));assert m.v.firstdiff(np.array([[0.],[-0.]]),np.zeros((2,1)))==1
def test_partial_window_empty_stats_never_zero_success():
 assert m.v.stats(np.array([0.,.005]),np.array([2.,3.]),np.array([False,False])) is None
