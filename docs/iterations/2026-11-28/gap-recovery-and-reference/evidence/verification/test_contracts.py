import importlib.util
from pathlib import Path
import numpy as np

spec=importlib.util.spec_from_file_location('i95_independent_contract',Path(__file__).with_name('verify.py'))
v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)


def test_bitwise_prefix_difference_handles_identical_nan_rows():
    a=np.array([[np.nan,0.],[1.,2.]]);b=a.copy()
    assert v.firstdiff(a,b) is None
    b[1,0]=3.;assert v.firstdiff(a,b)==1


def test_sampled_span_and_exposure_are_distinct():
    t=np.arange(5)*.005;r=v.spans(t,np.array([False,True,True,True,False]))[0]
    assert np.isclose(r['span_s'],.01) and r['sample_count']==3


def test_geometry_uses_finite_segment_endpoints():
    np.testing.assert_allclose(v.polyline(np.array([[.4,.2],[2.,0.]]),np.array([[0.,0.],[1.,0.]])),[.2,1.])


def test_body_rotation_preserves_full_angular_norm():
    q=np.tile([np.cos(.4),0.,0.,np.sin(.4)],(3,1));R=v.rotations(q);w=np.array([[1.,2.,3.],[-1.,4.,2.],[0.,0.,.2]])
    np.testing.assert_allclose(np.linalg.norm(np.einsum('nij,nj->ni',R,w),axis=1),np.linalg.norm(w,axis=1))
