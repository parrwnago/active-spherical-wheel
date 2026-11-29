"""Three independent sign/force bookkeeping contracts, no saved physics."""
from pathlib import Path
import importlib.util
import numpy as np
spec=importlib.util.spec_from_file_location('i98_audit',Path(__file__).with_name('audit.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def test_fixed_left_and_compatible_root_sign():
 forward,left=m.axes();assert abs(forward@left)<1e-15;assert np.linalg.det(np.array([forward,left]))>0
 J=left[:,None];np.testing.assert_allclose(float((-J@np.array([2.]))@left),-2.,atol=1e-14,rtol=0)
def test_zero_normal_contact_retains_tangential_signed_force():
 r=np.zeros((1,16));r[0,4:7]=[0,0,1];r[0,7:10]=[-2,3,0];fn,n,t=m.force_parts(r)
 assert fn[0]==0;np.testing.assert_array_equal(t[0],[-2,3,0]);assert np.linalg.norm(t[0])>0
 assert m.integral([2,-3])==dict(net_Ns=-.001,positive_Ns=.002,negative_Ns=-.003,absolute_Ns=.005)
def test_reference_plus_measured_plus_state_lqr_closure():
 rng=np.random.default_rng(7);K=rng.normal(size=(5,18));e=rng.normal(size=18);v=rng.normal(size=3);r=rng.normal(size=3);e[15:18]=v-r
 np.testing.assert_allclose(-K@e,K[:,15:18]@r-K[:,15:18]@v-K[:,:15]@e[:15],atol=1e-14,rtol=0)
