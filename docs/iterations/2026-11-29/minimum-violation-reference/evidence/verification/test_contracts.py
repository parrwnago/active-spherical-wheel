from pathlib import Path
import importlib.util
import numpy as np
spec=importlib.util.spec_from_file_location('i102_independent_contract',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def test_scalar_interval_and_infeasible_conflict():
 np.testing.assert_array_equal(m.interval(np.zeros(5),np.array([2.,0,0,0,0]),np.ones(5)),[0.,.5]);assert m.interval(np.array([3.,0,0,0,0]),np.array([-2.,2.,0,0,0]),np.ones(5)) is None
def test_LP_finds_hand_infeasible_optimum():assert abs(m.lp(np.array([3.,0,0,0,0]),np.array([-2.,2.,0,0,0]),np.ones(5))-1.5)<1e-12
def test_signed_zero_is_a_real_byte_difference():assert not m.v.exact(np.array([-0.]),np.array([0.]))
def test_window_acceleration_excludes_cross_boundary_pair():
 t=np.arange(21)*.005;inside=m.v.mask(t,.05,.1);valid=inside.copy();valid[:10]=False;valid[10:]&=inside[:-10];assert np.flatnonzero(valid).tolist()==[20]
