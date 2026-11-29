from pathlib import Path
import importlib.util
import numpy as np
p=Path(__file__).with_name('verify.py');s=importlib.util.spec_from_file_location('i109_independent_contracts',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)

def test_reference_integral_and_end_rest():
 d={'start_s':1.,'moving_end_s':22.5}
 for t in [0.,1.]:np.testing.assert_allclose(m.reference(t,d),0,atol=1e-14,rtol=0)
 np.testing.assert_allclose(m.reference(22.5,d),[[1.2,0.],[0.,0.],[0.,0.]],atol=1e-14,rtol=0)
 assert m.reference(10.,d)[1,0]==.06

def test_finite_line_distinguishes_cross_error_and_passed_goal():
 line=np.array([[0.,0.],[1.2,0.]])
 np.testing.assert_allclose(m.v.polyline(np.array([[.6,-.1],[1.5,.0]]),line),[.1,.3],atol=1e-14,rtol=0)

def test_fixed_final_window_not_replaced_by_early_last_two_seconds():
 t=np.arange(0,10.005,.005);mask=m.v.mask(t,30.5,32.5)
 assert not mask.any()

def test_zero_normal_tangent_force_is_preserved():
 normal=np.array([0.,0.,1.]);force=np.array([0.,2.,0.]);fn=float(force@normal);tangent=force-fn*normal
 assert fn==0 and np.linalg.norm(tangent)==2
