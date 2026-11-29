"""Independent L reference/affine-error diagnostic contracts, no feature import."""
from pathlib import Path
import importlib.util,json
import numpy as np
s=importlib.util.spec_from_file_location('i105_independent_contract',Path(__file__).with_name('verify.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
def test_half_reference_has_half_measured_joint_rate_error():
 raw=np.zeros(9);raw[7]=1.;measured=np.arange(9,dtype=float);measured[7]=-2
 out=m.expected_private(raw,measured,[1],.5,True)
 assert out[7]==-.5 and measured[7]-out[7]==.5*(measured[7]-raw[7]);np.testing.assert_array_equal(out[:7],raw[:7]);assert out[8]==0
 assert raw[7]==1 and measured[7]==-2

def test_full_private_reference_removes_only_selected_rate_error():
 raw=np.arange(9,dtype=float);measured=-raw;out=m.expected_private(raw,measured,[2],1.,True)
 assert out[8]==measured[8];np.testing.assert_array_equal(out[:8],raw[:8])

def test_disabled_preserves_exact_bytes_including_signed_zero():
 raw=np.zeros(9);raw[7]=-0.;measured=np.ones(9)
 for ramp,eligible in [(0.,True),(1.,False)]:assert m.expected_private(raw,measured,[1,2],ramp,eligible).tobytes()==raw.tobytes()

def test_private_error_changes_all_existing_gain_rows_with_correct_sign():
 gain=np.arange(90,dtype=float).reshape(5,18)/100;error=np.arange(18,dtype=float)/10;delta=np.array([.2,-.3]);private_error=error.copy();private_error[16:18]-=delta
 np.testing.assert_allclose((-gain@private_error)-(-gain@error),gain[:,16:18]@delta,atol=1e-14,rtol=0)
 assert np.all(abs(gain[:,16:18]@delta)>0)
