from pathlib import Path
import importlib.util
import numpy as np
import pytest
s=importlib.util.spec_from_file_location('i105_private_test',Path(__file__).with_name('references.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
def test_only_selected_shells_and_no_input_aliases():
 raw=np.arange(9,dtype=float);actual=-np.arange(9,dtype=float);old=raw.copy();used=m.private_reference(raw,actual,[2],.5,True)
 np.testing.assert_array_equal(used[:8],raw[:8]);assert used[8]==0.;np.testing.assert_array_equal(raw,old);used[0]=99;assert raw[0]==0
@pytest.mark.parametrize('eligible,ramp',[(False,1.),(True,0.)])
def test_inactive_native_copy_exact(eligible,ramp):
 raw=np.arange(9,dtype=float);used=m.private_reference(raw,-raw,[1,2],ramp,eligible);np.testing.assert_array_equal(used,raw);assert used is not raw

def test_full_ramp_zeroes_selected_velocity_errors_across_all_LQR_rows():
 raw=np.arange(9,dtype=float);actual=-raw;K=np.arange(90,dtype=float).reshape(5,18);used=m.private_reference(raw,actual,[1,2],1.,True)
 error=np.r_[np.zeros(9),actual-used];assert error[16]==error[17]==0
 rawerror=np.r_[np.zeros(9),actual-raw];expected=-K@rawerror+K[:,16]*rawerror[16]+K[:,17]*rawerror[17]
 np.testing.assert_array_equal(-K@error,expected)

def test_invalid_shell_or_ramp_rejected():
 with pytest.raises(ValueError):m.private_reference(np.zeros(9),np.zeros(9),[0],1.,True)
 with pytest.raises(ValueError):m.private_reference(np.zeros(9),np.zeros(9),[1],1.01,True)
