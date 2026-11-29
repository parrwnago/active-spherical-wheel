"""Small algebra contracts, not full-controller stability or physics tests."""
import importlib.util
from pathlib import Path
import numpy as np

spec=importlib.util.spec_from_file_location('branch_lookup',Path(__file__).with_name('lookup.py'))
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)


def fixture():
    phases=np.array([1.,1.2,1.9,2.1]);gains=np.zeros((4,5,18))
    gains[:,1,3]=[-30,-28,29,27];gains[:,2,3]=[-2,-1,2,1]
    gains[:,1,12]=gains[:,1,3]/10;gains[:,2,12]=gains[:,2,3]/10
    gains[:,3,0]=np.arange(4)
    belt=np.stack([np.full((5,18),2.),np.full((5,18),4.)])
    return mod.BranchGainLookup(dict(shell_A=(phases,gains),belt_A=(np.array([1.,2.]),belt)))


def test_restricts_missing_interval_without_new_gain_values():
    bank=fixture();row=np.arange(18.)
    gain,d=bank.lookup(1.6,dict(shell_A=10.),1.4,row)
    np.testing.assert_array_equal(gain[0],row)
    assert gain[1,3]==-28 and gain[2,3]==-1
    assert d['families']['shell_A']['phase_low_rad']==1.2
    assert d['combined_direct_roll_coefficient']<0


def test_negative_lever_selects_other_branch():
    gain,d=fixture().lookup(1.5,dict(shell_A=10.),1.8,np.zeros(18))
    assert gain[1,3]==29 and d['combined_direct_roll_coefficient']<0


def test_native_preserved_and_weighting_includes_all_rows():
    bank=fixture();row=np.arange(18.)
    n,_=bank.lookup(1.6,dict(shell_A=3.,belt_A=1.),1.4,row,'native')
    shell,_=mod.interpolate(*bank.supports['shell_A'],1.6)
    belt,_=mod.interpolate(*bank.supports['belt_A'],1.6)
    expected=.75*shell+.25*belt;expected[0]=row
    np.testing.assert_array_equal(n,expected)
    r,d=bank.lookup(1.6,dict(shell_A=3.,belt_A=1.),1.4,row)
    np.testing.assert_array_equal(r[3:],(.75*bank.supports['shell_A'][1][1]+.25*belt)[3:])
    assert d['families']['belt_A']['reason']=='native_family'


def test_shaft_only_is_different_from_branch_restriction():
    bank=fixture()
    shaft,_=bank.lookup(1.8,dict(shell_A=1.),1.1,np.zeros(18),'shaft_only')
    restricted,_=bank.lookup(1.8,dict(shell_A=1.),1.1,np.zeros(18))
    assert shaft[1,3]==-29 and restricted[1,3]==-28


def test_periodic_shaft_and_native_phase_wrap():
    bank=fixture()
    a,_=bank.lookup(1.6,dict(shell_A=1.),1.4,np.zeros(18))
    b,_=bank.lookup(1.6-2*np.pi,dict(shell_A=1.),1.4+2*np.pi,np.zeros(18))
    np.testing.assert_allclose(a,b,atol=1e-12,rtol=0)


def test_lever_singularity_is_explicit_native_fallback():
    bank=fixture();n,_=bank.lookup(1.6,dict(shell_A=1.),np.pi/2,np.zeros(18),'native')
    r,d=bank.lookup(1.6,dict(shell_A=1.),np.pi/2,np.zeros(18))
    np.testing.assert_array_equal(n,r)
    assert d['actual_lever_sign']==0
    assert 'fallback' in d['families']['shell_A']['reason']


def test_refuses_disconnected_same_sign_branch():
    phases=np.array([0.,np.pi,2*np.pi]);g=np.zeros((3,5,18))
    bank=mod.BranchGainLookup(dict(shell_A=(phases,g)))
    import pytest
    with pytest.raises(ValueError,match='disconnected'):
        bank.lookup(0.,dict(shell_A=1.),0.,np.zeros(18))
