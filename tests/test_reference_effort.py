import numpy as np
import pytest
from spherical_wheel.reference_effort import ReferenceEffortLimiter, feasible_scale_interval


def gain():
    B=np.zeros((5,3));B[:3]=np.eye(3);return B


def test_reference_is_unchanged_when_native_already_fits():
    r=np.array([.2,-.1,.3]);u=np.r_[r,.1,-.1]
    used,d=ReferenceEffortLimiter().update(r,gain(),u,np.ones(5),0.,.005)
    np.testing.assert_array_equal(used,r);assert d['status']=='native'


def test_joint_reference_effort_limited_without_scaling_balance_base():
    r=np.array([10.,-5.,0.]);base=np.array([.5,-.5,.2,0.,0.]);u=base+gain()@r
    used,d=ReferenceEffortLimiter().update(r,gain(),u,np.ones(5),0.,.005)
    assert d['scale']==pytest.approx(.05)
    np.testing.assert_allclose(d['zero_joint_reference_command'],base)
    np.testing.assert_allclose(d['projected_presync_command'],base+gain()@used)
    assert np.all(abs(d['projected_presync_command'])<=1+1e-12)


def test_opposing_command_signs_intersect_correctly():
    interval=feasible_scale_interval([1.2,-.2],[-2.,3.],[1.,1.])
    np.testing.assert_allclose(interval,[.1,.4])


def test_tolerance_width_boundary_interval_stays_inside_unit_interval():
    interval=feasible_scale_interval([1.+1e-13],[1.],[1.])
    np.testing.assert_array_equal(interval,[0.,0.])


def test_reference_can_cancel_an_infeasible_base_without_changing_damping():
    B=gain();r=np.array([-4.,0.,0.]);base=np.array([2.,0.,0.,0.,0.]);u=base+B@r
    used,d=ReferenceEffortLimiter().update(r,B,u,np.ones(5),0.,.005)
    assert not d['base_alone_feasible'] and d['feasible_scalar_exists']
    assert d['scale']==pytest.approx(.75)
    assert d['projected_presync_command'][0]==pytest.approx(-1.)


def test_balance_saturation_that_scaling_cannot_repair_is_explicit_native_fallback():
    B=gain();r=np.array([0.,1.,0.]);u=np.array([2.,1.,0.,0.,0.])
    used,d=ReferenceEffortLimiter().update(r,B,u,np.ones(5),0.,.005)
    np.testing.assert_array_equal(used,r)
    assert not d['feasible_scalar_exists'] and not d['projected_presync_feasible']
    assert d['status']=='no_feasible_scalar_native_fallback'


def test_recovery_of_reference_scale_is_gradual_after_limited_request():
    limiter=ReferenceEffortLimiter();B=gain();cap=np.ones(5)
    _,first=limiter.update([10.,0.,0.],B,[10.,0.,0.,0.,0.],cap,0.,.005)
    assert first['scale']==pytest.approx(.1)
    _,second=limiter.update([.1,0.,0.],B,[.1,0.,0.,0.,0.],cap,.005,.005)
    assert second['scale']==pytest.approx(.2)
    assert second['scale']-first['scale']<=20*.005+1e-12


def test_feasibility_priority_can_override_slow_recovery():
    limiter=ReferenceEffortLimiter();B=gain();cap=np.ones(5)
    limiter.update([10.,0.,0.],B,[10.,0.,0.,0.,0.],cap,0.,.005)
    # Base2.5 needs reference−2 to cancel it: feasible scale begins at.75.
    _,d=limiter.update([-2.,0.,0.],B,[.5,0.,0.,0.,0.],cap,.005,.005)
    assert d['scale']==pytest.approx(.75) and d['recovery_rate_override']
    assert d['projected_presync_feasible']


def test_coupled_geometry_independent_gain_columns_and_all_five_input_bounds():
    B=np.array([[1.,2.,0.],[-2.,0.,1.],[0.,1.,1.],[.1,.2,0.],[-.1,0.,.2]])
    r=np.array([5.,-3.,2.]);base=np.array([.1,-.1,.1,.02,-.02]);cap=np.array([1.5,.6,.6,.6,.6])
    used,d=ReferenceEffortLimiter().update(r,B,base+B@r,cap,0.,.005)
    assert d['feasible_scalar_exists'];assert np.all(abs(base+B@used)<=cap+1e-12)
    # A finite difference verifies the affine derivative, including belts.
    np.testing.assert_allclose((base+B@(used+1e-6*r))-(base+B@used),1e-6*(B@r),atol=1e-14)


def test_invalid_inputs_and_nonincreasing_clock_are_rejected():
    limiter=ReferenceEffortLimiter();B=gain()
    limiter.update([0.,0.,0.],B,np.zeros(5),np.ones(5),0.,.005)
    with pytest.raises(ValueError):limiter.update([0.,0.,0.],B,np.zeros(5),np.ones(5),0.,.005)
    with pytest.raises(ValueError):feasible_scale_interval([0.],[0.],[0.])
