from pathlib import Path
import importlib.util
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('i102_minimax_test',Path(__file__).with_name('minimax.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_infeasible_balanced_intersection_improves_native_peak():
    alpha,d=m.minimax_scale([3.,0.,0.,0.,0.],[-2.,2.,0.,0.,0.],np.ones(5))
    assert alpha==.75 and d['selected_normalized_peak']==1.5
    assert d['native_normalized_peak']==2. and d['selected_normalized_peak']>1.


def test_upper_boundary_of_flat_minimum_wins_tie():
    alpha,d=m.minimax_scale([1.,2.,0.,0.,0.],[0.,-4.,0.,0.,0.],np.ones(5))
    assert alpha==.75 and d['selected_normalized_peak']==1.


@pytest.mark.parametrize('base,direction,expected',[
    ([2.,0.,0.,0.,0.],[1.,0.,0.,0.,0.],0.),
    ([2.,0.,0.,0.,0.],[-.1,0.,0.,0.,0.],1.),
    ([0.,0.,0.,0.,0.],[0.,0.,0.,0.,0.],1.),
    ([1.,0.,0.,0.,0.],[0.,.5,0.,0.,0.],1.)])
def test_endpoints_and_constant_envelopes(base,direction,expected):
    alpha,_=m.minimax_scale(base,direction,np.ones(5));assert alpha==expected


def test_units_sign_and_actuator_permutation_do_not_change_solution():
    base=np.array([3.,0.,.1,0.,0.]);direction=np.array([-2.,2.,.2,0.,0.]);cap=np.ones(5)
    alpha,_=m.minimax_scale(base,direction,cap);order=[2,0,4,1,3];scale=np.array([1.5,.6,.6,.6,.6])
    other,_=m.minimax_scale(-base[order]*scale,-direction[order]*scale,cap[order]*scale)
    assert abs(alpha-other)<1e-15


def test_interior_subgradient_certificate_has_opposing_active_slopes():
    base=np.array([3.,0.,.1,0.,0.]);direction=np.array([-2.,2.,.2,0.,0.]);alpha,d=m.minimax_scale(base,direction,np.ones(5))
    lines=np.r_[base+alpha*direction,-base-alpha*direction];slopes=np.r_[direction,-direction]
    active=slopes[np.isclose(lines,d['selected_normalized_peak'],atol=1e-14,rtol=0)]
    assert active.min()<0<active.max()


def test_arrays_are_not_mutated_or_aliased():
    b=np.array([3.,0.,0.,0.,0.]);d=np.array([-2.,2.,0.,0.,0.]);cap=np.ones(5);copies=[a.copy() for a in [b,d,cap]]
    _,diag=m.minimax_scale(b,d,cap);diag['candidate_scales'][:]=999.
    for actual,expected in zip([b,d,cap],copies):np.testing.assert_array_equal(actual,expected)


@pytest.mark.parametrize('base,direction,cap',[
    ([np.nan]*5,[0.]*5,[1.]*5),([0.]*5,[np.inf]*5,[1.]*5),
    ([0.]*4,[0.]*5,[1.]*5),([0.]*5,[0.]*5,[0.,1.,1.,1.,1.]),
    ([0.]*5,[0.]*5,[-1.,1.,1.,1.,1.])])
def test_invalid_inputs_raise(base,direction,cap):
    with pytest.raises(ValueError):m.minimax_scale(base,direction,cap)
