from pathlib import Path
import importlib.util
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('i99_filter_test',Path(__file__).with_name('normal_filter.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
def normal(angle):return np.array([np.sin(angle),0.,np.cos(angle)])


def test_native_passthrough_and_lazy_activation_have_no_extra_jump():
    f=m.ControlNormal()
    for i in range(20):
        raw=normal(.001*i);d=f.update(raw,.005*i)
        np.testing.assert_array_equal(d['control_normal'],raw)
        assert not d['active']
    raw=normal(.1);d=f.update(raw,.1,activate=True)
    assert d['active'] and d['initialized_now'] and d['activation_control_index']==20
    np.testing.assert_array_equal(d['control_normal'],raw)


def test_exact_normalized_low_pass_formula_and_constant_input_convergence():
    f=m.ControlNormal();a=normal(0.);b=normal(.2);f.update(a,0.,True)
    d=f.update(b,.005);expected=a+.005/.205*(b-a);expected/=np.linalg.norm(expected)
    np.testing.assert_allclose(d['control_normal'],expected,atol=1e-17,rtol=0)
    for i in range(2,1001):d=f.update(b,i*.005)
    np.testing.assert_allclose(d['control_normal'],b,atol=1e-10,rtol=0)
    assert d['active']


def test_unit_norm_and_persistent_activation_without_clock_release():
    f=m.ControlNormal();f.update(normal(.1),0.,True)
    for i in range(1,100):
        d=f.update(normal((-1.)**i*1.2),i*.005,False)
        assert d['active'] and abs(np.linalg.norm(d['control_normal'])-1.)<1e-14


def test_repeated_time_and_snapshots_do_not_alias_or_change_held_input():
    f=m.ControlNormal();raw=normal(.1);d=f.update(raw,0.,True)
    d['control_normal'][:]=100.;raw[:]=200.
    again=f.update(normal(.4),0.,False)
    np.testing.assert_array_equal(again['control_normal'],normal(.1))
    snap=f.snapshot();snap['previous_control_normal'][:]=100.
    np.testing.assert_array_equal(f.snapshot()['previous_control_normal'],normal(.1))


def test_rounded_control_clock_backward_missing_and_reset():
    f=m.ControlNormal()
    for i in range(30):d=f.update(normal(.1),max(0.,i*.005-2e-11),i==20)
    assert d['active'] and d['activation_control_index']==20
    with pytest.raises(ValueError,match='backwards'):f.update(normal(.1),.14)
    with pytest.raises(ValueError,match='missing'):f.update(normal(.1),.155)
    f.reset();assert f.snapshot() is None
    d=f.update(normal(.2),0.);assert not d['active']


@pytest.mark.parametrize('raw',[[0.,0.,0.],[0.,0.,2.],[np.nan,0.,1.],[0.,1.]])
def test_invalid_raw_normal_is_rejected(raw):
    with pytest.raises(ValueError,match='unit finite'):m.ControlNormal().update(raw,0.)
