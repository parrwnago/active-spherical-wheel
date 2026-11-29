from pathlib import Path
import importlib.util,json
import numpy as np
import pytest

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i103_goal_test',HERE/'goal_filter.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
CFG=json.loads((HERE/'settings.json').read_text())
def normal(i):
    a=.1*np.sin(i*.03);return np.array([np.sin(a),0.,np.cos(a)])
def update(f,i,stop=100,acceleration=None,activate=None):
    f.set_plan([.02,0.] if i<stop else [0.,0.],[.001,0.] if i<stop else [0.,0.] if acceleration is None else acceleration)
    if acceleration is not None:f.set_plan([.02,0.] if i<stop else [0.,0.],acceleration)
    return f.update(normal(i),max(0.,i*.005-2e-11),i==20 if activate is None else activate)


def test_exact_H_prefix_elapsed_dwell_tau_ramp_and_exact_raw_completion():
    J=m.GoalAwareControlNormal(CFG);H=m.h.ControlNormal();first=None
    for i in range(301):
        d=update(J,i);old=H.update(normal(i),max(0.,i*.005-2e-11),i==20)
        if not np.array_equal(d['control_normal'],old['control_normal']) and first is None:first=i
        if i<=150:np.testing.assert_array_equal(d['control_normal'],old['control_normal'])
        if i==149:assert d['goal_release']['mode']=='moving'
        if i==150:assert d['goal_release']['mode']=='release' and d['goal_release']['effective_time_constant_s']==.2
        if 150<=i<250:
            tau=.2*(1.-m.quintic((i-150)/100))
            assert abs(d['goal_release']['effective_time_constant_s']-tau)<1e-15
            assert d['blend']==.005/(d['goal_release']['effective_time_constant_s']+.005)
        if i>=250:
            assert not d['active'] and d['goal_release']['mode']=='native_goal'
            np.testing.assert_array_equal(d['control_normal'],normal(i))
    assert first==151


def test_low_speed_with_nonzero_acceleration_or_Gshift_does_not_release():
    J=m.GoalAwareControlNormal(CFG)
    for i in range(201):d=update(J,i,acceleration=[.001,0.])
    assert d['goal_release']['mode']=='moving'
    for i in range(201,301):d=update(J,i,activate=True)
    assert d['goal_release']['mode']=='moving'


def test_stop_dwell_restarts_after_motion_resumes():
    J=m.GoalAwareControlNormal(CFG)
    for i in range(130):update(J,i)
    for i in range(130,141):update(J,i,stop=1000)
    for i in range(141,191):d=update(J,i)
    assert d['goal_release']['mode']=='moving' and d['goal_release']['stop_entry_control_index']==141
    d=update(J,191);assert d['goal_release']['mode']=='release'


def test_no_activation_means_no_goal_release():
    J=m.GoalAwareControlNormal(CFG)
    for i in range(200):d=update(J,i,stop=0,activate=False)
    assert d['goal_release']['mode']=='moving' and not d['active']
    np.testing.assert_array_equal(d['control_normal'],normal(199))


def test_internal_reset_preserves_history_repeat_noalias_and_explicit_reset():
    J=m.GoalAwareControlNormal(CFG)
    for i in range(251):d=update(J,i)
    assert d['goal_release']['internal_reset_now'] and d['goal_release']['internal_reset_count']==1
    assert d['goal_release']['original_activation_control_index']==20 and d['activation_control_index'] is None
    d['goal_release']['planned_velocity'][:]=999.
    again=update(J,250);assert again['goal_release']['internal_reset_count']==1
    np.testing.assert_array_equal(again['goal_release']['planned_velocity'],np.zeros(2))
    d=update(J,251,activate=True);assert not d['active'] and d['goal_release']['internal_reset_count']==1
    J.reset();d=update(J,0,stop=1000,activate=True)
    assert d['active'] and d['goal_release']['internal_reset_count']==0 and d['goal_release']['mode']=='moving'


def test_plan_is_required_and_validated_without_state_advance():
    J=m.GoalAwareControlNormal(CFG)
    with pytest.raises(RuntimeError,match='plan'):J.update(normal(0),0.)
    with pytest.raises(ValueError,match='plan'):J.set_plan([np.nan,0.],[0.,0.])
    assert J.index is None
