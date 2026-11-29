"""Focused state-machine/algebra contracts; no simulator or stability claim."""
from pathlib import Path
import importlib.util,json
import numpy as np
import pytest

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i97_escape_test',HERE/'escape.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
SETTINGS=json.loads((HERE/'settings.json').read_text())
CAP=np.array([1.5,.6,.6,.6,.6])


def policy():return m.EscapeTorque(SETTINGS,18.,.12,.01,.002)
def update(p,i,**changes):
    args=dict(time_s=i*.005,desired_velocity=[.02,0.],actual_velocity=[0.,0.],loads_N=[9.,9.,0.,0.],
        axis_world=[1.,0.,0.],normal_world=[0.,0.,1.],body_up_world=[0.,0.,1.],angular_speed=0.,
        joint_reference=[.2,-.1,.1],joint_velocity=[0.,0.,0.],native_command=np.zeros(5),bounds=CAP)
    args.update(changes);return p.update(**args)
def warm(p,end=200):
    result=None
    for i in range(end+1):result=update(p,i)
    return result


def test_trigger_rise_timeout_return_and_one_attempt():
    p=policy();history=[update(p,i) for i in range(601)]
    assert history[49]['mode']=='idle' and history[50]['mode']=='drive'
    assert history[50]['pulse_start_control_index']==50
    assert not np.any(history[50]['extra_presync_command'])
    assert history[51]['extra_presync_command'][0]>0
    assert history[350]['mode']=='return' and history[350]['reason']=='bounded_pulse_timeout'
    assert history[450]['mode']=='done'
    assert all(not np.any(r['extra_presync_command']) for r in history[450:])
    assert all(r['attempted'] for r in history[50:])


@pytest.mark.parametrize('changes',[
    dict(desired_velocity=[0.,0.]),dict(actual_velocity=[.004,0.]),
    dict(loads_N=[18.,0.,0.,0.]),dict(loads_N=[8.,8.,2.,0.]),
    dict(normal_world=[.3,0.,1.]),dict(desired_velocity=[0.,.02]),
    dict(body_up_world=[.3,0.,1.]),dict(angular_speed=1.),
    dict(native_command=[1.5,0.,0.,0.,0.])])
def test_ineligible_conditions_never_emit_extra(changes):
    p=policy()
    for i in range(70):d=update(p,i,**changes)
    assert d['mode']=='idle' and not d['attempted'] and not np.any(d['extra_presync_command'])


def test_budget_direction_and_slew_when_rate_reference_changes():
    p=policy();previous=np.zeros(3)
    for i in range(301):
        d=update(p,i,joint_reference=[.2,-.1,.1] if i<200 else [-2.,2.,-2.])
        assert np.all(abs(d['used_extra_torque_Nm'])<=d['extra_budget_Nm'])
        assert np.all(abs(d['used_extra_torque_Nm']-previous)<=d['extra_slew_limit_Nm_s']*.005+1e-12)
        assert np.all(d['instantaneous_pd_torque_Nm']*d['joint_rate_error_rad_s']>=0)
        if i==200:assert d['instantaneous_tracking_direction_opposed']
        previous=d['used_extra_torque_Nm']


def test_support_release_is_continuous_then_returns_exactly_zero():
    p=policy();before=warm(p)
    release=update(p,201,loads_N=[18.,0.,0.,0.])
    assert release['mode']=='return' and release['reason']=='rim_support_released'
    np.testing.assert_array_equal(release['used_extra_torque_Nm'],before['used_extra_torque_Nm'])
    previous=release['used_extra_torque_Nm']
    for i in range(202,302):
        d=update(p,i,loads_N=[18.,0.,0.,0.])
        assert np.all(abs(d['used_extra_torque_Nm'])<=abs(previous)+1e-14)
        previous=d['used_extra_torque_Nm']
    assert d['mode']=='done' and not np.any(d['extra_presync_command'])


def test_headroom_overrides_slew_explicitly_and_native_infeasible_fallback():
    p=policy();warm(p)
    d=update(p,201,native_command=[1.49,0.,0.,0.,0.])
    assert d['headroom_projection_changed'] and d['actual_extra_slew_exceeded']
    assert d['used_presync_command'][0]<=1.5
    d=update(p,202,native_command=[1.6,0.,0.,0.,0.])
    assert d['explicit_native_infeasible_fallback'] and not d['native_presync_feasible']
    np.testing.assert_array_equal(d['extra_presync_command'],np.zeros(5))
    assert d['used_presync_command'][0]==1.6


@pytest.mark.parametrize('changes,reason',[
    (dict(desired_velocity=[0.,0.]),'stop_requested'),
    (dict(desired_velocity=[-.02,0.]),'direction_reversed'),
    (dict(angular_speed=1.),'native_limit_or_attitude_safety'),
    (dict(native_command=[0.,.6,0.,0.,0.]),'native_limit_or_attitude_safety')])
def test_abort_reasons(changes,reason):
    p=policy();warm(p);d=update(p,201,**changes)
    assert d['mode']=='return' and d['reason']==reason


def test_recovered_motion_dwell():
    p=policy();warm(p)
    for i in range(201,220):d=update(p,i,actual_velocity=[.016,0.])
    assert d['mode']=='drive'
    d=update(p,220,actual_velocity=[.016,0.])
    assert d['mode']=='return' and d['reason']=='travel_recovered'


def test_control_index_repeat_no_alias_reset_and_backward_time():
    p=policy()
    for i in range(100):d=update(p,i,time_s=max(0.,i*.005-2e-11))
    used=d['used_extra_torque_Nm'].copy();d['used_extra_torque_Nm'][:]=999.
    again=update(p,99,joint_reference=[100.,100.,100.])
    np.testing.assert_array_equal(again['used_extra_torque_Nm'],used)
    with pytest.raises(ValueError,match='backwards'):update(p,98)
    with pytest.raises(ValueError,match='missing'):update(p,101)
    p.reset();d=update(p,0)
    assert d['mode']=='idle' and not d['attempted'] and not np.any(d['extra_presync_command'])
