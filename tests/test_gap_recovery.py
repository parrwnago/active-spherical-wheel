"""Behavioral contracts for opt-in two-rim posture transfer; no simulator."""
import numpy as np
import pytest

from spherical_wheel.gap_recovery import GapRecovery, GapRecoverySettings, apply_world_lean, quaternion_up


def sample(controller, time, **changes):
    values = dict(time_s=time, desired_velocity_xy=[.025,0.], actual_velocity_xy=[0.,0.],
        loads_N=[9.,9.,0.,0.], rim_axis_world=[1.,0.,0.], normal_world=[0.,0.,1.],
        body_up_world=[0.,0.,1.], angular_speed_rad_s=0.)
    values.update(changes)
    return controller.update(**values)


def controller(): return GapRecovery(18.,.12,.01)


def test_only_persistent_cross_gap_stall_can_start_posture_transfer():
    for changes in [dict(desired_velocity_xy=[0.,0.]), dict(actual_velocity_xy=[.02,0.]),
                    dict(loads_N=[0.,18.,0.,0.]), dict(loads_N=[9.,0.,9.,0.]),
                    dict(normal_world=[.3,0.,.95]), dict(desired_velocity_xy=[0.,.025])]:
        c=controller()
        for time in np.arange(0,1,.005): result=sample(c,time,**changes)
        assert result['mode']=='idle' and not np.any(result['offset_rad'])
    c=controller()
    for time in np.arange(0,.245,.005): assert sample(c,time)['mode']=='idle'
    for time in np.arange(.245,.505,.005): result=sample(c,time)
    assert result['mode']=='shift' and result['selected_rim']==0
    assert result['offset_rad'][0]>0 and abs(result['offset_rad'][1])<1e-15


def test_direction_reversal_and_contact_release_request_smooth_return():
    c=controller()
    for time in np.arange(0,2,.005): before=sample(c,time)
    after=sample(c,2.,desired_velocity_xy=[-.025,0.])
    assert after['mode']=='return' and after['reason']=='direction_reversed'
    assert np.linalg.norm(after['offset_rad']-before['offset_rad']) <= np.radians(.8)*.005+1e-10
    d=controller()
    for time in np.arange(0,2,.005): sample(d,time,desired_velocity_xy=[-.025,0.])
    released=sample(d,2.,desired_velocity_xy=[-.025,0.],loads_N=[0.,18.,0.,0.])
    assert released['selected_rim']==1 and released['reason']=='rim_support_released'
    assert released['mode']=='return'


@pytest.mark.parametrize('guard',[dict(actuator_saturated=True),dict(angular_speed_rad_s=.81),
                                 dict(body_up_world=[np.sin(np.radians(14)),0.,np.cos(np.radians(14))])])
def test_safety_guards_return_without_an_instant_offset_reset(guard):
    c=controller()
    for time in np.arange(0,1.5,.005): before=sample(c,time)
    after=sample(c,1.5,**guard)
    assert after['mode']=='return' and after['reason']=='safety_return'
    assert np.linalg.norm(after['offset_rad'])>0
    assert np.linalg.norm(after['offset_rad']-before['offset_rad']) <= np.radians(.8)*.005+1e-10


def test_bounded_posture_rate_acceleration_timeout_and_stop():
    c=controller(); rows=[]
    for time in np.arange(0,12,.005):
        changes={} if time<6 else dict(desired_velocity_xy=[0.,0.])
        rows.append(sample(c,time,**changes))
    assert any(r['reason']=='bounded_shift_timeout' for r in rows)
    assert max(np.linalg.norm(r['offset_rad']) for r in rows)<=np.radians(2.5)+1e-12
    assert max(np.linalg.norm(r['offset_rate_rad_s']) for r in rows)<=np.radians(.8)+1e-12
    assert max(np.linalg.norm(r['offset_acceleration_rad_s2']) for r in rows)<=np.radians(3.2)+1e-10
    assert np.linalg.norm(rows[-1]['offset_rad'])<np.radians(.01)


def test_geometric_rotation_sign_zero_identity_and_reference_cap():
    q=np.array([1.,0.,0.,0.]); offset=np.radians([2.,0.])
    used,delivered,scale=apply_world_lean(q,offset,np.radians(14.))
    assert quaternion_up(used)[0]>0 and abs(quaternion_up(used)[1])<1e-15
    assert np.linalg.norm(used)==pytest.approx(1.) and scale==1.
    native=np.array([np.cos(np.radians(13.)/2),0.,np.sin(np.radians(13.)/2),0.])
    used,delivered,scale=apply_world_lean(native,offset,np.radians(14.))
    assert np.degrees(np.arccos(quaternion_up(used)[2])) <= 14.+1e-8
    assert 0<scale<1
    untouched,delivered,_=apply_world_lean(native,np.zeros(2),np.radians(14.))
    assert untouched.tobytes()==native.tobytes() and not np.any(delivered)


def test_repeated_clock_does_not_double_advance_and_reset_clears_history():
    c=controller()
    for time in np.arange(0,.5,.005):sample(c,time)
    a=sample(c,.5); b=sample(c,.5)
    np.testing.assert_array_equal(a['offset_rad'],b['offset_rad'])
    assert a['entry_dwell_s']==b['entry_dwell_s']
    with pytest.raises(ValueError):sample(c,.4)
    c.reset(); result=sample(c,0.)
    assert result['mode']=='idle' and not np.any(result['offset_rad'])


def test_settings_reject_invalid_hysteresis_or_limits():
    with pytest.raises(ValueError):GapRecoverySettings(release_shell_share=.1)
    with pytest.raises(ValueError):GapRecoverySettings(offset_rate_deg_s=0.)
