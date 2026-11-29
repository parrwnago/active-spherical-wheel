"""Selected synthetic I90 timing, common-frame and adequacy contracts."""
import numpy as np
import pytest
from core import rotation,constant_velocity_qpos,angular_world,angle_degrees,dynamic_summary,match_indices,derive,summarize

RULE=dict(rms_floor=.0002,max_floor=.001,relative_rms=.2,relative_max=.35,required_rms_reduction_vs_nochange=.2)


def state(q=None):
    return np.r_[np.zeros(3),[1.,0,0,0] if q is None else q,np.zeros(3)]


def test_quaternion_sign_is_irrelevant_and_bad_norm_is_rejected():
    q=np.array([np.cos(.3),np.sin(.3),0,0]);np.testing.assert_array_equal(rotation(q),rotation(-q))
    with pytest.raises(ValueError):rotation(q*2)
    with pytest.raises(ValueError):rotation(np.array([np.nan,0,0,0]))


def test_world_angular_comparison_uses_each_own_body_frame():
    q=np.array([state(),state([2**-.5,0,0,2**-.5])]);v=np.zeros((2,9));v[0,3]=1;v[1,4]=-1
    got=angular_world(q,v);np.testing.assert_allclose(got,[[1,0,0],[1,0,0]],atol=1e-15)


def test_constant_velocity_baseline_integrates_attitude_instead_of_freezing_it():
    q=state();v=np.array([1,2,3,1,0,0,4,5,6.]);got=constant_velocity_qpos(q,v,.01)
    np.testing.assert_allclose(got[:3],[.01,.02,.03]);np.testing.assert_allclose(got[7:],[.04,.05,.06])
    np.testing.assert_allclose(rotation(got[3:7])[:,2],[0,-np.sin(.01),np.cos(.01)],atol=1e-15)


def test_up_metric_ignores_yaw_and_resolves_small_angle():
    z=np.array([0.,0.,1.]);assert angle_degrees(z,z)==0
    value=angle_degrees(z,[0,np.sin(1e-7),np.cos(1e-7)])
    assert value==pytest.approx(np.degrees(1e-7),rel=1e-12)


def test_timestamp_matching_is_exact_unique_and_can_use_accumulated_clock():
    t=np.array([105.51999999997,105.52499999997]);np.testing.assert_array_equal(match_indices(t,[105.52,105.525]),[0,1])
    with pytest.raises(ValueError):match_indices(t,[105.53])
    with pytest.raises(ValueError):match_indices([1,1],[1])


def test_dynamic_increment_gate_does_not_hide_error_behind_large_current_speed():
    # Endpoints1.000vs1.020m/s differ by2%, but modeled dynamic increment is absent.
    got=dynamic_summary(np.array([[.02,0,0]]),np.zeros((1,3)),RULE)
    assert not got['gates']['increment_rms_error'] and not got['gates']['rms_better_than_nochange']


def test_resolved_prediction_passes_fixed_rms_and_max_guards():
    actual=np.array([[.01,0,0],[0,.02,0]]);got=dynamic_summary(actual,.9*actual,RULE)
    assert all(got['gates'].values())
    assert got['error']['rms']==pytest.approx(.1*np.sqrt((.01**2+.02**2)/2))


def test_quiet_signal_is_not_certified_for_gain_redesign():
    got=dynamic_summary(np.zeros((3,3)),np.zeros((3,3)),RULE)
    assert not got['gates']['informative_actual_increment']
    assert got['gates']['increment_rms_error']


def test_worst_hold_is_retained_even_when_rms_is_small():
    actual=np.tile([.01,0,0],(100,1));pred=actual.copy();pred[50,0]+=.004
    got=dynamic_summary(actual,pred,RULE)
    assert got['gates']['increment_rms_error'] and not got['gates']['increment_max_error']


def test_shared_start_makes_endpoint_and_increment_error_identical():
    q=np.array([state(),state()]);v=np.zeros((2,9));v[:,0]=.8
    p=dict(start_qpos=q,start_qvel=v,predicted_qpos=q.copy(),predicted_qvel=v.copy(),time_s=np.array([1.,2.]),end_time_s=np.array([1.005,2.005]))
    p['predicted_qvel'][:,0]+=.008;actual=v.copy();actual[:,0]+=.01
    s=derive(p,q,actual,np.tile([1.,0,0,0],(2,1)),.005)
    np.testing.assert_allclose(s['velocity_error'],s['predicted_velocity_increment']-s['actual_velocity_increment'],atol=1e-15)
    np.testing.assert_array_equal(s['up_direction_error_deg'],0)


def fixture_arrays():
    from evaluate import integrity
    d=dict(expected_rows=2,nominal_start_s=1.,control_dt_s=.005,time_tolerance_s=1e-8,unit_quaternion_tolerance=1e-6)
    native=dict(time_s=np.array([1.,1.005,1.01]),exact_qpos=np.tile(state(),(3,1)),exact_qvel=np.zeros((3,9)),
        exact_applied=np.zeros((3,5)),exact_previous_applied=np.zeros((3,5)),exact_estimated_normal=np.tile([0.,0,1],(3,1)),exact_estimated_contact_point_m=np.zeros((3,3)))
    p=dict(time_s=native['time_s'][:2].copy(),end_time_s=native['time_s'][1:].copy(),source_index=np.array([0,1]),
        start_qpos=native['exact_qpos'][:2].copy(),start_qvel=native['exact_qvel'][:2].copy(),
        predicted_qpos=native['exact_qpos'][1:].copy(),predicted_qvel=native['exact_qvel'][1:].copy(),
        previous_applied=np.zeros((2,5)),held_command=np.zeros((2,5)),estimated_normal=native['exact_estimated_normal'][:2].copy(),
        estimated_point=native['exact_estimated_contact_point_m'][:2].copy(),prediction_success=np.ones(2,bool))
    return integrity,d,native,p


def test_exact_previous_input_guard_detects_one_hold_misalignment():
    integrity,d,native,p=fixture_arrays();_,_,g=integrity(p,native,d);assert all(g.values())
    p['previous_applied'][1,0]=.001;_,_,g=integrity(p,native,d)
    assert not g['exact_state_command_and_previousinput_boundary'] and g['full_time_grid']


def test_failed_prediction_row_is_retained_and_stops_complete_set():
    integrity,d,native,p=fixture_arrays();p['predicted_qvel'][1,0]=np.nan;p['prediction_success'][1]=False
    i,j,g=integrity(p,native,d)
    assert len(i)==len(j)==2 and not g['finite_predictions'] and not g['all_prediction_calls_succeeded']
    assert g['complete_shape_and_count'] and not all(g.values())
