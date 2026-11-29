import copy,json
from pathlib import Path
import numpy as np
import pytest
from core import boolean_runs,first_dwell,command_metrics,settling,signals,legacy,clock,summarize

DEFS=json.loads(Path(__file__).with_name('definitions.json').read_text())


def fixture(t):
    n=len(t);bounds=np.tile([1.5,.6,.6,.6,.6],(n,1));q=np.zeros((n,10));q[:,3]=1;v=np.zeros((n,9))
    return dict(time_s=np.asarray(t,float),exact_qpos=q,exact_qvel=v,exact_reference_quat=np.tile([1.,0,0,0],(n,1)),
        exact_reference_xy=np.zeros((n,2)),exact_reference_velocity_m_s=np.zeros((n,2)),exact_reference_acceleration_m_s2=np.zeros((n,2)),
        exact_applied=np.zeros((n,5)),exact_requested=np.zeros((n,5)),exact_previous_applied=np.zeros((n,5)),exact_input_bounds=bounds,
        command_held_after_row=np.arange(n)<n-1,no_truth_or_terrain_read_during_command=np.ones(n,bool),native_feedback_boundary_verified=np.ones(n,bool),
        native_observer_update_count=np.ones(n,int),mirror_previous_applied_matches_physical=np.ones(n,bool),exact_heading_command=np.zeros((n,5)))


def settle_signals(t):
    return {k:np.zeros(len(t)) for k in ['goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s']}


def test_dwell_requires_state_span_not_number_times_dt():
    t=np.arange(401)*.005
    assert not first_dwell(t[:-1],np.ones(400,bool),0,2)['complete']
    assert first_dwell(t,np.ones(401,bool),0,2)['confirmation_s']==2


def test_missing_clock_breaks_dwell():
    t=np.r_[np.arange(200)*.005,1.01+np.arange(200)*.005]
    assert not first_dwell(t,np.ones(400,bool),0,2.1)['complete']


def test_return_right_censor_and_later_exit():
    t=np.arange(801)*.005;good=np.ones(len(t),bool);good[500:551]=False
    r=first_dwell(t,good,0,4)
    assert r['entry_s']==0 and r['later_qualifying_exits'][0]['start_s']==2.5 and r['final_good_tail_start_s'] is None


def test_final_unheld_command_does_not_add_clipping_duration():
    r=fixture(np.arange(5)*.005);r['exact_requested'][-1]=1000.;r['exact_applied'][-1]=r['exact_input_bounds'][-1]
    c=command_metrics(r)
    assert c['own']['clipped_any_seconds']==0 and c['held_seconds']==.02


def test_clipping_duration_dimensional_and_clip_identity():
    r=fixture(np.arange(5)*.005);r['exact_requested'][:2,3]=.9;r['exact_applied'][:2,3]=.6;r['exact_previous_applied'][1:]=r['exact_applied'][:-1]
    c=command_metrics(r)
    assert c['clip_identity'] and c['own']['clipped_any_seconds']==.01 and c['original_design']['applied_exceeded_any_seconds']==.01


def test_prior_input_is_actual_previous_command():
    r=fixture(np.arange(5)*.005);r['exact_previous_applied'][3,0]=.1
    assert not command_metrics(r)['previous_applied_identity']


def test_total_angular_stop_rejects_fast_tilt_with_zero_world_z():
    t=np.arange(401)*.005;s=settle_signals(t);s['total_angular_speed_rad_s'][:]=.1
    c=dict(moving_end=0.,final_start=0.,end=2.)
    r=settling(t,s,c,DEFS)
    assert r['historical_world_z_four_condition_passed'] and not r['required_settling_passed'] and not r['total_angular_rotation_passed']


def test_total_angular_norm_frame_invariant_while_world_z_differs():
    r=fixture(np.arange(3)*.005);angle=.6;r['exact_qpos'][:,3:7]=[np.cos(angle/2),np.sin(angle/2),0,0];r['exact_qvel'][:,3:6]=[0.,1.,0.]
    s=signals(r,'straight')
    assert np.allclose(s['total_angular_speed_rad_s'],1.) and np.all(s['world_z_speed_abs_rad_s']<1.)


def test_final_window_cannot_pass_on_two_second_endpoints_only():
    t=np.array([0.,2.]);s=settle_signals(t);r=settling(t,s,dict(moving_end=0.,final_start=0.,end=2.),DEFS)
    assert not r['final_window_complete'] and not r['required_settling_passed']


def test_geometric_projection_is_segment_distance():
    path=np.array([[0.,0.],[1.,0.]])
    assert np.allclose(legacy.polyline_distance([[.4,.2],[2.,0.]],path),[.2,1.])


def test_quaternion_sign_does_not_change_up_error():
    r=fixture(np.arange(3)*.005);r['exact_reference_quat']*=-1
    assert np.array_equal(signals(r,'arc')['native_up_error_deg'],np.zeros(3))


def test_partial_but_contiguous_run_is_performance_failure_not_invalid_evidence():
    r=fixture(np.arange(5)*.005);r['exact_qpos'][:,:2]=legacy.planned_origin('straight');r['exact_reference_xy'][:]=r['exact_qpos'][:,:2]
    row,_=summarize(r,dict(completed=False,failure='physical early stop'),'straight',DEFS)
    assert row['evidence_valid'] and row['decision']=='LIMITATIONS_REMAIN' and not row['performance_passed']


def test_missing_case_is_recorded_and_cannot_pass_subset_as_full_campaign():
    from evaluate import aggregate,invalid_case
    complete={name:dict(evidence_valid=True,performance_passed=True,completed=True,failure=None,settling=dict(position_speed_balance_passed=True,required_settling_passed=True,historical_world_z_four_condition_passed=True)) for name in DEFS['case_order']}
    complete[DEFS['case_order'][-1]]=invalid_case(DEFS['case_order'][-1],['missing sealed precision'])
    result=aggregate(complete,DEFS)
    assert result['all_registered_case_ids_reported'] and not result['all_case_outputs_present'] and result['decision']=='INVALID_EVIDENCE' and not result['all_nine_primary_passed']
