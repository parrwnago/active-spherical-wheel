"""I111 useful boundary/recording contracts; no simulator is constructed."""
from pathlib import Path
import importlib.util
import json
import sys
from types import SimpleNamespace
import numpy as np
import pytest

P=Path(__file__).resolve().parent/'run_case.py'
spec=importlib.util.spec_from_file_location('_i111_runner_contracts',P)
r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


def test_three_arms_use_the_exact_original_bank_fixture_and_clock():
    assert [x['job_id'] for x in r.JOBS] == ['bank_N','bank_C','bank_P']
    assert all(x['terrain_id']=='bank' and x['physical_stop_s']==32.5 and x['capture_s']==[0.,32.5] for x in r.JOBS)
    assert all(x['phase_rad']==-1. and x['yaw_deg']==0. for x in r.JOBS)
    assert r.SETTINGS['planned_stop_s']==22.5 and r.SETTINGS['goal_hold_s']==10.
    assert r.SETTINGS['parameters']==r.old.i91.SETTINGS['original_parameters']
    assert r.SETTINGS['native_I109_all50_parity_required']
    assert r.fixture_module().make_terrain('bank').spec()['features']


def test_unknown_or_old_campaign_job_rejected():
    for job in ('straight_m100_N','flat_N','bank_S0'):
        with pytest.raises(ValueError): r.job_for(job)


def test_candidate_requires_complete_fresh_native_all50_parity(tmp_path):
    protocol=tmp_path/'protocol.json';protocol.write_text('{}')
    native=tmp_path/'bank_N';native.mkdir()
    proof=dict(job_id='bank_N',variant='N',recording_saved=True,integrity_passed=True,
        physical_horizon_reached=True,physical_failure=None,
        native_I109_all50_exact=True,protocol_sha256=r.sha(protocol))
    file=native/'outcome.json';file.write_text(json.dumps(proof))
    assert r.require_native(native,r.job_for('bank_C'),protocol)==proof
    proof['physical_horizon_reached']=False;file.write_text(json.dumps(proof))
    with pytest.raises(ValueError):r.require_native(native,r.job_for('bank_C'),protocol)
    proof['physical_horizon_reached']=True
    proof['native_I109_all50_exact']=False;file.write_text(json.dumps(proof))
    with pytest.raises(ValueError):r.require_native(native,r.job_for('bank_P'),protocol)
    proof['native_I109_all50_exact']=True;proof['integrity_passed']=False;file.write_text(json.dumps(proof))
    with pytest.raises(ValueError):r.require_native(native,r.job_for('bank_C'),protocol)


def test_initial_proof_does_not_claim_later_history_or_initial_output_equality(tmp_path):
    keys=('exact_qpos','exact_qvel','exact_previous_applied','exact_observer_generalized',
          'exact_observer_interval_mean','exact_observer_wrench')
    native={key:np.zeros((3,3)) for key in keys};native['exact_applied']=np.zeros((3,5))
    candidate={key:value.copy() for key,value in native.items()}
    candidate['exact_applied'][0,4]=.015;candidate['exact_qpos'][1,0]=.001
    a,b=tmp_path/'native.npz',tmp_path/'candidate.npz';np.savez(a,**native);np.savez(b,**candidate)
    assert r.initial_pair_proof(a,b)['passed']
    candidate['exact_qvel'][0,0]=1e-9;np.savez(b,**candidate)
    assert not r.initial_pair_proof(a,b)['passed']


def precision_fixture():
    n=3
    d=dict(time_s=np.arange(n)*.005,truth_time_s=np.arange(n)*.005,
        exact_qpos=np.zeros((n,10)),exact_qvel=np.zeros((n,9)),
        exact_applied=np.zeros((n,5)),exact_requested=np.zeros((n,5)),
        exact_previous_applied=np.zeros((n,5)),exact_input_bounds=np.tile(r.SETTINGS['operating_bounds'],(n,1)),
        exact_heading_command=np.zeros((n,5)),native_observer_update_count=np.ones(n,dtype=int),
        command_held_after_row=np.array([True,True,False]))
    for key in ('no_truth_or_terrain_read_during_command','native_feedback_boundary_verified',
                'declared_output_boundary_verified','original_native_output_policy_unchanged'):d[key]=np.ones(n,dtype=bool)
    return d


def test_actual_input_clock_and_terminal_hold_are_checked(tmp_path):
    file=tmp_path/'precision.npz';d=precision_fixture();np.savez(file,**d)
    result=r.inspect_precision(file,'N');assert result['rows']==3 and not result['physical_horizon_reached']
    d['exact_previous_applied'][1,4]=.015;np.savez(file,**d)
    with pytest.raises(AssertionError):r.inspect_precision(file,'N')
    d=precision_fixture();d['command_held_after_row'][-1]=True;np.savez(file,**d)
    with pytest.raises(AssertionError):r.inspect_precision(file,'N')


def test_declared_candidate_information_boundaries_are_not_native_claims(tmp_path):
    file=tmp_path/'precision.npz';d=precision_fixture()
    d['native_feedback_boundary_verified'][:]=False
    d['original_native_output_policy_unchanged'][:]=False
    np.savez(file,**d)
    assert r.inspect_precision(file,'C')['rows']==3
    with pytest.raises(AssertionError):r.inspect_precision(file,'P')
    d['no_truth_or_terrain_read_during_command'][:]=False;np.savez(file,**d)
    assert r.inspect_precision(file,'P')['rows']==3
    with pytest.raises(AssertionError):r.inspect_precision(file,'C')


def test_all50_parity_checks_bytes_not_only_numeric_equality(tmp_path):
    a,b=tmp_path/'old.npz',tmp_path/'new.npz'
    d={f'field{k}':np.zeros((3,2),dtype=float) for k in range(50)}
    np.savez(a,**d);np.savez(b,**d)
    assert r.compare_native_I109(b,a)['passed']
    d['field17'][0,0]=-0.;np.savez(b,**d)
    result=r.compare_native_I109(b,a)
    assert not result['passed'] and not result['fields']['field17']
    del d['field17'];np.savez(b,**d)
    with pytest.raises(AssertionError):r.compare_native_I109(b,a)


def test_current_preview_prefix_excludes_only_declared_map_metadata_and_checks_activation_state(tmp_path):
    a,b=tmp_path/'C.npz',tmp_path/'P.npz'
    d=precision_fixture()
    for key in ('exact_observer_generalized','exact_observer_interval_mean','exact_observer_wrench'):
        d[key]=np.zeros((3,6))
    for k in range(50-len(d)):d[f'padding{k}']=np.zeros((3,2))
    preview={key:value.copy() for key,value in d.items()}
    preview['no_truth_or_terrain_read_during_command'][:]=False
    preview['exact_applied'][2,4]=.01
    features=[dict(time_s=k*.005,feature={'reference_generator':{'map_contrast_rad':[0.,0.] if k<2 else [0.,.001]}}) for k in range(3)]
    np.savez(a,**d);np.savez(b,**preview)
    result=r.compare_current_prefix(a,b,features)
    assert result['passed'] and result['field_count']==49 and result['checked_prefix_rows']==2
    assert result['first_nonzero_preview_contrast_s']==.01
    preview['exact_qvel'][2,0]=.001;np.savez(b,**preview)
    assert not r.compare_current_prefix(a,b,features)['passed']
    preview['exact_qvel'][2,0]=0.;preview['exact_applied'][1,4]=.001;np.savez(b,**preview)
    assert not r.compare_current_prefix(a,b,features)['passed']


def test_unactivated_or_censored_prefix_is_not_an_integrity_failure(tmp_path):
    a,b=tmp_path/'C.npz',tmp_path/'P.npz'
    current={f'field{k}':np.zeros((3,2)) for k in range(48)}
    current.update(time_s=np.arange(3)*.005,command_held_after_row=np.array([True,True,False]))
    preview={key:value[:2].copy() for key,value in current.items()}
    preview['command_held_after_row'][-1]=False
    features=[dict(time_s=k*.005,feature={'reference_generator':{'map_contrast_rad':[0.,0.]}}) for k in range(2)]
    np.savez(a,**current);np.savez(b,**preview)
    result=r.compare_current_prefix(a,b,features)
    assert result['passed'] and result['preview_never_activated'] and result['coverage_censored']
    assert result['shorter_terminal_mask_exception'] and result['checked_prefix_rows']==2
    # C may be censored while P later activates; never invent an unavailable state.
    features=[dict(time_s=k*.005,feature={'reference_generator':{'map_contrast_rad':[0.,0.] if k<2 else [0.,.001]}}) for k in range(3)]
    np.savez(a,**preview);np.savez(b,**current)
    result=r.compare_current_prefix(a,b,features)
    assert result['passed'] and result['coverage_censored'] and result['pre_actuation_at_first_contrast_exact']=={}


def test_current_holding_and_gain_guard_accepts_ref_changes_but_rejects_support_change():
    K=np.arange(45.).reshape(5,9)
    controller=SimpleNamespace(_held=dict(loads={'shell_A':1.},gain=K.copy()),
        ordinary={'design':{'K':K.copy()}},params=SimpleNamespace(support_feedforward=.7),
        support_torque=lambda normal,loads:np.array([1.,2.,3.,0.,0.]))
    info=dict(estimate={'normal':[0.,0.,1.]},measurement={'loads_N':{'shell_A':1.}},
        feedback_gain=K.copy(),support_command=.7*np.array([1.,2.,3.,0.,0.]),
        reference_quat=np.array([.99,.01,0.,0.]))
    r.assert_current_feedback(controller,info)
    info['support_command'][1]+=.001
    with pytest.raises(AssertionError):r.assert_current_feedback(controller,info)


def test_declared_map_callable_measures_actual_queries_and_rejects_undeclared_times():
    calls=[];counter=dict(calls=0)
    provider=SimpleNamespace(query_pair=lambda t,lead:calls.append((t,lead)) or {'current_query_time_s':t})
    query=r.declared_ideal_query(provider,counter,lambda:3.)
    assert query(3.,.5)=={'current_query_time_s':3.}
    assert counter['calls']==1 and calls==[(3.,.5)]
    with pytest.raises(AssertionError):query(3.005,.5)
    with pytest.raises(AssertionError):query(3.,1.)
    assert len(calls)==1 and counter['calls']==3


def test_partial_ground_setup_object_is_closed_and_original_error_preserved(tmp_path):
    error=ValueError('fixed ground verification failed')
    class PartialPlant:
        def __init__(self):self.sim=object();raise error
        def close(self):self.sim=None;self.closed=True
    workspace=SimpleNamespace(_current=None)
    with pytest.raises(ValueError) as caught:
        with r.episode_lifecycle(tmp_path) as state:
            state['workspace']=workspace
            r.construct_tracked(PartialPlant,state)
    assert caught.value is error
    assert state['physical'].closed and state['physical'].sim is None
    assert workspace._current is None
    receipt=json.loads((tmp_path/'lifecycle_receipt.json').read_text())
    assert receipt['physical_close_succeeded'] and receipt['first_failure_preserved']


def test_normal_close_releases_trace_and_workspace_references(tmp_path):
    plant=SimpleNamespace(sim=object());plant.close=lambda:setattr(plant,'sim',None)
    workspace=SimpleNamespace(_current=('fixture',plant));trace=SimpleNamespace(sim=plant.sim)
    with r.episode_lifecycle(tmp_path) as state:
        state.update(workspace=workspace,physical=plant,trace=trace)
    assert plant.sim is None and trace.sim is None and workspace._current is None
    assert json.loads((tmp_path/'lifecycle_receipt.json').read_text())['physical_close_succeeded']


def test_cleanup_failure_does_not_replace_first_episode_exception(tmp_path):
    original=ValueError('episode failure')
    class BrokenClose:
        def close(self):raise RuntimeError('cleanup failure')
    with pytest.raises(ValueError) as caught:
        with r.episode_lifecycle(tmp_path) as state:
            state['physical']=BrokenClose();raise original
    assert caught.value is original
    receipt=json.loads((tmp_path/'lifecycle_receipt.json').read_text())
    assert receipt['first_failure_preserved'] and len(receipt['close_errors'])==1
