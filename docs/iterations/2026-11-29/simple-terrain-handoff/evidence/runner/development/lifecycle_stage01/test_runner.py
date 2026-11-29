"""I109 useful boundary/recording contracts; no simulator is constructed."""
from pathlib import Path
import importlib.util
import json
import sys
from types import SimpleNamespace
import numpy as np
import pytest

P=Path(__file__).resolve().parent/'run_case.py'
spec=importlib.util.spec_from_file_location('_i109_runner_contracts',P)
r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


def test_six_new_fixtures_share_route_clock_and_capture():
    assert len(r.JOBS)==6 and len({x['job_id'] for x in r.JOBS})==6
    assert {(x['terrain_id'],x['variant']) for x in r.JOBS}=={
        (terrain,variant) for terrain in ('flat','ramp','bank') for variant in ('N','S0')}
    assert all(x['physical_stop_s']==32.5 and x['capture_s']==[0.,32.5] for x in r.JOBS)
    assert all(x['phase_rad']==-1. and x['yaw_deg']==0. for x in r.JOBS)
    assert r.SETTINGS['planned_stop_s']==22.5 and r.SETTINGS['goal_hold_s']==10.
    assert not r.SETTINGS['old_Mars_parity_claim']
    assert r.SETTINGS['parameters']==r.old.i91.SETTINGS['original_parameters']


def test_unknown_or_old_Mars_job_rejected():
    with pytest.raises(ValueError):r.job_for('straight_m100_N')
    with pytest.raises(ValueError):r.job_for('flat_S')


def test_valid_scientific_fall_can_be_paired_but_invalid_record_cannot(tmp_path):
    protocol=tmp_path/'protocol.json';protocol.write_text('{}')
    native=tmp_path/'ramp_N';native.mkdir()
    proof=dict(job_id='ramp_N',variant='N',recording_saved=True,integrity_passed=True,
        physical_horizon_reached=False,physical_failure='tilt exceeded70degrees',
        protocol_sha256=r.sha(protocol))
    file=native/'outcome.json';file.write_text(json.dumps(proof))
    assert r.require_native(native,r.job_for('ramp_S0'),protocol)==proof
    with pytest.raises(ValueError):r.require_native(native,r.job_for('bank_S0'),protocol)
    proof['integrity_passed']=False;file.write_text(json.dumps(proof))
    with pytest.raises(ValueError):r.require_native(native,r.job_for('ramp_S0'),protocol)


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
                'declared_output_boundary_verified'):d[key]=np.ones(n,dtype=bool)
    return d


def test_actual_input_clock_and_terminal_hold_are_checked(tmp_path):
    file=tmp_path/'precision.npz';d=precision_fixture();np.savez(file,**d)
    result=r.inspect_precision(file);assert result['rows']==3 and not result['physical_horizon_reached']
    d['exact_previous_applied'][1,4]=.015;np.savez(file,**d)
    with pytest.raises(AssertionError):r.inspect_precision(file)
    d=precision_fixture();d['command_held_after_row'][-1]=True;np.savez(file,**d)
    with pytest.raises(AssertionError):r.inspect_precision(file)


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
