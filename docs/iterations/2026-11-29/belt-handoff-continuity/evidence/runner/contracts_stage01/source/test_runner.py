"""I108 meaningful harness scope/timing checks, no dynamics."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import sys
import numpy as np
import pytest

P=Path(__file__).resolve().parent/'run_case.py';spec=importlib.util.spec_from_file_location('_i108_test_runner',P);r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


def test_exact_pair_retains_full_original_route_and_capture():
    assert [(j['route'],j['variant']) for j in r.JOBS]==[('straight','N'),('straight','S')]
    assert all(j['physical_stop_s']==j['nominal_stop_s']==45 for j in r.JOBS)
    assert all(j['capture_s']==[20.,24.] for j in r.JOBS)
    assert r.SETTINGS['enable_control_index']==4000 and r.SETTINGS['enable_time_s']==20.
    assert r.SETTINGS['no_restoration_before_terminal']
    assert r.SETTINGS['belt_B_slew_m_s2']==3. and r.SETTINGS['alpha_transition_s']==.12


def test_unknown_or_combined_job_rejected():
    with pytest.raises(ValueError):r.job_for('eight_p090_GR')


def test_workspace_repeat_access_is_not_a_replacement_plant():
    state={};plant=object()
    assert r.bind_physical(state,plant)
    assert not r.bind_physical(state,plant)
    with pytest.raises(AssertionError):r.bind_physical(state,object())


def test_candidate_requires_exact_native_proof(tmp_path):
    import json
    proto=tmp_path/'protocol.json';proto.write_text('{}')
    job=r.job_for('straight_m100_S');native=tmp_path/'native';native.mkdir()
    proof=dict(job_id=job['native_job'],native_all79_exact=True,integrity_passed=True,physical_horizon_reached=True,protocol_sha256=r.sha(proto))
    (native/'outcome.json').write_text(json.dumps(proof));r.require_native(native,job,proto)
    proof['native_all79_exact']=False;(native/'outcome.json').write_text(json.dumps(proof))
    with pytest.raises(ValueError):r.require_native(native,job,proto)


def test_prefix_mask_and_changed_field_detection(tmp_path,monkeypatch):
    old={f'field{i}':np.arange(7,dtype=float) for i in range(77)}
    old.update(time_s=np.arange(7)*.005,command_held_after_row=np.array([True]*6+[False]))
    new={k:v[:4].copy() for k,v in old.items()};new['command_held_after_row'][-1]=False
    a,b=tmp_path/'old.npz',tmp_path/'new.npz';np.savez(a,**old);np.savez(b,**new)
    monkeypatch.setattr(r,'baseline_path',lambda case:a)
    job=dict(case_id='fixture',job_id='fixture',physical_stop_s=.015,nominal_stop_s=.03)
    assert r.compare_native(b,job)['passed']
    new['field3'][1]+=1;np.savez(b,**new);assert not r.compare_native(b,job)['passed']


def test_guard_error_reconstruction_matches_native_rotating_frame():
    # Native Plant.error's differentiator is mocked at its boundary, testing the
    # heading-relative translational and rolling shaft bookkeeping independently.
    q=np.array([0,0,0,np.sqrt(.5),0,0,np.sqrt(.5),0,0,0.])
    plant=SimpleNamespace(data=SimpleNamespace(qpos=q),error=lambda target,vel:np.arange(18,dtype=float))
    c=SimpleNamespace(plant=plant,params=SimpleNamespace(shaft_error='rolling',heading_actuation='shells'),radius=.12,_yaw_error=None)
    ref=q.copy();info=dict(estimate=dict(normal=np.array([0.,0.,1.])),reference_qpos=ref,reference_quat=np.array([1.,0,0,0]),feedback_reference_qvel=np.zeros(9))
    e=r.native_structure_error(c,info)
    np.testing.assert_allclose(e[:2],[1.,0.],atol=1e-12);np.testing.assert_allclose(e[9:11],[10.,-9.],atol=1e-12)
    assert abs(e[6]-(e[0]/.12-e[4]))<1e-12;np.testing.assert_array_equal(e[7:9],[0.,0.])


def test_candidate_prefix_includes_pre_actuation_state_and_detects_early_change(tmp_path,monkeypatch):
    monkeypatch.setitem(r.SETTINGS,'enable_control_index',2)
    monkeypatch.setitem(r.SETTINGS,'enable_time_s',.01)
    native=dict(time_s=np.arange(7)*.005,
        exact_applied=np.zeros((7,5)),exact_previous_applied=np.zeros((7,5)),
        exact_qpos=np.zeros((7,10)),exact_qvel=np.zeros((7,9)),
        exact_observer_wrench=np.zeros((7,6)),exact_observer_generalized=np.zeros((7,9)),
        exact_observer_interval_mean=np.zeros((7,9)))
    while len(native)<79:native['fixture'+str(len(native))]=np.zeros(7)
    candidate={k:v.copy() for k,v in native.items()}
    candidate['exact_applied'][2:,4]=.015
    candidate['exact_qpos'][3:,0]=.001
    a,b=tmp_path/'native.npz',tmp_path/'candidate.npz'
    np.savez(a,**native);np.savez(b,**candidate)
    proof=r.compare_candidate_prefix(a,b)
    assert proof['passed'] and proof['all79_prefix_rows']==2
    assert proof['first_applied_change_s']==.01 and proof['first_qpos_change_s']==.015
    candidate['exact_qvel'][2,0]=.001;np.savez(b,**candidate)
    assert not r.compare_candidate_prefix(a,b)['passed']
    candidate['exact_qvel'][2,0]=0;candidate['fixture8'][0]=1;np.savez(b,**candidate)
    assert not r.compare_candidate_prefix(a,b)['passed']
