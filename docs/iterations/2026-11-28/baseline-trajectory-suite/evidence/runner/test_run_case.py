"""I91 route selection, reproduction and record-integrity contracts; no physics."""
from pathlib import Path
import importlib.util
import json
import numpy as np
import pytest

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('i91_runner_contract',HERE/'run_case.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def precision(n=5):
    p=dict(time_s=np.arange(n)*.005,exact_qpos=np.zeros((n,10)),exact_qvel=np.zeros((n,9)),
        exact_requested=np.zeros((n,5)),exact_applied=np.zeros((n,5)),exact_previous_applied=np.zeros((n,5)),
        exact_input_bounds=np.tile(m.OPERATING_BOUNDS,(n,1)),exact_heading_command=np.zeros((n,5)),
        no_truth_or_terrain_read_during_command=np.ones(n,bool),native_feedback_boundary_verified=np.ones(n,bool),
        native_observer_update_count=np.ones(n,int),truth_nan_points=np.full((n,3),np.nan))
    while len(p)<79:p['unchanged_'+str(len(p))]=np.zeros(n)
    return p


def save(path,values):
    with path.open('xb') as f:np.savez(f,**values)


def test_nine_cases_keep_original_native_reference_initialization():
    jobs=m.cases();assert len(jobs)==9 and len({j['case_id'] for j in jobs})==9
    assert jobs[0]['case_id']==m.LEAD
    old=json.loads((m.OLD/'protocol/protocol.json').read_text())
    for job in jobs:
        original=next(x for x in old['cases'] if x['case_id']==job['case_id'])
        assert job['policy']=='N'
        for key in ['route_id','policy','phase_rad','yaw_deg','duration_s']:assert job[key]==original[key]
        assert job['expected_rows']==round(job['duration_s']/.005)+1
    assert sum(j['duration_s'] for j in jobs)==669


def test_settings_roundtrip_and_rejects_policy_or_parameter_changes():
    settings=json.loads((HERE/'settings.json').read_text());assert settings==m.SETTINGS
    protocol=dict(iteration='I-91',runner_settings=settings)
    assert m.job_for(protocol,'arc_p030_N')['phase_rad']==.3
    with pytest.raises(ValueError):m.job_for(protocol,'arc_p030_T')
    bad=json.loads(json.dumps(protocol));bad['runner_settings']['operating_bounds'][-1]=.7
    with pytest.raises(ValueError):m.job_for(bad,'arc_p030_N')


def test_nonlead_requires_exact_completed_lead(tmp_path):
    with pytest.raises(ValueError):m.require_baseline(None)
    p=tmp_path/'outcome.json'
    valid=dict(case_id=m.LEAD,baseline_all79_exact=True,post_run_integrity_passed=True,physical_horizon_reached=True)
    p.write_text(json.dumps(valid));assert m.require_baseline(tmp_path)==valid
    for key in ['baseline_all79_exact','post_run_integrity_passed','physical_horizon_reached']:
        bad=dict(valid);bad[key]=False;p.write_text(json.dumps(bad))
        with pytest.raises(ValueError):m.require_baseline(tmp_path)


def test_all79_parity_includes_nan_bytes_and_detects_signed_zero(tmp_path):
    a=precision();b={k:v.copy() for k,v in a.items()}
    p,q=tmp_path/'a.npz',tmp_path/'b.npz';save(p,a);save(q,b)
    assert m.compare_lead(p,q)['baseline_all79_exact']
    b['exact_qpos'][2,0]=-0.;q.unlink();save(q,b)
    r=m.compare_lead(p,q);assert not r['baseline_all79_exact'] and not r['fields']['exact_qpos']


def test_parity_requires_every_field_and_entire_horizon(tmp_path):
    a=precision();b={k:v[:3].copy() for k,v in a.items()}
    p,q=tmp_path/'a.npz',tmp_path/'b.npz';save(p,a);save(q,b)
    assert not m.compare_lead(p,q)['baseline_all79_exact']
    b.pop('unchanged_78');q.unlink();save(q,b)
    with pytest.raises(AssertionError):m.compare_lead(p,q)


def test_scientific_early_stop_is_recordable_separate_from_integrity(tmp_path):
    p=tmp_path/'p.npz';save(p,precision())
    job=m.job_for(dict(iteration='I-91',runner_settings=m.SETTINGS),'straight_p090_N')
    result=m.inspect_precision(p,job)
    assert result['rows']==5 and result['end_s']==.02 and not result['physical_horizon_reached']


@pytest.mark.parametrize('mutation',['bounds','heading','truth_guard','observer_count','previous_input','clock'])
def test_precision_rejects_baseline_boundary_or_clock_mutations(tmp_path,mutation):
    p=precision()
    if mutation=='bounds':p['exact_input_bounds'][2,3]=.3
    elif mutation=='heading':p['exact_heading_command'][2,0]=.001
    elif mutation=='truth_guard':p['no_truth_or_terrain_read_during_command'][2]=False
    elif mutation=='observer_count':p['native_observer_update_count'][2]=2
    elif mutation=='previous_input':p['exact_previous_applied'][2,0]=.1
    elif mutation=='clock':p['time_s'][2]+=.005
    path=tmp_path/'p.npz';save(path,p)
    with pytest.raises(AssertionError):m.inspect_precision(path,m.cases()[1])


def test_final_console_receipt_serializes_numpy_completion_without_losing_types(capsys):
    # This is the real final-console function, after physical records are saved.
    for complete in (np.bool_(True),np.bool_(False)):
        m.print_receipt(dict(case='eight_m100_N',physical_horizon_reached=complete,
            rows=np.int64(26601),actual_end_s=np.float64(133.),physical_failure=None,
            baseline_all79_exact=np.bool_(True)))
        value=json.loads(capsys.readouterr().out)
        assert value==dict(case='eight_m100_N',physical_horizon_reached=bool(complete),
            rows=26601,actual_end_s=133.,physical_failure=None,baseline_all79_exact=True)
        assert type(value['physical_horizon_reached']) is bool and type(value['rows']) is int
