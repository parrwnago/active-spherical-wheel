"""Prospective I99 prefix isolation and explicitly changed tilt criterion."""
from pathlib import Path
import importlib.util,json
import numpy as np

spec=importlib.util.spec_from_file_location('i99_eval_contract',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_prefix_copies_terminal_hold_and_excludes_late_full_route_peak():
    raw=dict(time_s=np.arange(26601)*.005,command_held_after_row=np.arange(26601)<26600,late_peak=np.r_[np.ones(9001),np.full(17600,1000.)])
    out=m.prefix(raw)
    assert len(out['time_s'])==9001 and not out['command_held_after_row'][-1]
    assert raw['command_held_after_row'][9000] and max(out['late_peak'])==1 and max(raw['late_peak'])==1000


def test_raw_current_native_target_score_uses_analysis_clone_only():
    raw=dict(time_s=np.arange(3)*.005,exact_reference_quat=np.tile([1.,0,0,0],(3,1)),other=np.arange(3.))
    rows=[dict(raw_native_reference_quat=[0.,0,0,1]) for _ in range(3)]
    view=m.raw_native_target_view(raw,rows)
    np.testing.assert_array_equal(raw['exact_reference_quat'],np.tile([1.,0,0,0],(3,1)))
    np.testing.assert_array_equal(view['exact_reference_quat'],np.tile([0.,0,0,1],(3,1)))
    assert not np.shares_memory(view['other'],raw['other'])


def score(tilt=8,peak=.1):
    whole={k:dict(maximum=peak,rms=.01) for k in ['geometric_error_m','timed_error_m','acceleration_50ms_3d_m_s2','total_angular_speed_rad_s']};whole['absolute_tilt_deg']=dict(maximum=tilt,rms=tilt)
    return dict(windows=dict(whole=whole,local=dict(timed_error_m=dict(maximum=peak))),end=dict(timed_error_m=.001),longest_stall_s=1.,commands=dict(own=dict(clipped_any_seconds=0.)))


def test_only_explicit_new_absolute_tilt_limit_changes_original_gate_vector():
    d=json.loads(m.DEFS.read_text());old,new=m.practical_gates(score(),score(11,.01),d)
    changed=[a['name'] for a,b in zip(old,new) if a!=b]
    assert changed==['absolute_tilt']
    a=next(r for r in old if r['name']=='absolute_tilt');b=next(r for r in new if r['name']=='absolute_tilt')
    assert a['limit']==10 and not a['passed'] and b['limit']==15 and b['passed']


def test_original_I95_all_numeric_gap_and_shared_constants_retained():
    d=json.loads(m.DEFS.read_text());prior=json.loads((m.ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json').read_text())
    for k,v in prior['gap'].items():
        if k!='candidate':assert d['gap'][k]==v
    assert d['shared_safety']==prior['shared_safety'] and d['practical_absolute_tilt_cap_deg']==15
