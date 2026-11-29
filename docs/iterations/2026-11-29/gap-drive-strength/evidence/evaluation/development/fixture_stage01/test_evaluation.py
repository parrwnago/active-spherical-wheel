"""Prephysics I97 ledger and prospective-definition contracts."""
from pathlib import Path
import importlib.util,json
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('i97_primary_contract',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def ledger(enabled=True):
    n=4;zero=np.zeros((n,5));native=np.tile([.1,-.02,.03,0,0],(n,1));extra=np.tile([.02,.01,0,0,0],(n,1)) if enabled else zero.copy()
    sync=np.tile([0,0,0,.01,0],(n,1));q=np.tile([1.,0,0,0],(n,1))
    raw=dict(time_s=np.arange(n)*.005,exact_equilibrium_command=zero.copy(),exact_rolling_feedforward=zero.copy(),exact_support_command=zero.copy(),exact_lqr_command=native.copy(),exact_transition_command_delta=sync.copy(),exact_heading_command=zero.copy(),exact_fade_command_delta=zero.copy(),exact_requested=native+extra+sync,exact_clipping_command_delta=zero.copy(),exact_applied=native+extra+sync,exact_reference_quat=q)
    rows=[dict(variant='E' if enabled else 'N',feature=dict(extra_presync_command=extra[i],native_presync_command=native[i],used_presync_command=native[i]+extra[i]),raw_native_reference_quat=q[i]) for i in range(n)]
    return raw,rows


def test_extra_has_its_own_command_component():
    raw,rows=ledger();result=m.audit_extra(raw,rows)
    assert result['extra_command_rows']==4 and result['command_closure_max_abs']==0
    # Hiding the extra in native LQR must fail the declared native ledger.
    raw['exact_lqr_command']+=np.asarray([r['feature']['extra_presync_command'] for r in rows])
    with pytest.raises(AssertionError):m.audit_extra(raw,rows)


def test_no_extra_for_native_and_no_belt_override():
    raw,rows=ledger(False);assert m.audit_extra(raw,rows)['extra_command_rows']==0
    raw,rows=ledger();rows[0]['feature']['extra_presync_command'][3]=.001
    with pytest.raises(AssertionError):m.audit_extra(raw,rows)


def test_original_I95_gap_numeric_gates_remain_unchanged():
    old=json.loads((m.ROOT/'results/gap_recovery_and_reference_20261128/evaluation/definitions.json').read_text())
    new=json.loads(m.DEFS.read_text())
    for key,value in old['gap'].items():
        if key!='candidate':assert new['gap'][key]==value,key
    assert new['shared_safety']==old['shared_safety']
    assert new['gap']['candidate']=='eight_p090_E'


def test_full_followup_and_acceleration_endpoint_contract():
    t=np.arange(9001)*.005;m1=m.mask(t,40,45);used=m1.copy();used[:10]=False;used[10:] &= m1[:-10]
    assert len(np.flatnonzero(m1))==1001 and t[np.flatnonzero(used)[0]]==40.05 and t[np.flatnonzero(used)[-1]]==45
    defs=json.loads(m.DEFS.read_text());assert defs['gap']['followup_window_s']==[40,45]
