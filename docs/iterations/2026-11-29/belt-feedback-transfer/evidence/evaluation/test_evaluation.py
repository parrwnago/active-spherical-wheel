"""I100 prephysics causal mask-ledger contracts."""
from pathlib import Path
import importlib.util
import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('i100_eval_contract',Path(__file__).with_name('evaluate.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def fixture():
    t=np.array([20.585,20.590,20.995,21.]);n=len(t);zero=np.zeros((n,5));lqr=np.tile([.01,.02,.03,.04,.05],(n,1));delta=zero.copy();delta[1:3,4]=-.05
    raw=dict(time_s=t,exact_equilibrium_command=zero.copy(),exact_rolling_feedforward=zero.copy(),exact_support_command=zero.copy(),exact_lqr_command=lqr,exact_transition_command_delta=zero.copy(),exact_heading_command=zero.copy(),exact_fade_command_delta=zero.copy(),exact_clipping_command_delta=zero.copy(),exact_requested=lqr+delta,exact_applied=lqr+delta)
    rows=[dict(feature=dict(feedback_mask_delta=delta[i],native_presync_command=lqr[i],used_presync_command=lqr[i]+delta[i]),candidate_declared_boundary_verified=True,native_original_boundary_verified=True) for i in range(n)]
    return raw,rows


def test_exact_mask_and_live_native_ledger_close():
    p,rows=fixture();a=m.audit_feedback_mask(p,rows,'Z');assert a['active_rows']==2 and a['command_closure_max_abs']==0
    # Replacing native LQR with the masked command would lose provenance.
    p['exact_lqr_command']=p['exact_requested'].copy()
    with pytest.raises(AssertionError):m.audit_feedback_mask(p,rows,'Z')


def test_other_channel_mask_rejected_and_windows_frozen():
    p,rows=fixture();rows[1]['feature']['feedback_mask_delta'][0]=.01
    with pytest.raises(AssertionError):m.audit_feedback_mask(p,rows,'Z')
    assert m.DEFS['intervention_half_open_s']==[20.590,21.000]
    assert m.DEFS['windows']['before']==[20.430,20.585] and m.DEFS['windows']['final']==[43,45]
