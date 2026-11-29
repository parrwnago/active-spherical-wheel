"""I108 stateful output bounds, handoff and actual-input ledger contracts."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util
import json
import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('i108_feature_test', HERE/'adapter.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
CFG = json.loads((HERE/'settings.json').read_text())


def target(value=.02, axis=1.):
    return dict(name='belt_B', target_surface_speed_m_s=value, predicted_control_axis_norm=axis)


def update(p, i, native=.56, previous=0., fraction=1., weight=0., preview=None):
    return p.update(i*.005, native, previous, .6, fraction, weight,
                    target() if preview is None else preview)


def test_enable_boundary_native_exact_then_zero_alpha_first_row():
    p = m.policy.BeltHandoff(CFG)
    d = update(p, 3999, native=-.0, previous=.4)
    assert not d['enabled'] and d['used_B'] == -.0 and np.signbit(d['used_B'])
    d = update(p, 4000, previous=.1)
    assert d['enabled'] and d['first_enabled_row'] and d['alpha_after'] == 0.
    assert d['desired_B'] == .02 and d['used_B'] == .085
    d = update(p, 4001, previous=d['used_B'])
    assert not d['first_enabled_row'] and d['alpha_after'] == pytest.approx(.005/.12)


def test_alpha_survives_support_chatter_and_tracks_continuous_fraction():
    p = m.policy.BeltHandoff(CFG)
    last = 0.
    alphas = []
    for i, fraction in enumerate([0., 1., 1., 0., 1., .025, 0.], start=4000):
        d = update(p, i, previous=last, fraction=fraction)
        alphas.append(d['alpha_after']);last=d['used_B']
        assert abs(d['alpha_after']-d['alpha_before']) <= .005/.12+1e-15
    assert alphas[2] > alphas[1] > 0.
    assert alphas[3] > 0.  # no reset when belt support disappears
    assert alphas[5] > alphas[4]  # partial-load target is0.5, not a binary switch


def test_total_speed_slew_uses_actual_previous_not_internal_previous_request():
    p = m.policy.BeltHandoff(CFG)
    d = update(p,4000,previous=0.,weight=1.,preview=target(.6))
    assert d['used_B'] == .015
    d = update(p,4001,previous=-.2,weight=1.,preview=target(.6))
    assert d['used_B'] == -.185  # caller's actual last input overrides prior request


def test_reverse_and_geometry_withdrawal_release_are_bounded_until_zero():
    p = m.policy.BeltHandoff(CFG)
    last = .3
    p.update(20., .6, last, .6, 0., 1., target(.6))
    # The next physically supplied input is+.3; do not use an invented request history.
    for i in range(4001,4025):
        d = update(p,i,native=0.,previous=last,fraction=0.,weight=0.,preview=target(.6))
        assert d['matching_B'] == 0. and abs(d['used_B']-last) <= .015+1e-15
        assert 0. <= d['used_B'] <= last
        last=d['used_B']
    assert last == 0.
    d = update(p,4025,native=-.6,previous=0.,fraction=0.,weight=1.,preview=target(-.6))
    assert d['used_B'] == -.015


def test_missing_or_degenerate_target_falls_back_to_native_desired_with_slew():
    p = m.policy.BeltHandoff(CFG)
    d = p.update(20., .56, .1, .6, 1., 0., None)
    assert d['fallback_reason']=='absent_preview_target' and d['desired_B']==.56
    assert d['used_B'] == .115 and d['alpha_after']==0.
    d = update(p,4001,previous=.115,preview=target(.01,axis=.0001))
    assert d['fallback_reason']=='degenerate_preview_axis'
    assert d['alpha_after'] > 0. and d['desired_B']==.56
    assert d['used_B']==.13


def test_rejects_invalid_target_clock_or_duplicate_update():
    for preview in [target(float('nan')), target(.7), target(.1,axis=-1.)]:
        with pytest.raises(ValueError):update(m.policy.BeltHandoff(CFG),4000,preview=preview)
    with pytest.raises(ValueError,match='fixed control grid'):
        m.policy.BeltHandoff(CFG).update(20.001,0.,0.,.6,0.,0.,target())
    p=m.policy.BeltHandoff(CFG);update(p,4000)
    with pytest.raises(ValueError,match='adjacent'):update(p,4000)


def test_bounded_intersection_respects_operating_cap_at_both_signs():
    for sign in [-1.,1.]:
        p=m.policy.BeltHandoff(CFG)
        d=update(p,4000,native=sign*.6,previous=sign*.599,fraction=0.,weight=1.,preview=target(sign*.6))
        assert d['used_B']==sign*.6
        assert abs(d['used_B'])<=.6 and abs(d['used_B']-sign*.599)<=.015


def controller(time=20., previous=.1, load=18., preview=None):
    return SimpleNamespace(plant=SimpleNamespace(data=SimpleNamespace(time=time),
        bounds=np.array([1.5,.6,.6,.6,.6]),last_input=np.array([.2,-.3,.4,.05,previous])),
        _sync=dict(targets=[target()] if preview is None else preview))


def info(native_requested=None, load=18.):
    requested=np.array([2.,-.2,.4,.03,.85]) if native_requested is None else np.array(native_requested,float)
    applied=np.clip(requested,[-1.5,-.6,-.6,-.6,-.6],[1.5,.6,.6,.6,.6])
    d={key:np.zeros((5,18)) if key=='feedback_gain' else np.zeros(18) if key=='error' else
       np.zeros(10) if key=='reference_qpos' else np.zeros(9) if key in ['reference_qvel','feedback_reference_qvel'] else
       np.array([1.,0.,0.,0.]) if key=='reference_quat' else np.zeros(5) for key in m.PRESERVED}
    d['lqr_command']=requested.copy()
    d.update(requested=requested,clipping_command_delta=applied-requested,
        measurement=dict(loads_N=dict(shell_A=0.,shell_B=18.-load,belt_A=0.,belt_B=load)))
    return applied,d


def test_adapter_preserves_native_joint_clipping_and_all_raw_consumers():
    c=controller();a=m.FeatureAdapter(c);applied,d=info();saved={k:v.copy() for k,v in d.items() if isinstance(v,np.ndarray)}
    used,out,row=a.finish(applied,d);a.validate(out,np.zeros(2),np.zeros(2),row)
    np.testing.assert_array_equal(used[:4],applied[:4]);np.testing.assert_array_equal(out['requested'][:4],saved['requested'][:4])
    assert row['native_requested'][4]==.85 and row['native_applied'][4]==.6
    assert row['used_applied'][4]==.085 and row['used_requested'][4]==.085
    assert out['clipping_command_delta'][0]==-.5 and out['clipping_command_delta'][4]==0.
    for k in m.PRESERVED:np.testing.assert_array_equal(out[k],saved[k])
    assert row['additional_model_or_truth_queries']==row['additional_observer_calls']==row['additional_preview_calls']==0


def test_adapter_before_enable_is_byte_exact_and_rejects_duplicate_target():
    c=controller(time=19.995);a=m.FeatureAdapter(c);applied,d=info(native_requested=[-0.,-.2,.4,.03,-0.])
    before={key:np.asarray(d[key]).tobytes() for key in ['requested','clipping_command_delta']}
    used,out,row=a.finish(applied,d);a.validate(out,np.zeros(2),np.zeros(2),row)
    assert used.tobytes()==applied.tobytes()
    for key in before:assert np.asarray(out[key]).tobytes()==before[key]
    c=controller(preview=[target(),target()]);a=m.FeatureAdapter(c);applied,d=info()
    with pytest.raises(ValueError,match='Duplicate'):a.finish(applied,d)


def test_real_valued_delta_ledger_tolerates_roundoff_but_actual_clip_is_exact():
    c=controller(previous=.03,preview=[target(0.)]);a=m.FeatureAdapter(c)
    applied,d=info(native_requested=[.2,-.2,.4,.03,.5604884449986277])
    # Recorded delta/readdition ledgers need not reproduce a native blend's
    # operation order bit for bit. This one-ULP fixture exercises that scope.
    d['requested'][4]=np.nextafter(d['requested'][4],np.inf)
    applied=np.clip(d['requested'],-c.plant.bounds,c.plant.bounds)
    d['clipping_command_delta']=applied-d['requested']
    used,out,row=a.finish(applied,d)
    assert used[4]==.015
    reconstructed=row['native_requested']+row['handoff_command_delta']
    assert reconstructed[4] != out['requested'][4]
    assert row['native_requested'][4] != out['lqr_command'][4]
    np.testing.assert_array_equal(row['native_applied'],np.clip(row['native_requested'],-c.plant.bounds,c.plant.bounds))
    a.validate(out,np.zeros(2),np.zeros(2),row)
