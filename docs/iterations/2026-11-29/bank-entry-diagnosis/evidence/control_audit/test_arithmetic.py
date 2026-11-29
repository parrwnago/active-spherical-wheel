"""Meaningful independent synthetic frame/filter/ledger contracts, not physics."""
import importlib.util
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('i110_control_math',HERE/'arithmetic.py');a=importlib.util.module_from_spec(s);s.loader.exec_module(a)


def test_rim_slows_entire_normal_and_hold_only_removes_axial_innovation():
    previous=np.array([0.,0.,1.]);raw=a.unit([.1,.2,1.]);axis=np.array([1.,0.,0.])
    fast,_=a.normal_step(previous,raw,axis,False,False,True)
    slow,mixed=a.normal_step(previous,raw,axis,True,False,True)
    held,held_mixed=a.normal_step(previous,raw,axis,True,True,True)
    assert slow[1]<fast[1] and slow[0]<fast[0]
    assert held_mixed[0]==0. and held_mixed[1]==mixed[1]
    np.testing.assert_allclose(np.linalg.norm(held),1.,atol=1e-15)


def test_intrinsic_recovers_one_sphere_normal_with_tangential_force():
    normal=a.unit([.2,-.1,1.]);force=20*normal+np.cross(normal,[1.,2.,3.]);moment=-.12*np.cross(normal,force)
    np.testing.assert_allclose(a.intrinsic(force,moment,.12),normal,atol=1e-14,rtol=0)


def test_world_lean_and_angular_rate_frames_are_consistent():
    q=a.rotvec_quat([-.2,0.,0.]);r=a.rotation(q);up=r[:,2]
    assert np.arctan2(up[1],up[2])>0.
    omega_body=np.array([.3,.4,.5]);omega_world=r@omega_body
    np.testing.assert_allclose(np.cross(omega_world,up),r@np.cross(omega_body,[0.,0.,1.]),atol=1e-15)


def test_six_lqr_blocks_close_all_five_command_channels():
    k=np.arange(90,dtype=float).reshape(5,18)/90.;error=np.linspace(-.2,.3,18)
    terms=a.lqr_blocks(k,error)
    np.testing.assert_allclose(sum(terms.values()),-k@error,atol=1e-14,rtol=0)
    assert len(terms)==6 and all(x.shape==(5,) for x in terms.values())


def test_preview_target_recoverable_only_when_its_weight_is_active():
    pre=np.array([.1,.2,.3,.04,.05]);target=np.array([0.,0.,0.,-.2,.1]);weights=np.array([0.,0.,0.,.35,1.])
    delta=(1-weights)*pre+weights*target-pre
    result=a.preview_targets(pre,delta,weights)
    assert np.isnan(result[:3]).all()
    np.testing.assert_allclose(result[3:],target[3:],atol=1e-15)


def test_dwell_requires_eleven_states_and_labels_left_censoring():
    time=np.arange(12)*.005+5.;signal=np.ones(12)*.003
    d=a.first_dwell(time,signal,.002)
    assert d['entry_s']==5. and d['confirmation_s']==5.05 and d['left_censored_at_focus_start']
    signal[9]=0.;d=a.first_dwell(time,signal,.002)
    assert not d['observed']
