"""Selected I90 timing, input-boundary and private-model contracts."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

SPEC = importlib.util.spec_from_file_location('i90_prediction_contract_subject', Path(__file__).with_name('run_predictions.py'))
subject = importlib.util.module_from_spec(SPEC); SPEC.loader.exec_module(subject)


def test_anchor_grid_selects46_starts_and_excludes_endpoint():
    t = np.arange(21400)*.005-2.4e-11
    ids = subject.anchor_indices(t)
    np.testing.assert_array_equal(ids, np.arange(21104, 21150))
    assert t[ids[-1]] < 105.75 and abs(t[ids[-1]]+.005-105.75) < 1e-8


def test_missing_or_nonfinite_anchor_clock_is_rejected():
    t = np.arange(21400)*.005
    with pytest.raises(ValueError): subject.anchor_indices(np.delete(t, 21110))
    t[2] = np.nan
    with pytest.raises(ValueError): subject.anchor_indices(t)


def test_loader_uses_only_start_rows_and_estimated_friction(tmp_path):
    t = np.arange(21400)*.005
    n = len(t); values = dict(time_s=t)
    for name, columns in [('exact_qpos', 10), ('exact_qvel', 9), ('exact_previous_applied', 5),
            ('exact_applied', 5), ('exact_estimated_normal', 3), ('exact_estimated_contact_point_m', 3),
            ('exact_estimated_support_loads_N', 4)]:
        values[name] = np.zeros((n, columns))
    values['exact_qpos'][:, 0] = np.arange(n)
    values['truth_contact_point'] = np.full((n, 3), np.nan)
    p=tmp_path/'precision.npz'; r=tmp_path/'rollout.npz'
    np.savez(p, **values); np.savez(r, time_s=t, estimated_friction=np.full(n,.61), ground_friction=np.full(n,999.))
    data=subject.load_start_inputs(p,r)
    np.testing.assert_array_equal(data['exact_qpos'][:,0], np.arange(21104,21150))
    np.testing.assert_array_equal(data['estimated_friction'],np.full(46,.61))
    assert 'truth_contact_point' not in data and 'ground_friction' not in data


def serialized_clock_fixture(tmp_path, shift_rows=0):
    t=np.arange(21400)*.005-2.4e-11
    n=len(t); values=dict(time_s=t)
    for name,columns in [('exact_qpos',10),('exact_qvel',9),('exact_previous_applied',5),
            ('exact_applied',5),('exact_estimated_normal',3),('exact_estimated_contact_point_m',3),
            ('exact_estimated_support_loads_N',4)]:values[name]=np.zeros((n,columns))
    p=tmp_path/'precision.npz';r=tmp_path/'rollout.npz'
    np.savez(p,**values)
    np.savez(r,time_s=(t+shift_rows*.005).astype(np.float32),estimated_friction=np.full(n,.7,dtype=np.float32))
    return p,r


def test_loader_accepts_exact_saved_float32_clock_serialization(tmp_path):
    p,r=serialized_clock_fixture(tmp_path)
    data=subject.load_start_inputs(p,r)
    assert data['clock_alignment']['same_index_serialization_identity']
    assert data['clock_alignment']['rollout_time_dtype']=='float32'
    assert 0<data['clock_alignment']['max_clock_quantization_difference_s']<4e-6


def test_loader_rejects_a_shifted_float32_current_estimate_clock(tmp_path):
    p,r=serialized_clock_fixture(tmp_path,shift_rows=1)
    with pytest.raises(AssertionError,match='serialized clock differs'):
        subject.load_start_inputs(p,r)


def test_current_held_command_not_previous_drives_transition(monkeypatch):
    class Spy:
        def update(self,q,v,normal,point,load,friction,command):
            self._known_input=command.copy(); self._plane_point=point.copy(); self.normal=normal.copy()
            self.fit=command.copy(); return dict(load_fit_within_tolerance=False)
        def transition(self,q,v,command,horizon):
            self.command=command.copy(); self.horizon=horizon
            return q.copy(),v+command[0]
    monkeypatch.setattr(subject,'model_fingerprint',lambda model:'unchanged')
    wrapper=SimpleNamespace(model=object(),last_input=np.zeros(5)); spy=Spy()
    row=dict(qpos=np.r_[np.zeros(3),1.,np.zeros(6)],qvel=np.zeros(9),normal=np.array([0.,0.,1.]),
        point=np.zeros(3),load_N=18.,friction=.7,previous_applied=np.array([.1,.2,.3,0.,0.]),
        held_command=np.array([.4,.5,.6,0.,0.]))
    q,v,fit=subject.one_prediction(wrapper,spy,row)
    np.testing.assert_array_equal(spy.fit,row['previous_applied'])
    np.testing.assert_array_equal(spy.command,row['held_command'])
    np.testing.assert_array_equal(v,np.full(9,.4))
    assert spy.horizon==.005 and not fit['load_fit_within_tolerance']


@pytest.fixture(scope='module')
def private_pair(): return subject.make_predictor()


def test_actual_runtime_model_installs_clipped_patches_and_private_contacts(private_pair):
    wrapper,predictor,setup=private_pair
    assert setup['source_contact_disabled'] and setup['private_contact_enabled']
    assert setup['floor_mocap_id']>=0 and setup['clipped_callback_matches_expected']
    for name in subject.PROXIES:
        assert setup['geometry'][name]['source_contype']==1
        assert setup['geometry'][name]['private_contype']==1
    assert setup['geometry']['floor']['source_user'][0]==1


def test_actual_prediction_retains_nominal_drift_without_mutating_source(private_pair):
    wrapper,predictor,setup=private_pair
    # A synthetic airborne state forces nonzero gravity drift. No saved outcome
    # is loaded, and theplane fit cannot invent support beyond its3mm bound.
    q=np.r_[0.,0.,.5,1.,0.,0.,0.,.3,0.,0.]; v=np.zeros(9)
    row=dict(qpos=q,qvel=v,normal=np.array([0.,0.,1.]),point=np.array([0.,0.,0.]),
        load_N=0.,friction=.7,previous_applied=np.zeros(5),held_command=np.zeros(5))
    before=subject.model_fingerprint(wrapper.model)
    qnext,vnext,fit=subject.one_prediction(wrapper,predictor,row)
    assert np.isfinite(qnext).all() and np.isfinite(vnext).all()
    assert vnext[2]<-.04 and qnext[2]<q[2]
    assert subject.model_fingerprint(wrapper.model)==before==setup['source_fingerprint']
    np.testing.assert_array_equal(v,np.zeros(9))


def test_private_plane_fit_reports_unreachable_load_without_fabricating_force(private_pair):
    wrapper,predictor,setup=private_pair
    q=np.r_[0.,0.,.5,1.,0.,0.,0.,.3,0.,0.]
    fit=predictor.update(q,np.zeros(9),np.array([0.,0.,1.]),np.zeros(3),1000.,friction=.7,command=np.zeros(5))
    assert not fit['load_fit_within_tolerance'] and abs(fit['normal_load_residual_N'])>999.
    assert abs(fit['plane_offset_m'])<=.003
