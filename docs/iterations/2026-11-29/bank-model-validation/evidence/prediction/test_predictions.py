"""I112 selected data-boundary/trajectory contracts; no dynamics integration."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util,sys
import numpy as np
import pytest
s=importlib.util.spec_from_file_location('_i112_prediction_contract_subject',Path(__file__).with_name('run_predictions.py'));r=importlib.util.module_from_spec(s);sys.modules[s.name]=r;s.loader.exec_module(r)

def test_dense_and_long_grid_include_both_boundaries_and_full_terminal_horizon():
 t=np.arange(6501)*.005-1e-12;ids=r.anchor_indices(t)
 np.testing.assert_array_equal(ids,np.arange(1000,3801))
 assert len(ids)==2801 and len(ids[::10])==281 and ids[::10][-1]+100==3900
 with pytest.raises(ValueError):r.anchor_indices(t[:3900])
 with pytest.raises(ValueError):r.anchor_indices(np.delete(t,2000))

def inputs(tmp_path,clock_shift=0,unheld=False):
 t=np.arange(6501)*.005-1e-12;n=len(t);d=dict(time_s=t)
 for key,k in zip(r.FIELDS,(10,9,5,3,3,4)):d[key]=np.zeros((n,k))
 d['exact_qpos'][:,3]=1.;d['exact_qpos'][:,0]=np.arange(n)*.00001
 u=np.zeros((n,5));u[:,0]=np.arange(n)*.00001
 d.update(exact_applied=u,exact_previous_applied=np.vstack([np.zeros((1,5)),u[:-1]]),command_held_after_row=np.arange(n)<n-1,truth_contact=np.full((n,3),np.nan))
 if unheld:d['command_held_after_row'][3800]=False
 p,q=tmp_path/'precision.npz',tmp_path/'rollout.npz';np.savez(p,**d);np.savez(q,time_s=(t+clock_shift*.005).astype(np.float32),estimated_friction=np.full(n,.7),ground_friction=np.full(n,999.))
 return p,q

def test_start_allowlist_and_all100_inputs_are_preserved_without_future_state_or_truth(tmp_path):
 p,q=inputs(tmp_path);a=r.load_start_inputs(p,q)
 assert set(a['starts'])==set(r.FIELDS) and 'truth_contact' not in a['starts']
 np.testing.assert_array_equal(a['starts']['exact_qpos'][:,0],np.arange(1000,3801)*.00001)
 assert a['known_commands'][1000,0] != a['known_commands'][1099,0]
 assert a['actual_held_input_proof']['actual_previous_chain_exact']
 np.testing.assert_array_equal(a['estimated_friction'],np.full(2801,.7))

def test_serialized_clock_shift_and_unheld_horizon_input_are_rejected(tmp_path):
 p,q=inputs(tmp_path,clock_shift=1)
 with pytest.raises(AssertionError,match='clock'):r.load_start_inputs(p,q)
 p,q=inputs(tmp_path,unheld=True)
 with pytest.raises(AssertionError,match='holds'):r.load_start_inputs(p,q)

class Spy:
 def __init__(self,fail_at=None,fail_fit=False):self.updates=0;self.seen=[];self.fail_at=fail_at;self.fail_fit=fail_fit
 def update(self,q,v,normal,point,load,friction,command):
  self.updates+=1
  if self.fail_fit:raise RuntimeError('calibration failed')
  self._known_input=command.copy();self.normal=normal.copy();self._plane_point=point.copy()
  return dict(plane_offset_m=0.,calibrated_normal_load_N=0.,normal_load_residual_N=-load,load_fit_bracketed=False,load_fit_within_tolerance=False)
 def transition(self,q,v,u,dt):
  assert dt==.005
  if self.fail_at==len(self.seen)+1:raise RuntimeError('prediction failed')
  self.seen.append(u.copy());v=v.copy();q=q.copy();v[0]+=u[0]*dt;q[0]+=v[0]*dt;return q,v

def row():return dict(qpos=np.r_[np.zeros(3),1.,np.zeros(6)],qvel=np.zeros(9),normal=np.array([0.,0.,1.]),point=np.zeros(3),load_N=18.,friction=.7,previous_applied=np.array([.4,0.,0.,0.,0.]))
def snap(_):return np.zeros(8,int),np.zeros(8),0,[]
def wrapper(monkeypatch):monkeypatch.setattr(r,'model_fingerprint',lambda model:'fixed');return SimpleNamespace(model=object(),last_input=np.zeros(5))

def test_long_rollout_calibrates_once_uses_each_exact_input_and_own_predicted_state(monkeypatch):
 w=wrapper(monkeypatch);p=Spy();u=np.zeros((100,5));u[:,0]=np.where(np.arange(100)%2,.2,.1)
 q,v,c,fit=r.predict_anchor(w,p,row(),u,snapshot=snap)
 assert p.updates==1 and len(p.seen)==100 and fit['completed_holds']==100 and len(q)==len(c)==101
 np.testing.assert_array_equal(np.asarray(p.seen),u);np.testing.assert_array_equal(p._known_input,row()['previous_applied'])
 assert v[-1,0]>v[1,0] and q[-1,0]>q[1,0] and not fit['calibration']['load_fit_within_tolerance']
 assert fit['failure'] is None and fit['source_model_unchanged']

def allocated(steps):
 n=6501;ids=np.arange(1000,3801);a=dict(source_index=ids,time_s=ids*.005,source_times=np.arange(n)*.005,known_commands=np.zeros((n,5)),estimated_friction=np.full(2801,.7),starts={key:np.tile(row()[{'exact_qpos':'qpos','exact_qvel':'qvel','exact_previous_applied':'previous_applied','exact_estimated_normal':'normal','exact_estimated_contact_point_m':'point'}[key]],(2801,1)) for key in r.FIELDS if key!='exact_estimated_support_loads_N'})
 a['starts']['exact_estimated_support_loads_N']=np.zeros((2801,4));return r.allocate_result(a,np.array([0]),steps)

def test_partial_long_failure_retains_short_success_and_nan_tail(monkeypatch):
 w=wrapper(monkeypatch);p=Spy(fail_at=6);q,v,c,fit=r.predict_anchor(w,p,row(),np.zeros((100,5)),snapshot=snap)
 short,long=allocated(1),allocated(100);r.store_result(short,0,q,v,c,fit);r.store_result(long,0,q,v,c,fit)
 assert short['prediction_success'][0] and not long['prediction_success'][0]
 assert long['completed_holds'][0]==5 and long['trajectory_valid'][0].sum()==6 and np.isnan(long['predicted_qpos'][0,6:]).all()
 assert fit['failure'] and p.updates==1

def test_failed_calibration_retains_anchor_initial_state_and_records_failure(monkeypatch):
 w=wrapper(monkeypatch);q,v,c,fit=r.predict_anchor(w,Spy(fail_fit=True),row(),np.zeros((1,5)),snapshot=snap);a=allocated(1);r.store_result(a,0,q,v,c,fit)
 assert not a['prediction_success'][0] and not a['calibration_success'][0] and a['trajectory_valid'][0].tolist()==[True,False]
 np.testing.assert_array_equal(a['predicted_qpos'][0,0],row()['qpos']);assert fit['failure']

def test_family_classification_distinguishes_smooth_shell_and_finite_rim_geometry():
 assert [r.family(x) for x in ['shell_A_smooth','shell_B_smooth','shell_A_sector_007','shell_B_sector_002','belt_A_smooth','belt_B','platform','unrecognized']]==['shell_A','shell_B','rim_A','rim_B','belt_A','belt_B','fork','other']

def test_private_model_compile_enables_only_declared_plane_contact_without_stepping():
 # Compiles original XML and copies model only. Forbid all integration entrypoints.
 from unittest.mock import patch
 def forbidden(*a,**k):raise AssertionError('contract attempted dynamics')
 with patch.object(r.mujoco,'mj_step',forbidden),patch.object(r.mujoco,'mj_step1',forbidden),patch.object(r.mujoco,'mj_step2',forbidden):
  for case in r.SETTINGS['cases']:
   w,p,setup=r.make_predictor(case)
   assert setup['private_contact_enabled'] and setup['visual_hfield_masks_zero'] and setup['source_fingerprint']==r.model_fingerprint(w.model)


def test_original_seal_namespace_is_exact_campaign_relative_and_checks_hash(tmp_path,monkeypatch):
 study=tmp_path/'I109';p=study/'campaign/flat_N/input.bin';p.parent.mkdir(parents=True);p.write_bytes(b'original')
 monkeypatch.setattr(r,'I109',study)
 seal={'files':{'flat_N/input.bin':r.binding(p)}}
 r.verify_native_seal_input(seal,p)
 with pytest.raises(ValueError):r.verify_native_seal_input({'files':{'campaign/flat_N/input.bin':r.binding(p)}},p)
 p.write_bytes(b'tampered')
 with pytest.raises(ValueError):r.verify_native_seal_input(seal,p)
