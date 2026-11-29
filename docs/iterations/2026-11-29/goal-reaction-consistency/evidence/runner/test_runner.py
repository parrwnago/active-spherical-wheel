"""I105 scope, replay-prefix and pre-actuation clock contracts."""
from pathlib import Path
import importlib.util,json,sys
import numpy as np
import pytest
spec=importlib.util.spec_from_file_location('_i105_runner_contract',Path(__file__).with_name('run_case.py'));r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


def test_single_K_no_new_baseline_physics_and_capture():
 assert len(r.JOBS)==1 and r.JOBS[0]['variant']=='L'
 assert r.JOBS[0]['physical_stop_s']==r.JOBS[0]['nominal_stop_s']==133
 assert r.JOBS[0]['capture_s']==[122,133]
 with pytest.raises(ValueError):r.job_for('eight_p090_N')


def test_cached_physical_object_not_replaced():
 state={};a=object();assert r.bind_physical(state,a);assert not r.bind_physical(state,a)
 with pytest.raises(AssertionError):r.bind_physical(state,object())


def test_reused_completed_baselines_are_required(tmp_path,monkeypatch):
 for name in ['N','H','K']:
  p=tmp_path/name;p.mkdir();(p/'outcome.json').write_text(json.dumps(dict(integrity_passed=True,physical_horizon_reached=True,precision_rows=26601,physical_failure=None,native_all79_exact=name=='N',H_prefix_parity_passed=True,declared_goal_heading_scope_verified=True)))
 monkeypatch.setattr(r,'K_OUTER',tmp_path/'K');monkeypatch.setattr(r,'N_OUTER',tmp_path/'N');monkeypatch.setattr(r,'H_OUTER',tmp_path/'H');r.require_baseline()
 d=json.loads((tmp_path/'H/outcome.json').read_text());d['physical_horizon_reached']=False;(tmp_path/'H/outcome.json').write_text(json.dumps(d))
 with pytest.raises(ValueError):r.require_baseline()


def test_byte_difference_respects_identical_nan_and_signed_zero():
 a=np.array([np.nan,-0.,1.]);b=a.copy();assert r.first_row_difference(a,b) is None
 b[1]=0.;assert r.first_row_difference(a,b)==1


def test_declared_parent_extensions_default_deny_and_native_diagnostics():
 p=r.module(Path(__file__).with_name('declared_parent.py'),'i105_declared_parent_contract')
 assert not p.declared_goal_heading_allowed(None,None,None,None)
 class Adapter:
  def diagnostics(self,info):return {'original':info}
 marker=object();assert p.declared_goal_heading_diagnostics(Adapter(),marker)['original'] is marker


def test_forked_parent_resolves_and_validates_canonical_registration():
 p=r.load_declared_parent('i105_parent_registration_path_contract')
 assert p.BASE==r.OLD
 cases=p.registered_cases();assert len(cases)==18 and any(c['case_id']=='eight_p090_N' for c in cases)
 protocol,job=p.preflight(r.OLD,'eight_p090_N');assert job['duration_s']==133 and protocol['iteration']=='I-76'


def test_declared_inspector_keeps_actual_heading_and_rejects_wrong_scope(tmp_path):
 n=26601;cap=r.capacity.operating_bounds(.6);heading=np.zeros((n,5));heading[24651,1]=.01
 p=dict(time_s=np.arange(n)*.005,exact_qpos=np.zeros((n,10)),exact_qvel=np.zeros((n,9)),exact_requested=heading.copy(),exact_applied=heading.copy(),exact_previous_applied=np.vstack([np.zeros(5),heading[:-1]]),exact_input_bounds=np.tile(cap,(n,1)),exact_heading_command=heading.copy(),no_truth_or_terrain_read_during_command=np.ones(n,bool),native_feedback_boundary_verified=np.ones(n,bool),native_observer_update_count=np.ones(n,int))
 for i in range(79-len(p)):p['fixture'+str(i)]=np.zeros(n)
 path=tmp_path/'precision.npz';np.savez(path,**p)
 rows=[dict(candidate_declared_boundary_verified=True,declared_goal_heading_allowed=False) for _ in range(n)];rows[24651]['declared_goal_heading_allowed']=True
 out=r.inspect_goal_precision(path,dict(expected_rows=n,duration_s=133),rows);assert not out['native_free_heading']
 with np.load(path) as stored:assert stored['exact_heading_command'][24651,1]==.01
 rows[24651]['declared_goal_heading_allowed']=False
 with pytest.raises(AssertionError):r.inspect_goal_precision(path,dict(expected_rows=n,duration_s=133),rows)


def test_full79_prefix_and_physical_state_through_first_applied(tmp_path,monkeypatch):
 names=['time_s','exact_requested','exact_applied','exact_heading_command','exact_feedback_reference_qvel','exact_qpos','exact_qvel','exact_previous_applied','exact_nominal_joints_before','exact_observer_wrench','exact_observer_generalized','exact_observer_interval_mean','truth_patch_loads_N','truth_patch_points_m','truth_equivalent_point_m']
 names += ['fixture'+str(i) for i in range(79-len(names))];n=26601;old={k:np.zeros(n) for k in names};old['time_s']=np.arange(n)*.005;old['exact_heading_command']=np.zeros((n,5));old['exact_heading_command'][24651,1]=.01;new={k:v.copy() for k,v in old.items()};new['exact_feedback_reference_qvel'][24651]=1;new['exact_requested'][24651]=1;new['exact_applied'][24651]=1;new['exact_qpos'][24652]=1
 outer=tmp_path/'H';p=outer/'child/campaign/runs/eight_p090_N';p.mkdir(parents=True);np.savez(p/'precision.npz',**old);np.savez(tmp_path/'J.npz',**new);monkeypatch.setattr(r,'K_OUTER',outer)
 result=r.compare_K_prefix(tmp_path/'J.npz');assert result['all79_before_first_changed_field_exact'] and abs(result['first_any_field_s']-123.255)<1e-10
 new['fixture0'][100]=1;np.savez(tmp_path/'early.npz',**new)
 with pytest.raises(AssertionError):r.compare_K_prefix(tmp_path/'early.npz')
 new['fixture0'][100]=0;new['fixture0'][24650]=1;np.savez(tmp_path/'latch_diagnostic.npz',**new)
 with pytest.raises(AssertionError):r.compare_K_prefix(tmp_path/'latch_diagnostic.npz')
