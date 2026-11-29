"""I103 scope, replay-prefix and pre-actuation clock contracts."""
from pathlib import Path
import importlib.util,json,sys
import numpy as np
import pytest
spec=importlib.util.spec_from_file_location('_i103_runner_contract',Path(__file__).with_name('run_case.py'));r=importlib.util.module_from_spec(spec);sys.modules[spec.name]=r;spec.loader.exec_module(r)


def test_single_J_no_new_baseline_physics_and_capture():
 assert len(r.JOBS)==1 and r.JOBS[0]['variant']=='J'
 assert r.JOBS[0]['physical_stop_s']==r.JOBS[0]['nominal_stop_s']==133
 assert r.JOBS[0]['capture_s']==[122,133]
 with pytest.raises(ValueError):r.job_for('eight_p090_N')


def test_cached_physical_object_not_replaced():
 state={};a=object();assert r.bind_physical(state,a);assert not r.bind_physical(state,a)
 with pytest.raises(AssertionError):r.bind_physical(state,object())


def test_reused_completed_baselines_are_required(tmp_path,monkeypatch):
 for name in ['N','H']:
  p=tmp_path/name;p.mkdir();(p/'outcome.json').write_text(json.dumps(dict(integrity_passed=True,physical_horizon_reached=True,precision_rows=26601,physical_failure=None,native_all79_exact=name=='N')))
 monkeypatch.setattr(r,'N_OUTER',tmp_path/'N');monkeypatch.setattr(r,'H_OUTER',tmp_path/'H');r.require_baseline()
 d=json.loads((tmp_path/'H/outcome.json').read_text());d['physical_horizon_reached']=False;(tmp_path/'H/outcome.json').write_text(json.dumps(d))
 with pytest.raises(ValueError):r.require_baseline()


def test_byte_difference_respects_identical_nan_and_signed_zero():
 a=np.array([np.nan,-0.,1.]);b=a.copy();assert r.first_row_difference(a,b) is None
 b[1]=0.;assert r.first_row_difference(a,b)==1


def test_full79_prefix_and_physical_state_through_first_applied(tmp_path,monkeypatch):
 names=['time_s','exact_applied','exact_qpos','exact_qvel','exact_previous_applied','exact_nominal_joints_before','exact_observer_wrench','exact_observer_generalized','exact_observer_interval_mean','truth_patch_loads_N','truth_patch_points_m','truth_equivalent_point_m']
 names += ['fixture'+str(i) for i in range(79-len(names))];n=26601;old={k:np.zeros(n) for k in names};old['time_s']=np.arange(n)*.005;new={k:v.copy() for k,v in old.items()};new['exact_applied'][24651]=1;new['exact_qpos'][24652]=1
 outer=tmp_path/'H';p=outer/'child/campaign/runs/eight_p090_N';p.mkdir(parents=True);np.savez(p/'precision.npz',**old);np.savez(tmp_path/'J.npz',**new);monkeypatch.setattr(r,'H_OUTER',outer)
 result=r.compare_H_prefix(tmp_path/'J.npz');assert result['all79_before_first_changed_field_exact'] and abs(result['first_any_field_s']-123.255)<1e-10
 new['fixture0'][100]=1;np.savez(tmp_path/'early.npz',**new)
 with pytest.raises(AssertionError):r.compare_H_prefix(tmp_path/'early.npz')
