"""I113 scoped native-ledger and durable-resume contracts; no physics."""
from pathlib import Path
from types import SimpleNamespace
import importlib.util,json,sys
import numpy as np
import pytest
HERE=Path(__file__).resolve().parent

def module(path,name):
 s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);sys.modules[name]=m;s.loader.exec_module(m);return m
r=module(HERE/'run_case.py','_i113_runner_contract');b=module(HERE/'batch.py','_i113_batch_contract');monitor=module(HERE/'coordinator_monitor.py','_i113_monitor_contract');w=b.wrapper

def test_fixed_nine_job_order_horizons_caps_frames_and_lead_only_trace():
 assert [x['job_id'] for x in r.JOBS]==[f'{m}_{p}_N' for p in ('straight','s','eight') for m in ('flat','bank','mars')]
 assert [x['physical_stop_s'] for x in r.JOBS]==[32.5]*3+[56.]*3+[139.]*3
 assert [x['job_id'] for x in r.JOBS if x['capture_substeps']]==['flat_straight_N']
 assert all(x['phase_rad']==-1 and x['yaw_deg']==(113. if x['terrain_id']=='mars' else 0.) for x in r.JOBS)
 assert r.SETTINGS['parameters']==r.native.old.i91.SETTINGS['original_parameters']
 assert r.SETTINGS['operating_bounds']==[1.5,.6,.6,.6,.6]

def precision_fixture():
 n=3;d=dict(time_s=np.arange(n)*.005,truth_time_s=np.arange(n)*.005,exact_qpos=np.zeros((n,10)),exact_qvel=np.zeros((n,9)),exact_applied=np.zeros((n,5)),exact_requested=np.zeros((n,5)),exact_previous_applied=np.zeros((n,5)),exact_input_bounds=np.tile(r.SETTINGS['operating_bounds'],(n,1)),exact_heading_command=np.zeros((n,5)),native_observer_update_count=np.ones(n,int),command_held_after_row=np.array([True,True,False]))
 for key in ('no_truth_or_terrain_read_during_command','native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','mirror_previous_applied_matches_physical'):d[key]=np.ones(n,bool)
 for k in range(50-len(d)):d['padding'+str(k)]=np.zeros((n,1))
 return d

def test_precision_checks_actual_inputs_and_unheld_terminal(tmp_path):
 p=tmp_path/'p.npz';d=precision_fixture();np.savez(p,**d);assert r.inspect_precision(p,r.JOBS[1])['rows']==3
 d['exact_previous_applied'][1,0]=.001;np.savez(p,**d)
 with pytest.raises(AssertionError):r.inspect_precision(p,r.JOBS[1])
 d=precision_fixture();d['command_held_after_row'][-1]=True;np.savez(p,**d)
 with pytest.raises(AssertionError):r.inspect_precision(p,r.JOBS[1])

def test_lead_all50_parity_is_byte_exact_not_numerical(tmp_path):
 a,z=tmp_path/'old.npz',tmp_path/'new.npz';d=precision_fixture();np.savez(a,**d);np.savez(z,**d);assert r.compare_lead(z,a)['passed']
 d['exact_qvel'][0,0]=-0.;np.savez(z,**d);assert not r.compare_lead(z,a)['passed']

def closed_files(tmp_path,job,complete=False,failure='fork touched ground',code=0,parity=None):
 protocol=tmp_path/'protocol.json'
 if not protocol.exists():protocol.write_text('{}')
 out=tmp_path/job['job_id'];out.mkdir();process=tmp_path/'processes'/job['job_id'];process.mkdir(parents=True)
 (process/'observed_exit.json').write_text(json.dumps({'actual_observed_exit_code':code}))
 (out/'outcome.json').write_text(json.dumps(dict(job_id=job['job_id'],recording_saved=True,integrity_passed=True,source_inputs_unchanged=True,native_output_policy_unchanged=True,protocol_sha256=r.sha(protocol),physical_horizon_reached=complete,physical_failure=failure,lead_I109_all50_exact=parity)))
 (out/'lifecycle_receipt.json').write_text(json.dumps(dict(physical_close_succeeded=True,close_errors=[])))
 return protocol

def test_scientific_failure_continues_but_lead_requires_complete_all50(tmp_path):
 p=closed_files(tmp_path,r.JOBS[1]);assert not b.validate_closed(tmp_path,r.JOBS[1],p)['physical_horizon_reached']
 p=closed_files(tmp_path,r.JOBS[0],complete=True,failure=None,parity=False)
 with pytest.raises(RuntimeError):b.validate_closed(tmp_path,r.JOBS[0],p)
 d=json.loads((tmp_path/r.JOBS[0]['job_id']/'outcome.json').read_text());d['lead_I109_all50_exact']=True;(tmp_path/r.JOBS[0]['job_id']/'outcome.json').write_text(json.dumps(d));assert b.validate_closed(tmp_path,r.JOBS[0],p)['physical_horizon_reached']

def test_nonzero_or_cleanup_failure_stops_without_retry(tmp_path):
 p=closed_files(tmp_path,r.JOBS[2],code=1)
 with pytest.raises(RuntimeError):b.validate_closed(tmp_path,r.JOBS[2],p)
 (tmp_path/'processes'/r.JOBS[2]['job_id']/'observed_exit.json').write_text(json.dumps({'actual_observed_exit_code':0}))
 (tmp_path/r.JOBS[2]['job_id']/'lifecycle_receipt.json').write_text(json.dumps(dict(physical_close_succeeded=False,close_errors=['error'])))
 with pytest.raises(RuntimeError):b.validate_closed(tmp_path,r.JOBS[2],p)

def test_existing_output_is_never_overwritten_or_relaunched(tmp_path,monkeypatch):
 (tmp_path/r.JOBS[0]['job_id']).mkdir()
 monkeypatch.setattr(b.subprocess,'Popen',lambda *a,**k:pytest.fail('mustnotspawn'))
 with pytest.raises(FileExistsError):b.launch_job(tmp_path,r.JOBS[0],tmp_path/'protocol.json')

def test_pid_start_identity_rejects_reuse_and_zombies(tmp_path):
 p=tmp_path/'123';p.mkdir();(p/'stat').write_text('123 (name with spaces) S '+' '.join(['0']*18+['77']+['0']*3))
 assert w.identity(123,tmp_path)==dict(pid=123,start_ticks=77)
 assert not b.process_alive(dict(pid=123,start_ticks=76),reader=lambda pid:w.identity(pid,tmp_path))
 (p/'stat').write_text('123 (same) Z '+' '.join(['0']*18+['77']));assert w.identity(123,tmp_path) is None

def test_resume_attaches_live_wrapper_and_never_infers_unknown_exit(tmp_path,monkeypatch):
 p=tmp_path/'process';p.mkdir();(p/'detached_launch_observed.json').write_text(json.dumps({'identity':{'pid':1,'start_ticks':2}}));monkeypatch.setattr(b,'process_alive',lambda saved:saved is not None)
 assert b.existing_state(p)=='running_wrapper'
 (p/'detached_launch_observed.json').unlink();(p/'child_started.json').write_text(json.dumps({'identity':{'pid':2,'start_ticks':3}}));assert b.existing_state(p)=='child_live_without_observer'
 (p/'child_started.json').unlink();assert b.existing_state(p)=='exit_unobserved'
 process=tmp_path/'processes'/r.JOBS[0]['job_id'];process.mkdir(parents=True)
 with pytest.raises(RuntimeError,match='never infer'):b.wait_closed(tmp_path,r.JOBS[0],tmp_path/'p.json',lambda x:None)

def test_campaign_lock_prevents_two_coordinators(tmp_path):
 with b.campaign_lock(tmp_path):
  with pytest.raises(RuntimeError):
   with b.campaign_lock(tmp_path):pass
 with b.campaign_lock(tmp_path):pass

def test_seal_cannot_be_changed_by_later_coordinator_stdout(tmp_path):
 campaign=tmp_path/'campaign';campaign.mkdir();(campaign/'recorded.txt').write_text('closed');protocol=tmp_path/'protocol.json';protocol.write_text('{}')
 outcomes={j['job_id']:dict(physical_horizon_reached=True,physical_failure=None) for j in r.JOBS};seal=b.seal_campaign(campaign,protocol,outcomes)
 outside=tmp_path/'runner/coordinator_launches/1';outside.mkdir(parents=True);(outside/'stdout.log').write_text('finalstdout afterseal')
 assert seal['relative_base']=='campaign' and list(seal['files'])==['recorded.txt']
 assert all(r.binding(campaign/name)==item for name,item in seal['files'].items())

def test_optional_trace_absence_still_closes_physical_workspace(tmp_path):
 plant=SimpleNamespace(sim=object());plant.close=lambda:setattr(plant,'sim',None);workspace=SimpleNamespace(_current=('map',plant))
 with r.native.episode_lifecycle(tmp_path) as state:state.update(physical=plant,workspace=workspace)
 receipt=json.loads((tmp_path/'lifecycle_receipt.json').read_text());assert receipt['physical_close_succeeded'] and not receipt['trace_simulator_reference_released'] and workspace._current is None

def test_both_observers_save_actual_nonzero_child_exit(tmp_path,monkeypatch):
 class Child:
  pid=123
  def wait(self):return 7
 for index,subject in enumerate((w,monitor)):
  out=tmp_path/str(index);out.mkdir();receipt=out/'registered_before.json';receipt.write_text(json.dumps({'command':['notexecuted']}));monkeypatch.setattr(subject.sys,'argv',['script',str(receipt)]);monkeypatch.setattr(subject.subprocess,'Popen',lambda *a,**k:Child())
  if subject is w:monkeypatch.setattr(subject,'identity',lambda pid:dict(pid=pid,start_ticks=9))
  else:monkeypatch.setattr(subject.w,'identity',lambda pid:dict(pid=pid,start_ticks=9))
  subject.main();assert json.loads((out/'observed_exit.json').read_text())['actual_observed_exit_code']==7


def test_receipt_publication_is_complete_at_atomic_rename_and_never_overwrites(tmp_path,monkeypatch):
 target=tmp_path/'observed_exit.json';real=w.os.rename;seen=[]
 def observed_rename(source,destination):
  assert not Path(destination).exists()
  assert json.loads(Path(source).read_text())=={'actual_observed_exit_code':7}
  real(source,destination);seen.append(Path(source))
 monkeypatch.setattr(w.os,'rename',observed_rename)
 w.write(target,{'actual_observed_exit_code':7})
 assert len(seen)==1 and not seen[0].exists() and not list(tmp_path.glob('*.tmp'))
 with pytest.raises(FileExistsError):w.write(target,{'actual_observed_exit_code':0})
 assert json.loads(target.read_text())['actual_observed_exit_code']==7
