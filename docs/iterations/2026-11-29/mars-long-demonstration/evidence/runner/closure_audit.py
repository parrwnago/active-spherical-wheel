"""Later I114 closure/inventory integrity audit; no model or performance scoring."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,json,platform,subprocess,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent

def bind(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=Path(p).stat().st_size,sha256=h.hexdigest())
def write(p,x):
 with Path(p).open('x') as f:json.dump(x,f,indent=2,sort_keys=True);f.write('\n')
def exact(a,b):return a.dtype==b.dtype and a.shape==b.shape and a.tobytes()==b.tobytes()
def versions():
 import mujoco
 values=dict(python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__)
 packages={}
 for name in ('gz-sim8','gz-physics7','dart'):
  try:
   r=subprocess.run(['pkg-config','--modversion',name],capture_output=True,text=True)
   packages[name]=dict(actual_exit_code=r.returncode,version=r.stdout.strip() if r.returncode==0 else None,stderr=r.stderr.strip())
  except FileNotFoundError:packages[name]=dict(query_available=False)
 values['pkg_config_queries']=packages;return values

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--protocol',type=Path,required=True);ap.add_argument('--campaign',type=Path,required=True);ap.add_argument('--coordinator',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);args=ap.parse_args()
 protocol=args.protocol.resolve();campaign=args.campaign.resolve();coordinator=args.coordinator.resolve();outdir=args.output.resolve();outdir.mkdir(parents=True,exist_ok=False);sealpath=campaign/'outputs_sealed.json';exitpath=coordinator/'observed_exit.json'
 # Metadata existence/closed status is checked before the later reading registration.
 seal=json.loads(sealpath.read_text());coordinator_exit=json.loads(exitpath.read_text());p=json.loads(protocol.read_text())
 assert coordinator_exit['actual_observed_exit_code']==0 and seal['relative_base']=='campaign' and seal['protocol_sha256']==bind(protocol)['sha256']
 assert str(campaign) in coordinator_exit['command'] and str(protocol) in coordinator_exit['command']
 old=ROOT/'results/baseline_demonstration_suite_20261129/campaign/mars_straight_N/precision.npz'
 inputs={str((campaign/name).relative_to(ROOT)):item for name,item in seal['files'].items()}
 for item in (sealpath,exitpath,protocol,old):inputs[str(item.relative_to(ROOT))]=bind(item)
 write(outdir/'registered_before_arrays.json',dict(iteration='I-114',utc=datetime.now(timezone.utc).isoformat(),source=bind(Path(__file__)),inputs=inputs,scope='Later closed-campaign inventory/native-ledger/parity verification only. No new performance gate, simulation or force attribution. Completed metadata already known.'))
 sealed={name:bind(ROOT/name)==item for name,item in inputs.items()};assert all(sealed.values())
 invariance={group:{name:bind(ROOT/name)['sha256']==digest for name,digest in p[group].items()} for group in ('source_sha256','input_sha256')};assert all(all(v.values()) for v in invariance.values())
 with np.load(old,allow_pickle=False) as z:fieldnames=set(z.files)
 cases={};total_rows=total_holds=0;all_full=True;lead_exact=None
 for job in p['runner_settings']['jobs']:
  jobid=job['job_id'];out=campaign/jobid;proc=campaign/'processes'/jobid
  observed=json.loads((proc/'observed_exit.json').read_text());outcome=json.loads((out/'outcome.json').read_text());close=json.loads((out/'lifecycle_receipt.json').read_text());runtime=json.loads((out/'runtime_before_physics.json').read_text());capacity=json.loads((out/'capacity_before_controller.json').read_text());capture=json.loads((out/'capture_receipt.json').read_text())
  assert observed['actual_observed_exit_code']==0 and close['physical_close_called'] and close['physical_close_succeeded'] and close['workspace_current_released'] and not close['close_errors']
  assert outcome['job_id']==jobid and outcome['recording_saved'] and outcome['integrity_passed'] and outcome['source_inputs_unchanged'] and outcome['native_output_policy_unchanged'] and outcome['protocol_sha256']==bind(protocol)['sha256']
  assert capacity['design_bounds']==[1.5,.6,.6,.3,.3] and capacity['physical_bounds']==capacity['mirror_bounds']==[1.5,.6,.6,.6,.6]
  assert runtime['gain_cache_sha256']=='45ab9990aa3961d1202533acf51d5d8a9294eefe5a4c7e6cfde6aa0b3ac462c1'
  with np.load(out/'precision.npz',allow_pickle=False) as z:raw={key:z[key].copy() for key in z.files}
  with np.load(out/'held_inputs.npz',allow_pickle=False) as z:held={key:z[key].copy() for key in z.files}
  assert set(raw)==fieldnames and len(raw)==50;n=len(raw['time_s']);h=len(held['start_time_s'])
  checks=dict(fields50_original=True,held_count=h==n-1,held_start_exact=exact(held['start_time_s'],raw['time_s'][:-1]),held_end_exact=exact(held['end_time_s'],raw['time_s'][1:]),held_input_exact=exact(held['actual_applied'],raw['exact_applied'][:-1]),previous_chain=exact(raw['exact_previous_applied'][1:],raw['exact_applied'][:-1]),terminal_unheld=np.array_equal(raw['command_held_after_row'],np.arange(n)<n-1),one_observer_update=bool(np.all(raw['native_observer_update_count']==1)))
  for key in ('no_truth_or_terrain_read_during_command','native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','mirror_previous_applied_matches_physical'):checks[key]=bool(np.all(raw[key]))
  checks['native_heading_zero']=not bool(np.any(raw['exact_heading_command']));checks['exact_operating_bounds']=np.array_equal(raw['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(n,1)));checks['registered_clock_grid']=np.allclose(raw['time_s'],np.arange(n)*.005,atol=1e-8,rtol=0);checks['truth_clock_exact']=exact(raw['time_s'],raw['truth_time_s']);checks['actual_clip_identity']=np.array_equal(raw['exact_applied'],np.clip(raw['exact_requested'],-raw['exact_input_bounds'],raw['exact_input_bounds']))
  full=n==job['expected_rows'] and abs(float(raw['time_s'][-1])-job['physical_stop_s'])<1e-8;assert full==outcome['physical_horizon_reached'] and (full or outcome['physical_failure'])
  assert capture['enabled']==job['capture_substeps']
  assert not capture['enabled'] and not (out/'substeps.npz').exists()
  checks={key:bool(value) for key,value in checks.items()}
  assert all(checks.values());total_rows+=n;total_holds+=h;all_full=all_full and full
  cases[jobid]=dict(actual_observed_exit_code=0,checks=checks,rows=n,holds=h,controlled_1ms_steps=h*5,actual_end_s=float(raw['time_s'][-1]),planned_end_s=job['physical_stop_s'],physical_horizon_reached=full,physical_failure=outcome['physical_failure'],cleanup_passed=True,full_substep_trace=capture['enabled'],simulator=runtime['simulator'],gain_bank_numeric_sha256=runtime['gain_bank_numeric_sha256'])
 assert len({c['gain_bank_numeric_sha256'] for c in cases.values()})==1
 expected_rows=sum(j['expected_rows'] for j in p['runner_settings']['jobs']);expected_holds=expected_rows-len(cases)
 report=dict(iteration='I-114',coordinator_actual_exit=0,canonical_versions=versions(),source_input_invariance={group:dict(files=len(items),all_unchanged=all(items.values())) for group,items in invariance.items()},sealed_files_checked=len(inputs),all_sealed_bytes_unchanged=True,cases=cases,original50_schema_verified=True,no_new_physical_parity_lead=True,actual_rows=total_rows,expected_full_rows=expected_rows,actual_holds=total_holds,expected_full_holds=expected_holds,controlled_1ms_steps=total_holds*5,expected_full_controlled_1ms_steps=expected_holds*5,all_planned_horizons_reached=all_full,step_count_scope='Native source usesfive1ms Gazebo solves per verified5ms held step; longroute has5ms held/state ledgers, not force/substep dumps. Setupreset/groundpresses excluded.',passed=True,performance_acceptance_evaluated=False,no_controller_or_default_change=True,new_simulations_in_this_audit=0)
 write(outdir/'report.json',report);write(outdir/'artifact_manifest.json',{x.name:bind(x) for x in sorted(outdir.iterdir()) if x.is_file()});print(json.dumps({key:value for key,value in report.items() if key!='cases'}))
if __name__=='__main__':main()
