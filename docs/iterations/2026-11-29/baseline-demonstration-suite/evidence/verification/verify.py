"""I113 independent saved-data/reference/receipt audit; no controller or physics."""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil,traceback
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent;REG=HERE/'registered_stage01/registration.json';I109=ROOT/'results/simple_terrain_handoff_20261129'
s=importlib.util.spec_from_file_location('i113_independent_arithmetic',HERE/'math_checks.py');math=importlib.util.module_from_spec(s);s.loader.exec_module(math)

def bind(p):
 p=Path(p);h=hashlib.sha256()
 with p.open('rb') as f:
  for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
 return dict(bytes=p.stat().st_size,sha256=h.hexdigest())
def clean(x):
 if isinstance(x,dict):return {str(k):clean(v) for k,v in x.items()}
 if isinstance(x,(list,tuple)):return [clean(v) for v in x]
 if isinstance(x,np.ndarray):return clean(x.tolist())
 if isinstance(x,np.generic):return clean(x.item())
 if isinstance(x,float) and not np.isfinite(x):return None
 return x
def save(p,x):
 with Path(p).open('x') as f:json.dump(clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def load(p):
 with np.load(p,allow_pickle=False) as z:return {k:z[k].copy() for k in z.files}
def exact(a,b):
 a,b=np.asarray(a),np.asarray(b);return a.shape==b.shape and a.dtype==b.dtype and a.tobytes()==b.tobytes()
def registration_sources():return [Path(__file__),HERE/'math_checks.py',HERE/'test_contracts.py',HERE/'compare.py',BASE/'evaluation/definitions.json',BASE/'fixture/terrain_route.py',BASE/'fixture/settings.json',BASE/'fixture/mesh_expectations.json',BASE/'fixture/frozen_stage01/receipt.json']
def register():
 REG.parent.mkdir(exist_ok=False);sources=registration_sources();inputs=[I109/'campaign/flat_N/precision.npz',I109/'campaign/flat_N/runtime_before_physics.json',ROOT/'generated/offroad/flat/control_schedule.npz'];d=json.loads((BASE/'evaluation/definitions.json').read_text())
 for p in sources:q=REG.parent/'source'/p.relative_to(ROOT);q.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,q)
 save(REG,dict(iteration='I-113',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):bind(p) for p in sources},prior_inputs={str(p.relative_to(ROOT)):bind(p) for p in inputs},definitions=d,new_case_arrays_opened=False,
  method='Independent fixedcoefficients/time law/frame reference; quaternion-vector rotation andatan2up/fullworldomega; 2Dcross/endclamp nearestsegmentdistance on predeclared4097uniformtime polyline. Sameclocktangent metrics distinctfrom globalnearest. All12applicationchecks andfinal401rows, no short-tail substitution. Runtime/heldinput/cache/geometry/leadparity integrity separately assessed.',scope='Nine native demonstrations, no controller/camera/optimizer/gain changes or terrain-only causal claim. Partial route groups explicitly labeled; earlyfalls retained andcannotpassfullcoverage/finalwindow gates.'))
 print(json.dumps(dict(registration=str(REG),sources=len(sources),prior_inputs=len(inputs),new_case_arrays_opened=False)))
def verify_registration(r):
 for name,value in {**r['sources'],**r['prior_inputs']}.items():assert bind(ROOT/name)==value,name

def case_metadata(folder,case,definitions):
 terrain,route,_=case.split('_');outcome=json.loads((folder/'outcome.json').read_text());runtime=json.loads((folder/'runtime_before_physics.json').read_text());capacity=json.loads((folder/'capacity_before_controller.json').read_text());ground=json.loads((folder/'ground_verification_before_episode.json').read_text());life=json.loads((folder/'lifecycle_receipt.json').read_text());capture=json.loads((folder/'capture_receipt.json').read_text());protocol=json.loads((folder/'protocol.json').read_text());expected=json.loads((BASE/'fixture/mesh_expectations.json').read_text());prior=json.loads((I109/'campaign/flat_N/runtime_before_physics.json').read_text());frame=definitions['map_frames'][terrain];job=runtime['job'];checks={}
 checks['closed_native_outcome']=all(outcome.get(k) for k in ['recording_saved','integrity_passed','source_inputs_unchanged','native_output_policy_unchanged','completion_is_not_acceptance','no_default_change']) and outcome.get('iteration')=='I-113' and outcome.get('job_id')==case
 checks['exact_job_clock_frame']=job['job_id']==case and job['terrain_id']==terrain and job['route_id']==route and job['variant']=='N' and job['phase_rad']==-1. and job['yaw_deg']==frame['initial_yaw_deg'] and job['physical_stop_s']==definitions['end_s'][route]
 checks['declared_site_frame']=runtime['site']['origin_m']==frame['origin'] and runtime['site']['rotation_deg']==frame['rotation_deg'] and runtime['site']['initial_yaw_deg']==frame['initial_yaw_deg']
 checks['protocol_binding']=outcome['protocol_sha256']==bind(folder/'protocol.json')['sha256'] and runtime['route']==protocol['route_specs'][case]
 checks['native_parameters']=protocol['runner_settings']['parameters']==dict(mode='hardware',rolling_allocation='least_squares',track_contact_point=False)
 cache=folder/'workspace/flat/control_schedule.npz';checks['gain_cache_exact']=bind(cache)['sha256']==runtime['gain_cache_sha256']==prior['gain_cache_sha256'];checks['gain_numeric_identity']=runtime['gain_bank_numeric_sha256']==capacity['gain_bank_numeric_sha256']==prior['gain_bank_numeric_sha256']
 checks['design_operating_caps']=capacity['design_bounds']==definitions['actuation']['design'] and capacity['physical_bounds']==capacity['mirror_bounds']==definitions['actuation']['operating']
 for name,cap in [('flat',.3),('mirror',.6),('gazebo/mirror',.6)]:
  config=json.loads((folder/'workspace'/name/'model_config.json').read_text());checks['config_cap_'+name.replace('/','_')]=config['actuation']['belt_speed_limit_m_s']==cap and config['actuation']['torque_limits_Nm']==[1.5,.6,.6]
 info=ground['world_info'];mesh=Path(info['dem_mesh'] if terrain=='mars' else info['mesh']);checks['actual_physical_mesh_hash']=bind(mesh)['sha256']==expected[terrain]['sha256']
 if terrain=='mars':checks['native_mars_geometry']=ground['geometry_contract'].get('passed') is True and info['ground']=='marsyard2021' and info['features']==['lava','rocks_big','rocks_medium']
 else:checks['native_simple_geometry']=ground['geometry_contract'].get('exact_canonical_mesh') is True and all(info[k]==expected[terrain][k] for k in ['ground','bounds','cell_m','vertices','terrain'])
 g=ground['ground_check'];checks['ground_setup_checks']=g['median_abs_error_m']<=g['tolerance_m'] and g['share_within_tolerance']>=.5
 checks['lifecycle_closed']=life['physical_close_called'] and life['physical_close_succeeded'] and life['workspace_current_released'] and not life['close_errors'];checks['capture_scope']=capture['enabled']==(case=='flat_straight_N')
 for source,binding in expected.get('mars',{}).get('source_assets',{}).items():
  if terrain=='mars' and bind(ROOT/source)!=binding:checks['native_mars_assets_unchanged']=False
 if terrain=='mars':checks.setdefault('native_mars_assets_unchanged',True)
 return checks,outcome,runtime,capacity,ground,capture

def input_integrity(p,held,signals,definitions,route):
 t=p['time_s'];n=len(t);bounds=np.broadcast_to(definitions['actuation']['operating'],(n,5));checks={}
 checks['original50_fields']=len(p)==50;checks['finite_state_input']=all(np.isfinite(p[k]).all() for k in ['time_s','exact_qpos','exact_qvel','exact_requested','exact_applied','exact_previous_applied','exact_observer_generalized','exact_observer_interval_mean','exact_observer_wrench'])
 checks['unit_quaternion']=bool(np.all(abs(np.linalg.norm(p['exact_qpos'][:,3:7],axis=1)-1)<=1e-6));checks['contiguous_grid']=bool(n>=1 and abs(t[0])<1e-8 and t[-1]<=definitions['end_s'][route]+1e-8 and np.all(abs(np.diff(t)-.005)<1e-8));checks['truth_clock']=exact(t,p['truth_time_s']);checks['input_caps']=exact(p['exact_input_bounds'],bounds);checks['actual_clip']=exact(p['exact_applied'],np.clip(p['exact_requested'],-bounds,bounds));checks['previous_input']=exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);checks['held_terminal_mask']=exact(p['command_held_after_row'],np.arange(n)<n-1)
 checks['actual_physical_holds']=exact(held['actual_applied'],p['exact_applied'][:-1]) and len(held['start_time_s'])==n-1 and np.allclose(held['start_time_s'],t[:-1],atol=1e-8,rtol=0) and np.allclose(held['end_time_s'],t[1:],atol=1e-8,rtol=0)
 for flag in ['native_feedback_boundary_verified','declared_output_boundary_verified','original_native_output_policy_unchanged','no_truth_or_terrain_read_during_command','mirror_previous_applied_matches_physical']:checks[flag]=bool(np.all(p[flag]))
 checks['one_observer_update']=bool(np.all(p['native_observer_update_count']==1));checks['free_heading']=not np.any(p['exact_heading_command'])
 for raw,signal in [('exact_reference_xy','reference_xy'),('exact_reference_velocity_m_s','reference_velocity_m_s'),('exact_reference_acceleration_m_s2','reference_acceleration_m_s2')]:checks['independent_'+raw]=bool(np.allclose(p[raw],signals[signal],atol=1e-10,rtol=0))
 lqr=-np.einsum('nij,nj->ni',p['exact_feedback_gain'],p['exact_error']);ledger=sum(p['exact_'+name] for name in ['equilibrium_command','rolling_feedforward','support_command','lqr_command','transition_command_delta','heading_command','fade_command_delta'])
 checks['native_LQR_ledger']=bool(np.allclose(lqr,p['exact_lqr_command'],atol=1e-11,rtol=0));checks['total_native_command_ledger']=bool(np.allclose(ledger,p['exact_requested'],atol=1e-11,rtol=0));checks['clipping_delta']=bool(np.allclose(p['exact_requested']+p['exact_clipping_command_delta'],p['exact_applied'],atol=1e-11,rtol=0));checks['world_body_angular_norm']=bool(np.allclose(signals['total_angular_speed_rad_s'],np.linalg.norm(p['exact_qvel'][:,3:6],axis=1),atol=1e-12,rtol=0))
 return checks

def audit_lead(folder,p):
 prior=load(I109/'campaign/flat_N/precision.npz');parity={key:exact(p[key],prior[key]) for key in prior};receipt=json.loads((folder/'native_I109_all50_receipt.json').read_text());checks=dict(all50_exact=len(parity)==50 and all(parity.values()),parity_receipt=receipt['passed'] and receipt['field_count']==50 and receipt['no_terminal_mask_exception'])
 with np.load(folder/'substeps.npz',allow_pickle=False) as s:
  inputs=s['held_input'];start=s['control_start_time_s'];valid=s['hold_completed'];checks['lead_1ms_held_chain']=bool(np.all(valid) and len(inputs)==5*(len(p['time_s'])-1) and exact(inputs,p['exact_applied'][np.rint(start/.005).astype(int)]))
 return parity,checks

def static_reference():
 reg=json.loads(REG.read_text());verify_registration(reg);out=HERE/'static_reference_stage01';out.mkdir(exist_ok=False);save(out/'registered_before_reference_arithmetic.json',dict(own_registration=bind(REG),sources=reg['sources'],scope='Source-only fixture comparison, no demonstration arrays or physics.'))
 spec=importlib.util.spec_from_file_location('i113_static_reference_fixture',BASE/'fixture/terrain_route.py');fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture);reports={}
 for terrain in ['flat','bank','mars']:
  for route in ['straight','s','eight']:
   path=fixture.make_route(route,terrain);T=reg['definitions']['moving_duration_s'][route];times=np.r_[0.,np.linspace(1.,1.+T,4097),11.+T];own=math.known_reference(times,route,terrain);actual=np.asarray([path(float(t)) for t in times]);errors={key:float(np.max(abs(own[key]-actual[:,i]))) for i,key in enumerate(['reference_xy','reference_velocity_m_s','reference_acceleration_m_s2'])};errors['reference_tangent']=float(np.max(abs(own['reference_tangent']-np.asarray([fixture.phase_tangent(path,float(t)) for t in times]))));errors['reference_phase_u']=float(np.max(abs(own['reference_phase_u']-np.asarray([fixture.reference_phase(path,float(t))[0] for t in times]))));reports[terrain+'_'+route]=dict(maximum_absolute_errors=errors,passed=max(errors.values())<=1e-10)
 verify_registration(reg);save(out/'report.json',dict(iteration='I-113',passed=all(x['passed'] for x in reports.values()),cases=reports,no_demonstration_arrays_opened=True,no_physics=True));print(json.dumps(dict(passed=all(x['passed'] for x in reports.values()),cases=len(reports),maximum_error=max(max(x['maximum_absolute_errors'].values()) for x in reports.values()))));assert all(x['passed'] for x in reports.values())

def run(a):
 reg=json.loads(REG.read_text());verify_registration(reg);d=reg['definitions'];campaign=a.campaign.resolve();cases=[case for case in d['case_ids'] if a.route is None or case.split('_')[1]==a.route];paths={};inputs={};seal=None if a.seal is None else json.loads(a.seal.read_text())
 names=['precision.npz','held_inputs.npz','summary.json','outcome.json','runtime_before_physics.json','ground_verification_before_episode.json','capacity_before_controller.json','lifecycle_receipt.json','capture_receipt.json','protocol.json','artifact_manifest.json','workspace/flat/control_schedule.npz','workspace/flat/model_config.json','workspace/mirror/model_config.json','workspace/gazebo/mirror/model_config.json']
 for case in cases:
  folder=campaign/case;paths[case]=folder
  for name in names:
   p=folder/name;inputs[str(p.relative_to(ROOT))]=bind(p)
   if seal is not None and seal['files'].get(str(p.relative_to(campaign)))!=bind(p):raise AssertionError('Campaign seal differs: '+str(p))
  exit_path=campaign/'processes'/case/'observed_exit.json';inputs[str(exit_path.relative_to(ROOT))]=bind(exit_path)
  if seal is not None and seal['files'].get(str(exit_path.relative_to(campaign)))!=bind(exit_path):raise AssertionError('Observed exit differs from campaign seal')
 leadfile=campaign/'flat_straight_N/precision.npz';inputs[str(leadfile.relative_to(ROOT))]=bind(leadfile)
 if 'flat_straight_N' in cases:
  for name in ['substeps.npz','native_I109_all50_receipt.json']:
   p=campaign/'flat_straight_N'/name;inputs[str(p.relative_to(ROOT))]=bind(p)
 if a.seal is not None:inputs[str(a.seal.resolve().relative_to(ROOT))]=bind(a.seal)
 out=a.output.resolve();out.mkdir(exist_ok=False);save(out/'registered_before_arrays.json',dict(iteration='I-113',own_registration=bind(REG),inputs=inputs,cases=cases,full_nine_case_suite=len(cases)==9,scope='Onlydeclared closedrecords; no physics. Metadata and rawNPZ bound before ownpayload reads.'))
 reports={};series={};lead=load(leadfile);prior=load(I109/'campaign/flat_N/precision.npz');leadparity={key:exact(lead[key],prior[key]) for key in prior};field_names=set(prior);del lead,prior
 for case,folder in paths.items():
  terrain,route,_=case.split('_');p=load(folder/'precision.npz');held=load(folder/'held_inputs.npz');s=math.signals(p,route,terrain,d);summary=json.loads((folder/'summary.json').read_text());checks,outcome,runtime,capacity,ground,capture=case_metadata(folder,case,d);checks.update(input_integrity(p,held,s,d,route));checks['closed_record_rows']=outcome['precision_rows']==len(p['time_s']) and outcome['precision_fields']==50
  exit_path=campaign/'processes'/case/'observed_exit.json';checks['actual_process_exit_zero']=json.loads(exit_path.read_text())['actual_observed_exit_code']==0
  if case=='flat_straight_N':leadparity,leadchecks=audit_lead(folder,p);checks.update(leadchecks)
  report=math.summarize(p,s,summary,route,d);report.update(case_id=case,terrain_id=terrain,route_id=route,integrity=checks,evidence_valid=all(checks.values()),official_trajectory_metrics_from_raw=True,legacy_fixed_initial_axis_summary_used_for_acceptance=False,front_control_timing='Recorded state precedes new command; held_inputs binds command to following5ms; terminal command unheld.')
  checks['original50_field_names']=set(p)==field_names and len(field_names)==50;checks['lead_all50_parity']=len(leadparity)==50 and all(leadparity.values());report['evidence_valid']=all(checks.values())
  if not report['evidence_valid']:report['decision']='INVALID_EVIDENCE'
  reports[case]=report;series[case]=s
 verify_registration(reg)
 for name,value in inputs.items():assert bind(ROOT/name)==value,name
 save(out/'report.json',dict(iteration='I-113',definitions=d,cases=reports,case_count=len(cases),full_nine_case_suite=len(cases)==9,lead_I109_all50_exact=leadparity,all_selected_cases_pass=all(r['performance_passed'] for r in reports.values()),all_selected_integrity_pass=all(r['evidence_valid'] for r in reports.values()),no_controller_change=True,no_old_Mars_parity_claim=True,no_new_physics=True))
 np.savez_compressed(out/'signals.npz',**{case+'__'+name:value for case,s in series.items() for name,value in s.items()})
 save(out/'artifact_manifest.json',{p.name:bind(p) for p in out.iterdir() if p.is_file()});print(json.dumps({case:dict(integrity=r['evidence_valid'],complete=r['complete_no_physical_failure'],passed=r['performance_passed']) for case,r in reports.items()}))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--static-reference',action='store_true');p.add_argument('--campaign',type=Path);p.add_argument('--seal',type=Path);p.add_argument('--route',choices=['straight','s','eight']);p.add_argument('--output',type=Path);a=p.parse_args()
 if a.register:register()
 elif a.static_reference:static_reference()
 else:
  try:run(a)
  except BaseException:
   if a.output is not None:a.output.mkdir(exist_ok=True,parents=True);save(a.output/'failure.json',dict(traceback=traceback.format_exc(),new_physics=False))
   raise
