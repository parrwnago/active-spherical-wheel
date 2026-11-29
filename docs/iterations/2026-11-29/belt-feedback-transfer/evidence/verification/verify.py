"""Independent I100 direct arithmetic; no primary scorer/feature/controller import.

Reuse earlier independent I95 geometry/metrics only. Registered after N launch,
before reading either new arm. Partial-stop records remain partial, never goals.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,hashlib,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
MATH=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py'
ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
DEFS=BASE/'evaluation/definitions.json';D91=ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json'
OLD=ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz'
spec=importlib.util.spec_from_file_location('i100_prior_independent_math',MATH);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def binding(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(v.clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def command_stages(p,delta):
 native=p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+p['exact_lqr_command']
 requested=native+delta+p['exact_transition_command_delta']+p['exact_heading_command']+p['exact_fade_command_delta']
 np.testing.assert_allclose(requested,p['exact_requested'],atol=1e-11,rtol=0)
 np.testing.assert_allclose(requested+p['exact_clipping_command_delta'],p['exact_applied'],atol=1e-11,rtol=0)
 assert v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']))
 assert v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
 return native,float(np.max(abs(requested-p['exact_requested'])))
def stream(path,p,arm):
 n=len(p['time_s']);delta=np.zeros((n,5));rawquat=np.zeros((n,4));maxclosure=0.;effective=np.zeros((n,5));mode=[]
 native=p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+p['exact_lqr_command']
 i=-1
 with path.open() as f:
  for i,line in enumerate(f):
   assert i<n;row=json.loads(line);assert abs(row['time_s']-p['time_s'][i])<1e-8
   assert row['native_original_boundary_verified'];est=row['estimator'];assert est['native_hold_axis']==est['passed_hold_axis']
   np.testing.assert_array_equal(est['normal_after'],p['exact_estimated_normal'][i]);rawquat[i]=row['raw_native_reference_quat'];np.testing.assert_array_equal(rawquat[i],p['exact_reference_quat'][i])
   np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
   if arm=='N':continue
   assert row['candidate_declared_boundary_verified'];d=row['feature'];assert d['control_index']==i
   for field,key in [('native_qref','exact_reference_qpos'),('native_vref','exact_reference_qvel'),('native_feedback_reference_qvel','exact_feedback_reference_qvel'),('native_gain','exact_feedback_gain'),('native_error','exact_error'),('native_feedforward','exact_rolling_feedforward'),('native_normal','exact_estimated_normal'),('native_support_command','exact_support_command'),('native_lqr_command','exact_lqr_command')]:np.testing.assert_array_equal(d[field],p[key][i])
   assert d['original_feedback_calls']==1 and d['observer_or_preview_calls_added']==0
   active=4118<=i<4200;assert d['active_window']==active
   delta[i,4]=-p['exact_lqr_command'][i,4] if active else 0.
   np.testing.assert_array_equal(d['feedback_mask_delta'],delta[i]);np.testing.assert_array_equal(d['extra_presync_command'],delta[i]);mode.append(active)
   np.testing.assert_allclose(d['native_presync_command'],native[i],atol=1e-11,rtol=0)
   used=np.asarray(d['used_presync_command']);np.testing.assert_array_equal(used[:4],np.asarray(d['native_presync_command'])[:4])
   if not active:assert used.tobytes()==np.asarray(d['native_presync_command']).tobytes()
   np.testing.assert_allclose(used,native[i]+delta[i],atol=1e-11,rtol=0)
   if active:np.testing.assert_allclose(used[4],(p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command'])[i,4],atol=1e-11,rtol=0)
   weights=p['exact_sync_weights'][i];commands=np.asarray(d['recorded_preview_commands']);post=(1-weights)*used+weights*commands;effective[i]=(1-weights)*delta[i]
   np.testing.assert_array_equal(d['synchronization_weights'],weights);np.testing.assert_allclose(d['effective_feedback_mask_delta_after_sync'],effective[i],atol=1e-11,rtol=0)
   np.testing.assert_allclose(d['post_sync_command'],post,atol=1e-11,rtol=0);np.testing.assert_allclose(post-used,p['exact_transition_command_delta'][i],atol=1e-11,rtol=0)
   heading=post+p['exact_heading_command'][i];fade=heading+p['exact_fade_command_delta'][i]
   np.testing.assert_allclose(d['post_heading_command'],heading,atol=1e-11,rtol=0);np.testing.assert_allclose(d['post_fade_command'],fade,atol=1e-11,rtol=0);np.testing.assert_allclose(fade,p['exact_requested'][i],atol=1e-11,rtol=0)
   np.testing.assert_array_equal(d['final_applied_from_native_clip'],p['exact_applied'][i]);maxclosure=max(maxclosure,float(np.max(abs(used-native[i]-delta[i]))))
 assert i+1==n
 _,ledgerclosure=command_stages(p,delta);changed=np.flatnonzero(np.any(delta!=0,axis=1));after=np.flatnonzero(np.any(effective!=0,axis=1))
 edge=[]
 for index in [4118,4200]:
  if index>=n:continue
  edge.append(dict(control_index=index,time_s=p['time_s'][index],native_B=p['exact_lqr_command'][index,4],mask_B=delta[index,4],post_sync_mask_B=effective[index,4],requested_B_step_m_s=p['exact_requested'][index,4]-p['exact_requested'][index-1,4],applied_B_step_m_s=p['exact_applied'][index,4]-p['exact_applied'][index-1,4],full_normalized_applied_step=float(np.linalg.norm((p['exact_applied'][index]-p['exact_previous_applied'][index])/p['exact_input_bounds'][index]))))
 return rawquat,delta,dict(rows=n,all_scope_checks_passed=True,active_rows=sum(mode),nonzero_mask_rows=len(changed),first_mask_s=p['time_s'][changed[0]] if len(changed) else None,last_mask_s=p['time_s'][changed[-1]] if len(changed) else None,nonzero_after_sync_rows=len(after),first_after_sync_s=p['time_s'][after[0]] if len(after) else None,mask_peak_abs=np.max(abs(delta),axis=0),post_sync_delta_peak_abs=np.max(abs(effective),axis=0),ledger_max_abs=ledgerclosure,presync_closure_max_abs=maxclosure,edges=edge)
def summarize(p,s,d,summary,d91):
 t=p['time_s'];windows={}
 for name,(lo,hi) in d['windows'].items():
  mask=v.mask(t,lo,hi);windows[name]={}
  for key in KEYS:
   good=mask.copy()
   if key.startswith('acceleration'):good[:10]=False;good[10:]&=mask[:-10]
   windows[name][key]=v.stats(t,s[key],good)
 dt=np.r_[np.diff(t),0.];held=p['command_held_after_row'];clipped=np.any(abs(p['exact_requested'])>p['exact_input_bounds']+1e-12,axis=1)
 strict=v.strict_straight(p,s,summary,d91)
 return dict(rows=len(t),end_s=float(t[-1]),complete_45s=len(t)==9001 and abs(t[-1]-45)<1e-8,windows=windows,strict_I91=strict,clipping_held_seconds=float(dt[held&clipped].sum()),window_completeness={name:bool(t[-1]>=hi-1e-8) for name,(lo,hi) in d['windows'].items()})
def register():
 out=HERE/'registered_stage01';out.mkdir(parents=True,exist_ok=False);files=[Path(__file__),MATH,ROUTE,DEFS,D91,HERE/'test_contracts.py',BASE/'feature/frozen_stage01/receipt.json']
 save(out/'registration.json',dict(iteration='I-100',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},old_input={str(OLD.relative_to(ROOT)):binding(OLD)},definitions=json.loads(DEFS.read_text()),new_physics_arrays_opened=False,scope='Independent direct formulas and sidecar ledger checks; reuse own prior independent I95 arithmetic, never primary scorer/feature/controller. Registration after Nlaunch but before any new outcome-array reads. Partial windows explicitly incomplete, no fabricated final hold.'))
 for p in files:
  target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def run(a):
 regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
 for name,expected in {**reg['sources'],**reg['old_input']}.items():assert binding(ROOT/name)==expected,name
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);paths={}
 for label,outer in [('N',a.native.resolve()),('Z',a.candidate.resolve())]:
  inner=outer/'child/campaign/runs/straight_m100_N';paths[label]=dict(precision=inner/'precision.npz',feature=outer/'feature_rows.jsonl',outcome=outer/'outcome.json',summary=inner/'summary.json',substeps=outer/'substeps.npz')
 save(out/'registered_before_arrays.json',dict(iteration='I-100',utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for family in paths.values() for p in family.values()}))
 p={k:v.load(f['precision']) for k,f in paths.items()};old=v.load(OLD);parity={key:v.exact(p['N'][key],value) for key,value in old.items()};assert len(parity)==79 and all(parity.values())
 t=p['N']['time_s'];tc=p['Z']['time_s'];n=len(tc);assert v.exact(t[:n],tc)
 prefix=min(4118,n);upstream={key:v.exact(p['N'][key][:prefix],p['Z'][key][:prefix]) for key in old};assert all(upstream.values())
 ds={k:v.firstdiff(p['N'][k][:n],p['Z'][k]) for k in old};firstcmd=ds['exact_applied']
 if firstcmd is not None:
  assert firstcmd>=4118
  for key in v.PHYSICAL:assert v.exact(p['N'][key][:firstcmd+1],p['Z'][key][:firstcmd+1]),key
 spec=importlib.util.spec_from_file_location('i100_original_geometry',ROUTE);r=importlib.util.module_from_spec(spec);spec.loader.exec_module(r);route=r.make_route('straight');line=route.origin+np.array([route.rotation@route.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)])
 report=dict(iteration='I-100',definitions=reg['definitions'],native_all79_parity=parity,upstream_all79_parity=upstream,first_difference_s={key:float(t[i]) if i is not None else None for key,i in ds.items()},arms={},substep_audits={});signals={};d91=json.loads(D91.read_text())
 for arm,raw in p.items():
  rawquat,delta,audit=stream(paths[arm]['feature'],raw,arm);s=v.series(raw,[dict(raw_native_reference_quat=q) for q in rawquat],line,{k:x[:len(raw['time_s'])] for k,x in p['N'].items()});s['saved_N_up_error_deg']=s['saved_native_up_error_deg'];signals[arm]=s
  summary=json.loads(paths[arm]['summary'].read_text());report['arms'][arm]=summarize(raw,s,reg['definitions'],summary,d91);report['arms'][arm]['mask_ledger']=audit;report['arms'][arm]['outer_outcome']=json.loads(paths[arm]['outcome'].read_text())
  assert np.all(raw['native_observer_update_count']==1) and np.all(raw['no_truth_or_terrain_read_during_command']) and np.all(raw['mirror_previous_applied_matches_physical'])
  assert np.array_equal(raw['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(len(raw['time_s']),1)))
  sub=v.load(paths[arm]['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],raw['exact_applied'][ii]);assert np.all(sub['substep_index']==np.tile(np.arange(1,6),len(ii)//5))
  report['substep_audits'][arm]=dict(rows=len(ii),complete_holds=len(ii)//5,actual_held_input_matches=True)
 save(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{arm+'__'+key:value for arm,s in signals.items() for key,value in s.items()})
 save(out/'artifact_manifest.json',dict(files={p.name:binding(p) for p in out.iterdir() if p.is_file()}));print(json.dumps(v.clean(dict(output=str(out),first_difference_s=report['first_difference_s'],decisions={k:x['strict_I91']['decision'] for k,x in report['arms'].items()}))))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
