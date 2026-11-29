"""I102 independent metric/LP/state audit; no primary scorer or feature import.

Definitions predate physics. This implementation is registered post-recording,
after media started, before its own reductions; no blind/prephysics claim.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
MATH=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py';ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py'
DEFS=BASE/'evaluation/definitions.json';D91=ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json'
OLDN=ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz';OLDR=ROOT/'results/gap_recovery_and_reference_20261128/campaign_stage02/straight_m100_R/child/campaign/runs/straight_m100_N/precision.npz'
spec=importlib.util.spec_from_file_location('i102_old_independent_math',MATH);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','raw_native_up_error_deg','saved_native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def bind(p):return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with p.open('x') as f:json.dump(v.clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def interval(b,d,cap):
 active=d!=0.;lo=np.minimum((-cap[active]-b[active])/d[active],(cap[active]-b[active])/d[active]);hi=np.maximum((-cap[active]-b[active])/d[active],(cap[active]-b[active])/d[active]);a=max(0.,float(np.max(np.r_[0.,lo])));z=min(1.,float(np.min(np.r_[1.,hi])))
 if np.any(abs(b[~active])>cap[~active]+1e-12) or a>z+1e-12:return None
 if a>z:a=z=.5*(a+z)
 return np.clip([a,z],0,1)
def lp(b,d,cap):
 from scipy.optimize import linprog
 intercept=np.r_[b/cap,-b/cap];slope=np.r_[d/cap,-d/cap]
 x=linprog([0.,1.],A_ub=np.c_[slope,-np.ones(10)],b_ub=-intercept,bounds=[(0,1),(0,None)],method='highs');assert x.success
 return float(x.fun)
def stream(path,p,arm):
 n=len(p['time_s']);rawquat=np.zeros((n,4));previous=1.;last=None;fallback=[];limited=0;maxlp=0.;i=-1
 actual=p['exact_equilibrium_command']+p['exact_rolling_feedforward']+p['exact_support_command']+p['exact_lqr_command']
 with path.open() as f:
  for i,line in enumerate(f):
   row=json.loads(line);assert i<n and abs(row['time_s']-p['time_s'][i])<1e-8 and row['native_original_boundary_verified'];assert row['estimator']['native_hold_axis']==row['estimator']['passed_hold_axis'];np.testing.assert_array_equal(row['estimator']['normal_after'],p['exact_estimated_normal'][i])
   rawquat[i]=row['raw_native_reference_quat'];np.testing.assert_array_equal(rawquat[i],p['exact_reference_quat'][i]);np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
   if arm=='N':continue
   assert row['candidate_declared_boundary_verified'];d=row['feature'];raw=np.asarray(d['native_joint_reference_rad_s']);used=np.asarray(d['used_joint_reference_rad_s']);B=p['exact_feedback_gain'][i,:,15:18];cap=p['exact_input_bounds'][i];native=np.asarray(d['native_presync_command']);base=native-B@raw;direction=B@raw
   np.testing.assert_array_equal(d['gain_reference_columns'],B);np.testing.assert_array_equal(raw,p['exact_allocation_drive_reference'][i,:3]);np.testing.assert_array_equal(used,p['exact_feedback_reference_qvel'][i,6:9]);np.testing.assert_array_equal(p['exact_reference_qvel'][i,6:9],used)
   np.testing.assert_allclose(p['exact_error'][i,15:18],p['exact_qvel'][i,6:9]-used,atol=1e-12,rtol=0)
   rawerror=p['exact_error'][i].copy();rawerror[15:18]+=used-raw;nativecheck=p['exact_equilibrium_command'][i]+p['exact_rolling_feedforward'][i]+p['exact_support_command'][i]-p['exact_feedback_gain'][i]@rawerror
   np.testing.assert_allclose(native,nativecheck,atol=1e-11,rtol=0);np.testing.assert_allclose(d['zero_joint_reference_command'],base,atol=1e-11,rtol=0)
   box=interval(base,direction,cap);assert d['feasible_scalar_exists']==(box is not None);alpha=d['scale'];assert 0<=alpha<=1
   elapsed=.005 if last is None else float(p['time_s'][i]-last);np.testing.assert_allclose(d['previous_scale'],previous,atol=1e-13,rtol=0)
   if box is not None:
    expected=min(box[1],min(1.,previous+20*elapsed));expected=max(box[0],expected);np.testing.assert_allclose(alpha,expected,atol=1e-12,rtol=0)
    if arm=='M':assert not d['minimum_violation_fallback'] and d['minimax'] is None
   elif arm=='R':assert alpha==1.
   else:
    assert d['minimum_violation_fallback'] and d['fallback_bypassed_recovery'] and d['fallback_optimization_is_not_feasibility_certificate'];F=float(np.max(abs((base+alpha*direction)/cap)));opt=lp(base,direction,cap);error=abs(F-opt);maxlp=max(maxlp,error);assert error<1e-8;assert F<=np.max(abs(native/cap))+1e-11
   if box is None:fallback.append(dict(time_s=p['time_s'][i],alpha=alpha,normalized_projected_peak=float(np.max(abs(actual[i]/cap))),native_peak=float(np.max(abs(native/cap)))))
   expectedused=raw.copy() if alpha==1. else alpha*raw;np.testing.assert_array_equal(used,expectedused);np.testing.assert_allclose(actual[i],base+B@used,atol=1e-11,rtol=0);np.testing.assert_allclose(d['projected_presync_command'],actual[i],atol=1e-11,rtol=0)
   assert d['projected_presync_feasible']==bool(np.all(abs(np.asarray(d['projected_presync_command']))<=cap+1e-12))
   assert d['original_feedback_calls']==1 and d['observer_or_preview_calls_added']==0
   limited+=int(alpha!=1.);previous=alpha;last=float(p['time_s'][i])
 assert i+1==n
 requested=actual+p['exact_transition_command_delta']+p['exact_heading_command']+p['exact_fade_command_delta'];np.testing.assert_allclose(requested,p['exact_requested'],atol=1e-11,rtol=0)
 assert v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds'])) and v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1])
 return rawquat,dict(rows=n,scope_passed=True,limited_rows=limited,infeasible_rows=len(fallback),first_infeasible_s=fallback[0]['time_s'] if fallback else None,last_infeasible_s=fallback[-1]['time_s'] if fallback else None,LP_objective_cases=len(fallback) if arm=='M' else 0,maximum_LP_discrepancy=maxlp,fallback_rows=fallback)
def summarize(p,s,d,summary):
 t=p['time_s'];windows=dict(whole=[0,45],local=d['reference']['local_window_s'],**d.get('diagnostic_windows',{}),tail=d['reference']['tail_window_s']);metrics={}
 for name,(lo,hi) in windows.items():
  mask=v.mask(t,lo,hi);metrics[name]={}
  for key in KEYS:
   valid=mask.copy()
   if key.startswith('acceleration'):valid[:10]=False;valid[10:]&=mask[:-10]
   metrics[name][key]=v.stats(t,s[key],valid)
 dt=np.r_[np.diff(t),0.];held=p['command_held_after_row'];clip=np.any(abs(p['exact_requested'])>p['exact_input_bounds']+1e-12,axis=1)
 return dict(windows=metrics,end={key:float(s[key][-1]) for key in KEYS},commands=dict(own=dict(clipped_any_seconds=float(dt[held&clip].sum()))),I91_strict_full_route=v.strict_straight(p,s,summary,json.loads(D91.read_text())),complete_45s=len(t)==9001 and abs(t[-1]-45)<1e-8)
def register():
 out=HERE/'registered_stage01';out.mkdir(exist_ok=False);files=[Path(__file__),MATH,ROUTE,DEFS,D91,HERE/'test_contracts.py']
 save(out/'registration.json',dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):bind(p) for p in files},existing_inputs={str(p.relative_to(ROOT)):bind(p) for p in [OLDN,OLDR]},definitions=json.loads(DEFS.read_text()),timing='Implementation post-recording and aftermedia started; before its ownverificationarrayreductions. Outcomeaware, notblind. Allscorewindows/gates inheritedunchangedfromprephysicsdefinitions.',scope='Separate direct metricformulas, vectorized scalarintersection and independentHiGHSLPobjective; no primaryscorer/feature/controller imported. Tie-specific purehelper contracts remain separatefromLPobjective validation.'))
 for p in files:
  target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def run(a):
 regpath=HERE/'registered_stage01/registration.json';reg=json.loads(regpath.read_text())
 for name,expected in {**reg['sources'],**reg['existing_inputs']}.items():assert bind(ROOT/name)==expected,name
 out=a.output.resolve();out.mkdir(exist_ok=False);paths={}
 for arm,outer in [('N',a.native),('R',a.reference),('M',a.candidate)]:
  inner=outer.resolve()/'child/campaign/runs/straight_m100_N';paths[arm]=dict(precision=inner/'precision.npz',features=outer.resolve()/'feature_rows.jsonl',summary=inner/'summary.json',outcome=outer.resolve()/'outcome.json',substeps=outer.resolve()/'substeps.npz')
 save(out/'registered_before_arrays.json',dict(iteration='I-102',utc=datetime.now(timezone.utc).isoformat(),registration=bind(regpath),inputs={str(p.relative_to(ROOT)):bind(p) for family in paths.values() for p in family.values()}))
 p={k:v.load(f['precision']) for k,f in paths.items()};oldN=v.load(OLDN);oldR=v.load(OLDR);parityN={k:v.exact(p['N'][k],x) for k,x in oldN.items()};parityR={k:v.exact(p['R'][k],x) for k,x in oldR.items()};assert len(parityN)==len(parityR)==79 and all(parityN.values()) and all(parityR.values())
 spec=importlib.util.spec_from_file_location('i102_independent_route',ROUTE);r=importlib.util.module_from_spec(spec);spec.loader.exec_module(r);route=r.make_route('straight');line=route.origin+np.array([route.rotation@route.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)]);report=dict(iteration='I-102',native_all79_parity=parityN,historical_R_all79_parity=parityR,arms={},feature_audits={},substep_audits={});signals={}
 for arm,raw in p.items():
  n=len(raw['time_s']);assert v.exact(raw['time_s'],p['N']['time_s'][:n]);q,audit=stream(paths[arm]['features'],raw,arm);report['feature_audits'][arm]=audit;s=v.series(raw,[dict(raw_native_reference_quat=z) for z in q],line,{k:x[:n] for k,x in p['N'].items()});signals[arm]=s;report['arms'][arm]=summarize(raw,s,reg['definitions'],json.loads(paths[arm]['summary'].read_text()))
  assert np.all(raw['native_observer_update_count']==1) and np.all(raw['no_truth_or_terrain_read_during_command']) and np.all(raw['mirror_previous_applied_matches_physical']);assert np.array_equal(raw['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(n,1)))
  sub=v.load(paths[arm]['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],raw['exact_applied'][ii]);report['substep_audits'][arm]=dict(rows=len(ii),complete_holds=len(ii)//5,actual_held_input_matches=True)
  if n==9001:assert len(ii)==13000
 for label in ['N','R']:
  n=len(p['M']['time_s']);diff={k:v.firstdiff(p[label][k][:n],p['M'][k]) for k in ['exact_qpos','exact_qvel','exact_applied','exact_reference_quat','exact_feedback_reference_qvel','exact_estimated_normal']};report['first_'+label+'_to_M_s']={k:float(p['M']['time_s'][i]) if i is not None else None for k,i in diff.items()}
  i=diff['exact_applied']
  if i is not None:
   for key in v.PHYSICAL:assert v.exact(p[label][key][:i+1],p['M'][key][:i+1]),(label,key)
 comparisons={}
 for arm in ['R','M']:
  if report['arms'][arm]['complete_45s']:
   checks=v.gates('reference',report['arms']['N'],report['arms'][arm],reg['definitions']);failure=json.loads(paths[arm]['outcome'].read_text())['physical_failure'];checks.append(dict(name='no_physical_failure',actual=failure,limit=None,passed=failure is None));comparisons[arm]=dict(checks=checks,passed=all(x['passed'] for x in checks))
  else:comparisons[arm]=dict(checks=[],passed=False,early_physical_stop=True)
 report['comparisons']=comparisons;report['decision']='PAIRED_GATES_PASS_REQUIRES_ROOT_REVIEW' if comparisons['M']['passed'] else 'PAIRED_GATES_FAILED'
 save(out/'report.json',report);np.savez_compressed(out/'signals.npz',**{arm+'__'+key:z for arm,s in signals.items() for key,z in s.items()});save(out/'artifact_manifest.json',dict(files={q.name:bind(q) for q in out.iterdir() if q.is_file()}));print(json.dumps(v.clean(dict(decision=report['decision'],Mfailed=[x for x in comparisons['M']['checks'] if not x['passed']],Maudit=report['feature_audits']['M']))))
if __name__=='__main__':
 ap=argparse.ArgumentParser();ap.add_argument('--register',action='store_true');ap.add_argument('--native',type=Path);ap.add_argument('--reference',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
