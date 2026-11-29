"""Independent I108 direct arithmetic and actual-input-chain verification.

No primary scorer, controller or feature implementation is imported.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,hashlib,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
MATH=ROOT/'results/gap_recovery_and_reference_20261128/verification/verify.py';ROUTE=ROOT/'results/tangent_heading_routes_20261127/runtime/route.py';DEFS=BASE/'evaluation/definitions.json';D91=ROOT/'results/baseline_trajectory_suite_20261128/evaluation/definitions.json';SETTINGS=BASE/'feature/settings.json'
OLD=ROOT/'results/baseline_trajectory_suite_20261128/campaign/runs/straight_m100_N/child/campaign/runs/straight_m100_N/precision.npz'
spec=importlib.util.spec_from_file_location('i108_older_independent_arithmetic',MATH);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
KEYS=['timed_error_m','geometric_error_m','goal_distance_m','xy_speed_m_s','timed_velocity_residual_m_s','native_up_error_deg','saved_N_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','world_z_speed_abs_rad_s','acceleration_50ms_3d_m_s2']
def binding(p):p=Path(p);return dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
def save(p,x):
 with Path(p).open('x') as f:json.dump(v.clean(x),f,indent=2,sort_keys=True,allow_nan=False);f.write('\n')
def register():
 out=HERE/'registered_stage03';out.mkdir(parents=True,exist_ok=False);files=[Path(__file__),MATH,ROUTE,DEFS,D91,SETTINGS,HERE/'test_contracts.py',HERE/'compare.py']
 save(out/'registration.json',dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},old_input={str(OLD.relative_to(ROOT)):binding(OLD)},definitions=json.loads(DEFS.read_text()),settings=json.loads(SETTINGS.read_text()),new_arrays_opened=False,scope='Independent direct formulas, unchangedI91thresholds, explicitpostnativeBledger/slew/loadblend/inputchain. No primary scorer/feature/controllerimport.'))
 for p in files:
  target=out/'source'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
def enabled_held_step(t,u,previous,held,start):
 m=(t>=start-1e-8)&held;steps=np.abs(u-previous);return float(steps[m].max()) if m.any() else None

def policy(p,features,arm,d,settings):
 n=len(p['time_s']);assert len(features)==n;alpha=0.;delta=np.zeros((n,5));actualdelta=np.zeros((n,5));enabled=np.zeros(n,bool);alphas=[];fallback=0;maxclosure=0.
 raw=sum(p[k] for k in ['exact_equilibrium_command','exact_rolling_feedforward','exact_support_command','exact_lqr_command','exact_transition_command_delta','exact_heading_command','exact_fade_command_delta'])
 for i,row in enumerate(features):
  assert abs(row['time_s']-p['time_s'][i])<1e-8;assert row['native_original_boundary_verified'];assert row['estimator']['native_hold_axis']==row['estimator']['passed_hold_axis'];np.testing.assert_array_equal(row['estimator']['normal_after'],p['exact_estimated_normal'][i]);np.testing.assert_array_equal(row['raw_native_reference_quat'],p['exact_reference_quat'][i]);np.testing.assert_allclose(p['exact_lqr_command'][i],-p['exact_feedback_gain'][i]@p['exact_error'][i],atol=1e-11,rtol=0)
  if arm=='N':continue
  assert row['candidate_declared_boundary_verified'];f=row['feature'];assert f['control_index']==i;on=i>=settings['enable_control_index'];first=i==settings['enable_control_index'];enabled[i]=on
  assert f['enabled']==on and f['first_enabled_row']==first
  loads=p['exact_estimated_support_loads_N'][i];fraction=float(loads[3]/max(float(sum(loads)),1e-12));weight=float(p['exact_sync_weights'][i,4]);at=float(np.clip(fraction/settings['full_load_fraction'],0,1));step=settings['control_dt_s']/settings['load_transfer_duration_s'];before=alpha
  if not on or first:alpha=0.
  elif at>alpha:alpha=min(at,alpha+step)
  else:alpha=max(at,alpha-step)
  for key,value in [('load_fraction_B',fraction),('preview_weight_B',weight),('alpha_before',before),('alpha_target',at),('alpha_after',alpha),('alpha_step_limit',step)]:np.testing.assert_allclose(f[key],value,atol=1e-12,rtol=0)
  available=f['preview_target_B'] is not None and f['projected_axis_norm_B'] is not None and f['projected_axis_norm_B']**2>=settings['minimum_projected_axis_norm_squared'];eligible=bool(available and (weight>0 or fraction>=settings['full_load_fraction']));assert f['matching_available']==available and f['matching_eligible']==eligible
  if available:
   matching=float(f['preview_target_B']) if eligible else 0.;np.testing.assert_allclose(f['matching_B'],matching,atol=1e-12,rtol=0)
  else:matching=None;assert f['matching_B'] is None;fallback+=on
  native=np.asarray(f['native_applied']);np.testing.assert_allclose(f['native_requested'],raw[i],atol=1e-11,rtol=0);np.testing.assert_array_equal(native,np.clip(f['native_requested'],-p['exact_input_bounds'][i],p['exact_input_bounds'][i]));np.testing.assert_allclose(np.asarray(f['native_requested'])+f['native_clipping'],native,atol=1e-11,rtol=0)
  desired=float(native[4]) if not(on and available) else (1-alpha)*matching+alpha*float(native[4]);prior=float(p['exact_previous_applied'][i,4]);bound=float(p['exact_input_bounds'][i,4]);limit=settings['control_dt_s']*settings['max_surface_speed_slew_m_s2'];lo=max(-bound,prior-limit);hi=min(bound,prior+limit);used=float(np.clip(desired,lo,hi)) if on else float(native[4])
  for key,value in [('desired_B',desired),('previous_applied_B',prior),('native_applied_B',float(native[4])),('slew_step_limit_m_s',limit),('interval_lower_B',lo),('interval_upper_B',hi),('used_B',used)]:np.testing.assert_allclose(f[key],value,atol=1e-12,rtol=0)
  assert f['slew_limited']==bool(on and used!=desired);np.testing.assert_allclose(p['exact_applied'][i,4],used,atol=1e-12,rtol=0)
  np.testing.assert_array_equal(f['previous_applied'],p['exact_previous_applied'][i]);np.testing.assert_array_equal(f['used_requested'],p['exact_requested'][i]);np.testing.assert_array_equal(f['used_applied'],p['exact_applied'][i]);np.testing.assert_array_equal(f['used_clipping'],p['exact_clipping_command_delta'][i]);np.testing.assert_array_equal(np.asarray(f['native_requested'])[:4],p['exact_requested'][i,:4]);np.testing.assert_array_equal(native[:4],p['exact_applied'][i,:4])
  delta[i]=f['handoff_command_delta'];actualdelta[i]=f['actual_input_delta'];assert not np.any(delta[i,:4]) and not np.any(actualdelta[i,:4]);np.testing.assert_allclose(delta[i],p['exact_requested'][i]-f['native_requested'],atol=1e-11,rtol=0);np.testing.assert_allclose(actualdelta[i],p['exact_applied'][i]-native,atol=1e-11,rtol=0)
  if on:assert p['exact_requested'][i,4]==p['exact_applied'][i,4] and p['exact_clipping_command_delta'][i,4]==0.
  if not on:assert v.exact(np.asarray(f['native_requested']),p['exact_requested'][i]) and v.exact(native,p['exact_applied'][i])
  alphas.append(alpha)
 np.testing.assert_allclose(raw+delta,p['exact_requested'],atol=1e-11,rtol=0);np.testing.assert_array_equal(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds']));np.testing.assert_allclose(p['exact_requested']+p['exact_clipping_command_delta'],p['exact_applied'],atol=1e-11,rtol=0);np.testing.assert_array_equal(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);ids=np.flatnonzero(np.any(actualdelta!=0,axis=1));maximum=enabled_held_step(p['time_s'],p['exact_applied'][:,4],p['exact_previous_applied'][:,4],p['command_held_after_row'],d['enabled_from_s']) if arm=='S' else None
 return dict(enabled_clock_held_B_step_max_m_s=enabled_held_step(p['time_s'],p['exact_applied'][:,4],p['exact_previous_applied'][:,4],p['command_held_after_row'],d['enabled_from_s']),command_closure_max_abs=float(np.max(abs(raw+delta-p['exact_requested']))),native_lqr_ledger_preserved=True,active_held_rows=int(np.sum(enabled&p['command_held_after_row'])),nonzero_applied_delta_rows=len(ids),first_applied_delta_s=float(p['time_s'][ids[0]]) if len(ids) else None,postnative_delta_peak_abs=np.max(abs(delta),axis=0),actual_input_delta_peak_abs=np.max(abs(actualdelta),axis=0),max_enabled_held_B_step_m_s=maximum,B_slew_bound_passed=bool(maximum is None or maximum<=d['B_step_limit_m_s']+1e-12),fallback_rows=int(fallback),alpha_range=[float(min(alphas[d['enabled_from_control_index']:])),float(max(alphas[d['enabled_from_control_index']:]))] if arm=='S' else None,all_scope_checks_passed=True)
def summarize(p,s,d,summary,d91):
 t=p['time_s'];windows={}
 for name,(lo,hi) in d['windows'].items():
  mask=v.mask(t,lo,hi);windows[name]={}
  for k in KEYS:
   m=mask.copy()
   if k.startswith('acceleration'):m[:10]=False;m[10:]&=mask[:-10]
   windows[name][k]=v.stats(t,s[k],m)
 return dict(rows=len(t),windows=windows,strict_I91=v.strict_straight(p,s,summary,d91))
def run(a):
 regpath=HERE/'registered_stage03/registration.json';reg=json.loads(regpath.read_text());d=reg['definitions'];settings=reg['settings']
 for name,expected in {**reg['sources'],**reg['old_input']}.items():assert binding(ROOT/name)==expected,name
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);paths={}
 for arm,outer in [('N',a.native.resolve()),('S',a.candidate.resolve())]:
  p=outer/'child/campaign/runs/straight_m100_N/precision.npz';paths[arm]=dict(precision=p,summary=p.with_name('summary.json'),features=outer/'feature_rows.jsonl',substeps=outer/'substeps.npz',outcome=outer/'outcome.json')
 save(out/'registered_before_arrays.json',dict(iteration='I-108',utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for family in paths.values() for p in family.values()}));p={k:v.load(x['precision']) for k,x in paths.items()};old=v.load(OLD);assert set(p['N'])==set(old)==set(p['S']) and len(old)==79
 parity={k:v.exact(p['N'][k],value) for k,value in old.items()};assert all(parity.values());t=p['N']['time_s'];assert len(t)==9001 and v.exact(t,p['S']['time_s']);pre=t<20-1e-8;prefix={k:v.exact(p['N'][k][pre],p['S'][k][pre]) for k in old};assert all(prefix.values())
 ds={k:v.firstdiff(p['N'][k],p['S'][k]) for k in old};first={k:float(t[i]) if i is not None else None for k,i in ds.items()};through=t<=20+1e-8
 for k in v.PHYSICAL:assert v.exact(p['N'][k][through],p['S'][k][through]),k
 spec=importlib.util.spec_from_file_location('i108_original_route_geometry',ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('straight');line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)]);arms={};signals={};captures={};d91=json.loads(D91.read_text())
 for arm,raw in p.items():
  features=[json.loads(x) for x in paths[arm]['features'].read_text().splitlines()];audit=policy(raw,features,arm,d,settings);s=v.series(raw,features,line,p['N']);s['saved_N_up_error_deg']=s['saved_native_up_error_deg'];summary=json.loads(paths[arm]['summary'].read_text());arms[arm]=summarize(raw,s,d,summary,d91);arms[arm]['policy_ledger']=audit;arms[arm].update(original_native_output_policy_unchanged=arm=='N',native_feedback_input_routing_verified=all(row['native_original_boundary_verified'] for row in features),declared_output_policy_valid=audit['all_scope_checks_passed'],original_native_only_evidence_valid=arm=='N',original_native_only_decision=arms[arm]['strict_I91']['decision'] if arm=='N' else 'INVALID_EVIDENCE');signals[arm]=s
  assert np.all(raw['native_observer_update_count']==1) and np.all(raw['no_truth_or_terrain_read_during_command']) and np.all(raw['mirror_previous_applied_matches_physical']);assert np.array_equal(raw['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(len(t),1)))
  sub=v.load(paths[arm]['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],raw['exact_applied'][ii]);assert np.all(sub['substep_index']==np.tile(np.arange(1,6),len(ii)//5));captures[arm]=dict(rows=len(ii),complete_holds=len(ii)//5,actual_held_input_matches=True)
 save(out/'report.json',dict(iteration='I-108',definitions=d,native_all79_parity=parity,upstream_all79_parity=prefix,first_difference_s=first,arms=arms,substep_audits=captures));np.savez_compressed(out/'signals.npz',**{arm+'__'+k:x for arm,s in signals.items() for k,x in s.items()});save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(v.clean(dict(output=str(out),policy={arm:r['policy_ledger'] for arm,r in arms.items()}))))
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--register',action='store_true');ap.add_argument('--native',type=Path);ap.add_argument('--candidate',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args();register() if a.register else run(a)
