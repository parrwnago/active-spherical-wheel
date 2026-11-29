"""I105 new-L independent reduction; immutable independent baselines reused.
No controller, feature policy, or primary scorer is imported. Reuse the closed
I104 independent baseline values only with input/window/threshold hash proofs.
"""
from pathlib import Path
from datetime import datetime,timezone
import argparse,importlib.util,json,shutil
import numpy as np
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent;BASE=HERE.parent
PRIOR=ROOT/'results/goal_heading_brake_20261129/verification/verify.py'
spec=importlib.util.spec_from_file_location('i105_independent_K',PRIOR);k=importlib.util.module_from_spec(spec);spec.loader.exec_module(k);z=k.z;v=k.v
binding=k.binding;save=k.save;DEFS=BASE/'evaluation/definitions.json';PRIORREPORT=k.HERE/'completed_stage02/report.json';PRIORINPUT=k.HERE/'completed_stage02/registered_before_arrays.json'
class KMathRows:
 def __init__(self,path):self.path=path
 def open(self):
  for line in self.path.open():
   row=json.loads(line);assert row['variant']=='L';row['variant']='K';yield json.dumps(row)
def expected_private(raw,measured,free,ramp,eligible):
 out=np.asarray(raw).copy()
 if eligible and ramp>0:
  for index in free:out[6+index]=raw[6+index]+ramp*(measured[6+index]-raw[6+index])
 return out

def streamL(path,p,constants):
 rawq,kaudit=k.streamK(KMathRows(path),p,constants);cache=None;changed=[];maxdelta=np.zeros(5);maxref=np.zeros(2);rows=0
 for i,line in enumerate(path.open()):
  row=json.loads(line);assert row['variant']=='L' and row['candidate_declared_boundary_verified'];d=row['feature'];f=d['reaction_consistency'];g=d['goal_brake'];selector=f['selector'];raw=p['exact_reference_qvel'][i];measured=p['exact_qvel'][i];gain=p['exact_feedback_gain'][i];usederror=p['exact_error'][i];rows+=1
  assert f['ramp']==g['ramp'] and selector['eligible']==g['eligible'] and selector['free_shell_indices']==g['free_shell_indices']
  private=expected_private(raw,measured,g['free_shell_indices'],g['ramp'],g['eligible']);np.testing.assert_array_equal(f['raw_native_reference_qvel'],raw);np.testing.assert_array_equal(f['measured_qvel'],measured);np.testing.assert_array_equal(f['private_input_reference_qvel'],private)
  feedback=private.copy();normal=p['exact_estimated_normal'][i];feedback[2]=-float(normal[:2]@private[:2])/max(normal[2],.2)
  np.testing.assert_array_equal(f['actual_feedback_reference_qvel'],p['exact_feedback_reference_qvel'][i]);np.testing.assert_allclose(feedback,p['exact_feedback_reference_qvel'][i],atol=1e-12,rtol=0);np.testing.assert_allclose(usederror[16:18],measured[7:9]-private[7:9],atol=1e-12,rtol=0)
  rawerror=usederror.copy();rawerror[16:18]+=private[7:9]-raw[7:9];rawLQR=-gain@rawerror;actualLQR=-gain@usederror
  np.testing.assert_array_equal(f['raw_counterfactual_error'],rawerror);np.testing.assert_array_equal(f['unchanged_gain'],gain);np.testing.assert_array_equal(f['used_error'],usederror);np.testing.assert_allclose(f['same_state_raw_LQR'],rawLQR,atol=1e-12,rtol=0);np.testing.assert_allclose(f['actual_used_LQR'],actualLQR,atol=1e-12,rtol=0);np.testing.assert_allclose(p['exact_lqr_command'][i],actualLQR,atol=1e-12,rtol=0)
  delta=actualLQR-rawLQR;np.testing.assert_allclose(f['feedback_reference_command_difference'],delta,atol=1e-12,rtol=0);np.testing.assert_allclose(delta,gain[:,16:18]@(private[7:9]-raw[7:9]),atol=1e-12,rtol=0);maxdelta=np.maximum(maxdelta,abs(delta));maxref=np.maximum(maxref,abs(private[7:9]-raw[7:9]))
  if not np.array_equal(private,raw):changed.append(i);assert row['candidate_declared_boundary_verified'] and g['eligible'] and g['ramp']>0
  touching=bool(sum(p['exact_estimated_support_loads_N'][i])>.001);assert f['touching']==touching and f['cache_restored_to_raw_on_touching']==touching
  before=f['native_cache_before'];after=f['native_cache_after']
  if cache is None:assert before is None
  else:np.testing.assert_array_equal(before,cache)
  if touching:cache=raw.copy()
  if cache is None:assert after is None
  else:np.testing.assert_array_equal(after,cache)
  assert f['original_native_feedback_calls']==1 and f['extra_observer_or_preview_calls']==0 and not f['raw_reference_mutated']
 assert rows==len(p['time_s']);return rawq,dict(rows=rows,scope_passed=True,K_policy_audit=kaudit,private_reference_changed_rows=len(changed),first_private_change_s=None if not changed else float(p['time_s'][changed[0]]),last_private_change_s=None if not changed else float(p['time_s'][changed[-1]]),maximum_shell_reference_delta_rad_s=maxref.tolist(),maximum_private_feedback_command_delta_abs=maxdelta.tolist(),raw_cache_history_verified=True,gain_bank_unchanged_but_effective_rate_columns_attenuated=True,qualification='Private free-shell rate errors alter ALL LQR rows through their existing columns; outer raw references/cache/nominal unchanged. No added actuator-speed/momentum or stability guarantee. K policy audit reused arithmetic only, actual L state/inputs newly audited.')

def register():
 out=HERE/'registered_stage02';out.mkdir(exist_ok=False);files=[Path(__file__),HERE/'test_contracts.py',PRIOR,k.PRIOR,k.j.PRIOR,z.PRIOR,z.w.OLDMATH,z.w.ROUTE,DEFS,z.I91DEFS,PRIORREPORT,PRIORINPUT,k.HERE/'registered_stage03/registration.json',BASE/'feature/frozen_stage01/receipt.json']
 d=json.loads(DEFS.read_text());previous=json.loads((k.HERE/'registered_stage03/registration.json').read_text());assert d['windows']==previous['definitions']['windows']
 save(out/'registration.json',dict(iteration='I-105',utc=datetime.now(timezone.utc).isoformat(),sources={str(p.relative_to(ROOT)):binding(p) for p in files},definitions=d,constants=previous['constants'],new_L_arrays_previously_read=True,implementation_amendment='Verifier-only sidecar schema correction aftermissingoptional serializedinfoflag; exactprivate-reference/eligibility/ramp/declaredboundary/outcomescope checks retained. Originalsource/failedstage preserved. No controller/scoring/gate change.',baseline_reuse='Closed independent I104 N/H/J/K scores/audits reused only after exact currentinputhash and window/unchangedI91threshold bindings. No repeated baseline reduction/newbaselineepisode or analysiscount.',scope='NewL direct full12 used/raw-current-native performance, sixwindows, K/L79prefix, inheritedK/H target/heading audit plus explicit private-ref/rate-error/raw+usedKe/ALLrowdelta/cache/scope/caps/actualheld1ms audit. No controller/feature/primary imports.'))
 for p in files:
  dst=out/'source'/p.relative_to(ROOT);dst.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dst)

def run(a):
 regpath=HERE/'registered_stage02/registration.json';reg=json.loads(regpath.read_text())
 for name,expected in reg['sources'].items():assert binding(ROOT/name)==expected,name
 previous=json.loads(PRIORREPORT.read_text());priorinputs=json.loads(PRIORINPUT.read_text())['inputs']
 for name,expected in priorinputs.items():assert binding(ROOT/name)==expected,name
 out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);outer=a.candidate.resolve();inner=outer/'child/campaign/runs/eight_p090_N';paths=dict(precision=inner/'precision.npz',features=outer/'feature_rows.jsonl',summary=inner/'summary.json',outcome=outer/'outcome.json',substeps=outer/'substeps.npz');Npath=ROOT/'results/gap_coordinated_recovery_20261129/campaign/eight_p090_N/child/campaign/runs/eight_p090_N/precision.npz';Kpath=ROOT/'results/goal_heading_brake_20261129/campaign_stage02/eight_p090_K/child/campaign/runs/eight_p090_N/precision.npz'
 save(out/'registered_before_arrays.json',dict(utc=datetime.now(timezone.utc).isoformat(),registration=binding(regpath),inputs={str(p.relative_to(ROOT)):binding(p) for p in [*paths.values(),Npath,Kpath]},independent_baselines_reused=binding(PRIORREPORT),baseline_current_inputhashes_verified=True));p=v.load(paths['precision']);N=v.load(Npath);K=v.load(Kpath);n=len(p['time_s']);assert len(p)==len(K)==79
 rawq,audit=streamL(paths['features'],p,reg['constants']);spec=importlib.util.spec_from_file_location('i105_independent_route',z.w.ROUTE);route=importlib.util.module_from_spec(spec);spec.loader.exec_module(route);r=route.make_route('eight');line=r.origin+np.array([r.rotation@r.shape_derivatives(u)[0] for u in np.linspace(0,1,4097)]);series=v.series(p,[dict(raw_native_reference_quat=q) for q in rawq],line,{k:x[:n] for k,x in N.items()});summary=json.loads(paths['summary'].read_text());d91=json.loads(z.I91DEFS.read_text());used=dict(previous['full_route_used']);raw=dict(previous['full_route_raw_current_native']);used['L']=z.strict(p,series,summary,d91);raw['L']=z.strict(p,series,summary,d91,True);windows=dict(previous['windows']);windows['L']={}
 for name,(lo,hi) in reg['definitions']['windows'].items():
  mask=v.mask(p['time_s'],lo,hi);windows['L'][name]={}
  for key in ['geometric_error_m','timed_error_m','goal_distance_m','xy_speed_m_s','native_up_error_deg','absolute_tilt_deg','total_angular_speed_rad_s','acceleration_50ms_3d_m_s2']:
   valid=mask.copy()
   if key.startswith('acceleration'):valid[:10]=False;valid[10:]&=mask[:-10]
   windows['L'][name][key]=v.stats(p['time_s'],series[key],valid)
 for score in [used['L'],raw['L']]:assert [(x['name'],x['limit']) for x in score['performance_checks']]==[(x['name'],x['limit']) for x in used['K']['performance_checks']]
 np.testing.assert_array_equal(p['exact_input_bounds'],np.tile([1.5,.6,.6,.6,.6],(n,1)));assert v.exact(p['exact_applied'],np.clip(p['exact_requested'],-p['exact_input_bounds'],p['exact_input_bounds'])) and v.exact(p['exact_previous_applied'][1:],p['exact_applied'][:-1]);assert np.max(abs(sum(p[key] for key in z.COMPONENTS)-p['exact_applied']))<1e-11;assert np.all(p['native_observer_update_count']==1) and np.all(p['no_truth_or_terrain_read_during_command']) and np.all(p['native_feedback_boundary_verified']) and np.all(p['mirror_previous_applied_matches_physical'])
 diff={key:v.firstdiff(K[key][:n],p[key]) for key in K};first=min([i for i in diff.values() if i is not None],default=None);applied=diff['exact_applied']
 if first is not None:
  for key in K:assert v.exact(K[key][:first],p[key][:first]),key
 if applied is not None:
  for key in v.PHYSICAL:assert v.exact(K[key][:applied+1],p[key][:applied+1]),key
 sub=v.load(paths['substeps']);ii=np.rint(sub['control_start_time_s']/.005).astype(int);assert np.all(sub['hold_completed']) and v.exact(sub['held_input'],p['exact_applied'][ii])
 if n==26601:assert len(ii)==11000
 outcome=json.loads(paths['outcome'].read_text());nativefree=not bool(np.any(p['exact_heading_command']));assert outcome['native_free_heading']==nativefree;scope=bool(outcome['declared_goal_heading_scope_verified'] and outcome['K_prefix_parity_passed'] and outcome['declared_reaction_consistency_scope_verified'] and outcome['source_inputs_unchanged']);assert scope
 policy={name:dict(valid=scope,declared_goal_scope_verified=scope,native_free_heading_actual=nativefree,original_native_evidence_valid=nativefree,original_native_decision=score['decision'] if nativefree else 'INVALID_EVIDENCE',all12_performance_checks_passed=score['performance_passed'],performance_thresholds_unchanged=True) for name,score in [('used_target',used['L']),('raw_current_native_target',raw['L'])]}
 audits=dict(previous['feature_audits']);audits['L']=audit;report=dict(iteration='I-105',full_route_used=used,full_route_raw_current_native=raw,windows=windows,feature_audits=audits,baseline_reuse=dict(report=binding(PRIORREPORT),input_bindings=binding(PRIORINPUT),metrics_reused_for=['N','H','J','K'],windows_and_performance_thresholds_verified_identical=True,no_new_baseline_episode_or_analysis_count=True),K_L_first_difference_s={key:None if i is None else float(p['time_s'][i]) for key,i in diff.items()},all79_pre_effect_exact=True,physical_through_first_applied_exact=True,substep_audit=dict(rows=len(ii),complete_holds=len(ii)//5,actual_held_input_matches=True,paired_force_causal_claim=False),declared_goal_reaction_policy_validity=policy,native_free_heading=nativefree,no_automatic_adoption=True,decision='DECLARED_REACTION_POLICY_PERFORMANCE_PASS_REQUIRES_ROOT_REVIEW' if scope and used['L']['performance_passed'] and raw['L']['performance_passed'] else 'DECLARED_REACTION_POLICY_LIMITATIONS_REMAIN')
 save(out/'report.json',report);save(out/'artifact_manifest.json',{p.name:binding(p) for p in out.iterdir() if p.is_file()});print(json.dumps(dict(decision=report['decision'],Lused=used['L']['performance_passed'],Lraw=raw['L']['performance_passed'],audit=audit)))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--register',action='store_true');p.add_argument('--candidate',type=Path);p.add_argument('--output',type=Path);a=p.parse_args();register() if a.register else run(a)
